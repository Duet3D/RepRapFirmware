/*
 * Kinematics.cpp
 *
 *  Created on: 24 Apr 2017
 *      Author: David
 */

#include "Kinematics.h"

#include "CoreKinematics.h"
#include "LinearDeltaKinematics.h"
#include "RotaryDeltaKinematics.h"
#include "ScaraKinematics.h"
#include "HangprinterKinematics.h"
#include "PolarKinematics.h"
#include "FiveBarScaraKinematics.h"

#include <Platform/RepRap.h>
#include <Movement/Move.h>
#include <GCodes/GCodes.h>
#include <GCodes/GCodeBuffer/GCodeBuffer.h>

const char *_ecv_array const Kinematics::HomeAllFileName = "homeall.g";

// Object model table and functions
// Note: if using GCC version 7.3.1 20180622 and lambda functions are used in this table, you must compile this file with option -std=gnu++17.
// Otherwise the table will be allocated in RAM instead of flash, which wastes too much RAM.

// Macro to build a standard lambda function that includes the necessary type conversions
#define OBJECT_MODEL_FUNC(...)					OBJECT_MODEL_FUNC_BODY(Kinematics, __VA_ARGS__)
#define OBJECT_MODEL_FUNC_IF(_condition, ...)	OBJECT_MODEL_FUNC_IF_BODY(Kinematics, _condition, __VA_ARGS__)

constexpr ObjectModelTableEntry Kinematics::objectModelTable[] =
{
	// Within each group, these entries must be in alphabetical order
	// 0. kinematics members
	{ "name",				OBJECT_MODEL_FUNC(self->GetName()), 									ObjectModelEntryFlags::none },
	{ "segmentation",		OBJECT_MODEL_FUNC_IF(self->segmentationType.useSegmentation, self, 1), 	ObjectModelEntryFlags::none },

	// 1. segmentation members
	{ "minSegLength",		OBJECT_MODEL_FUNC(self->minSegmentLength, 2), 							ObjectModelEntryFlags::none },
	{ "segmentsPerSec",		OBJECT_MODEL_FUNC(self->segmentsPerSecond, 1), 							ObjectModelEntryFlags::none },
};

constexpr uint8_t Kinematics::objectModelTableDescriptor[] = { 2, 2, 2 };

DEFINE_GET_OBJECT_MODEL_TABLE(Kinematics)

// Root of the sensor types list
Kinematics::KinematicsTypeDescriptor *_ecv_null Kinematics::KinematicsTypeDescriptor::kinematicsTypeListRoot = nullptr;

// Constructor for the type descriptor. This links the type descriptor into the sensor type list.
Kinematics::KinematicsTypeDescriptor::KinematicsTypeDescriptor(CreationFunction p_creationFunction) noexcept
	: createFunction(p_creationFunction)
{
	next = kinematicsTypeListRoot;
	kinematicsTypeListRoot = this;
}

// Constructor. Pass segsPerSecond <= 0.0 to get non-segmented kinematics.
Kinematics::Kinematics(KinematicsType t, SegmentationType segType) noexcept
	: segmentsPerSecond(DefaultSegmentsPerSecond), minSegmentLength(DefaultMinSegmentLength), reciprocalMinSegmentLength(1.0/DefaultMinSegmentLength),
	  segmentationType(segType), legacyType(t.RawValue())
{
}

// Set or report the parameters from a M665, M666 or M669 command
// This is the fallback function for when the derived class doesn't use the specified M-code
bool Kinematics::Configure(unsigned int mCode, GCodeBuffer& gb, const StringRef& reply, bool& error) THROWS(GCodeException)
{
	if (mCode == 669)
	{
		if (!gb.Seen('K'))
		{
			reply.printf("Kinematics is %s, ", GetName());
			if (segmentationType.useSegmentation)
			{
				reply.catf("%d segments/sec, min. segment length %.2fmm", (int)segmentsPerSecond, (double)minSegmentLength);
			}
			else
			{
				reply.cat("no segmentation");
			}
		}
	}
	else
	{
		reply.printf("M%u parameters do not apply to %s kinematics", mCode, GetName());
		error = true;
	}
	return false;
}

// Try to configure the segmentation parameters. Return true if we did.
bool Kinematics::TryConfigureSegmentation(GCodeBuffer& gb) THROWS(GCodeException)
{
	bool seen = false;
	gb.TryGetFValue('S', segmentsPerSecond, seen);
	gb.TryGetFValue('T', minSegmentLength, seen);
	if (seen)
	{
		segmentationType.useSegmentation = minSegmentLength > 0.0 && segmentsPerSecond > 0.0;
		if (segmentationType.useSegmentation)
		{
			reciprocalMinSegmentLength = 1.0 / minSegmentLength;
		}
	}
	return seen;
}

// Return true if the specified XY position is reachable by the print head reference point.
// This default implementation assumes a rectangular reachable area, so it just uses the bed dimensions give in the M208 command.
bool Kinematics::IsReachable(float axesCoords[MaxAxes], AxesBitmap axes) const noexcept
{
	const Move& move = reprap.GetMove();
	return axes.IterateWhile([&move, axesCoords](unsigned int axis, unsigned int count) noexcept -> bool {
		if (axesCoords[axis] >= move.AxisMinimum(axis) && axesCoords[axis] <= move.AxisMaximum(axis))
		{
			return true;
		}
		return false;
	});
}

// Limit the Cartesian position that the user wants to move to, returning true if any coordinates were changed
// This default implementation just applies the rectangular limits set up by M208 to those axes that have been homed.
LimitPositionResult Kinematics::LimitPosition(float finalCoords[], const float *_ecv_array _ecv_null initialCoords,
												size_t numVisibleAxes, AxesBitmap axesToLimit, bool isCoordinated, bool applyM208Limits) const noexcept
{
	return (applyM208Limits && LimitPositionFromAxis(finalCoords, 0, numVisibleAxes, axesToLimit)) ? LimitPositionResult::adjusted : LimitPositionResult::ok;
}

// Apply the M208 limits to the Cartesian position that the user wants to move to for all axes from the specified one upwards
// Return true if any coordinates were changed
bool Kinematics::LimitPositionFromAxis(float coords[], size_t firstAxis, size_t numVisibleAxes, AxesBitmap axesToLimit) const noexcept
{
	const Move& move = reprap.GetMove();
	bool limited = false;
	for (size_t axis = firstAxis; axis < numVisibleAxes; axis++)
	{
		if (axesToLimit.IsBitSet(axis))
		{
			float& f = coords[axis];
			// When homing a printer we convert the M208 axis limit to motor positions, then back again to get the user position.
			// This value may not round-trip exactly due to rounding error and quantisation to the nearest step, especially if the steps/mm is not integral.
			// So we allow a small error here without considering it to be out of limits.
			if (f < move.AxisMinimum(axis) - AxisRoundingError)
			{
				f = move.AxisMinimum(axis);
				limited = true;
			}
			else if (f > move.AxisMaximum(axis) + AxisRoundingError)
			{
				f = move.AxisMaximum(axis);
				limited = true;
			}
		}
	}
	return limited;
}

// Return the initial Cartesian coordinates we assume after switching to this kinematics
// This default is suitable for Cartesian and CoreXY printers.
void Kinematics::GetAssumedInitialPosition(size_t numAxes, float positions[]) const noexcept
{
	for (size_t i = 0; i < numAxes; ++i)
	{
		positions[i] = 0.0;
	}
}

// This function is called when a request is made to home the axes in 'toBeHomed' and the axes in 'alreadyHomed' have already been homed.
// If we can't proceed because other axes need to be homed first, return those axes.
// If we can proceed with homing some axes, set 'filename' to the name of the homing file to be called and return 0. Optionally, update 'alreadyHomed' to indicate
// that some additional axes should be considered not homed.
AxesBitmap Kinematics::GetHomingFileName(AxesBitmap toBeHomed, AxesBitmap alreadyHomed, size_t numVisibleAxes, const StringRef& filename) const noexcept
{
	const AxesBitmap allAxes = AxesBitmap::MakeLowestNBits(numVisibleAxes);
	if ((toBeHomed & allAxes) == allAxes)
	{
		filename.copy(HomeAllFileName);
		return AxesBitmap();
	}

	// If Z homing is done using a Z probe then X and Y must be homed before Z
	const bool homeZLast = (toBeHomed.IsBitSet(Z_AXIS) && reprap.GetPlatform().GetEndstops().HomingZWithProbe());
	const AxesBitmap homeFirst = AxesToHomeBeforeProbing();

	// Return the homing file for the lowest axis that we have been asked to home
	for (size_t axis = 0; axis < numVisibleAxes; ++axis)
	{
		if (toBeHomed.IsBitSet(axis) && (axis != Z_AXIS || !homeZLast || (alreadyHomed & homeFirst) == homeFirst))
		{
			filename.copy("home");
			const char axisLetter = reprap.GetGCodes().GetAxisLetters()[axis];
			if (islower(axisLetter))
			{
				filename.cat('\'');
				filename.cat(axisLetter);
			}
			else
			{
				filename.cat(tolower(axisLetter));
			}
			filename.cat(".g");
			return AxesBitmap();
		}
	}

	// Error, we can't home any axes that we were asked to home. It can only be because we can't home the Z axis.
	return homeFirst & ~alreadyHomed;
}

// Return the position of a drive at which the homing switch is triggered
// The default is to return the M208 limits.
float Kinematics::GetEndstopPosition(size_t drive, bool highEnd) noexcept
{
	return (highEnd) ? reprap.GetMove().AxisMaximum(drive) : reprap.GetMove().AxisMinimum(drive);
}

// Return a bitmap of the drives that affect this axis or tower. Used for implementing stall detection endstops and energising additional motors.
// For Cartesian kinematics it is just the corresponding motor, hence this default implementation.
// Overridden in CoreXY and many other kinematics.
LogicalDrivesBitmap Kinematics::GetControllingDrives(size_t axis, bool forHoming) const noexcept
{
	return LogicalDrivesBitmap::MakeFromBits(axis);
}

// Return a bitmap of all the drives that affect a set of axes
LogicalDrivesBitmap Kinematics::GetAllDrivesUsed(AxesBitmap axesAndExtruders) const noexcept
{
	LogicalDrivesBitmap result;
	axesAndExtruders.Iterate([this, &result](size_t axis, size_t count) noexcept { result |= GetControllingDrives(axis, false); });
	return result;
}

// Return a bitmap of all axes (but not extruders) affected by a particular drive. Used only for planning raw motor moves, so it doesn't need to be efficient.
AxesBitmap Kinematics::GetAffectedAxes(size_t drive, size_t numAxes) const noexcept
{
	AxesBitmap result;
	for (size_t axis = 0; axis < numAxes; ++axis)
	{
		if (GetControllingDrives(axis, false).IsBitSet(drive))
		{
			result.SetBit(axis);
		}
	}
	return result;
}

// Return a bitmap of all axes (but not extruders) affected by set of drives
AxesBitmap Kinematics::GetAffectedAxes(LogicalDrivesBitmap drives, size_t numAxes) const noexcept
{
	AxesBitmap result;
	for (size_t axis = 0; axis < numAxes; ++axis)
	{
		if (GetControllingDrives(axis, false).Intersects(drives))
		{
			result.SetBit(axis);
		}
	}
	return result;
}

// Return true if the specified axis is a continuous rotation axis. This default implementation is overridden in some classes e.g. polar.
bool Kinematics::IsContinuousRotationAxis(size_t axis) const noexcept
{
	return false;
}

// Limit the speed and acceleration of a move to values that the mechanics can handle.
// The speeds in Cartesian space have already been limited.
// The default implementation in this class just limits the combined XY speed to the lower of the individual X and Y limits. This is appropriate for
// many types of kinematics, but not for Cartesian.
void Kinematics::LimitSpeedAndAcceleration(DDA& dda, const float *_ecv_array normalisedDirectionVector, size_t numVisibleAxes, bool continuousRotationShortcut) const noexcept
{
	const float dx = fabsf(normalisedDirectionVector[X_AXIS]);
	const float dy = fabsf(normalisedDirectionVector[Y_AXIS]);
	const float xySum = dx + dy;
	if (xySum > 0.05)
	{
		const Move& move = reprap.GetMove();
		const float maxSpeedTimesXySum = move.MaxFeedrate(X_AXIS) * dx + move.MaxFeedrate(Y_AXIS) * dy;
		const float maxAccelerationTimesXySum = move.NormalAcceleration(X_AXIS) * dx + move.NormalAcceleration(Y_AXIS) * dy;
		const float xyFactor = xySum * fastSqrtf(fsquare(dx) + fsquare(dy));
		dda.LimitSpeedAndAcceleration(maxSpeedTimesXySum/xyFactor, maxAccelerationTimesXySum/xyFactor);
	}
}

/*static*/ Kinematics *_ecv_from _ecv_null Kinematics::Create(const char *_ecv_array _ecv_null name, int legacyTypeNumber) noexcept
{
	for (const KinematicsTypeDescriptor *k = KinematicsTypeDescriptor::GetRoot(); k != nullptr; k = k->GetNext())
	{
		Kinematics *_ecv_from _ecv_null const ret = k->Create(name, legacyTypeNumber);
		if (ret != nullptr) { return ret; }
	}
	return nullptr;
}

/*static*/ void Kinematics::PrintMatrix(const char *_ecv_array s, const MathMatrix<float>& m, size_t maxRows, size_t maxCols) noexcept
{
	debugPrintf("%s\n", s);
	if (maxRows == 0)
	{
		maxRows = m.rows();
	}
	if (maxCols == 0)
	{
		maxCols = m.cols();
	}

	for (size_t i = 0; i < maxRows; ++i)
	{
		for (size_t j = 0; j < maxCols; ++j)
		{
			debugPrintf("%7.4f%c", (double)m(i, j), (j == maxCols - 1) ? '\n' : ' ');
		}
	}
}

/*static*/ void Kinematics::PrintMatrix(const char *_ecv_array s, const MathMatrix<double>& m, size_t maxRows, size_t maxCols) noexcept
{
	debugPrintf("%s\n", s);
	if (maxRows == 0)
	{
		maxRows = m.rows();
	}
	if (maxCols == 0)
	{
		maxCols = m.cols();
	}

	for (size_t i = 0; i < maxRows; ++i)
	{
		for (size_t j = 0; j < maxCols; ++j)
		{
			debugPrintf("%7.4f%c", m(i, j), (j == maxCols - 1) ? '\n' : ' ');
		}
	}
}

/*static*/ void Kinematics::PrintVector(const char *_ecv_array s, const float *_ecv_array v, size_t numElems) noexcept
{
	debugPrintf("%s:", s);
	for (size_t i = 0; i < numElems; ++i)
	{
		debugPrintf(" %7.4f", (double)v[i]);
	}
	debugPrintf("\n");
}

/*static*/ void Kinematics::PrintVector(const char *_ecv_array s, const double *_ecv_array v, size_t numElems) noexcept
{
	debugPrintf("%s:", s);
	for (size_t i = 0; i < numElems; ++i)
	{
		debugPrintf(" %7.4f", v[i]);
	}
	debugPrintf("\n");
}


// Round a float value to int32_t and return the original error code if it will fit, else return a microstep position too large error
/*static*/ void Kinematics::RoundToInt32(MovementError& errorCode, float pos, int32_t& whereToStore) noexcept
{
	constexpr float limit = (float)(std::numeric_limits<int32_t>::max() - 10);
	if (fabsf(pos) <= limit)
	{
		whereToStore = lrintf(pos);
	}
	else if (errorCode == MovementError::ok)
	{
		errorCode = MovementError::microstep_position_too_large;
	}
}

// Return the name of the current kinematics
// This default implementation will only work for legacy kinematics types. It must be overridden in new kinematics classes that do not have type codes.
const char *_ecv_array Kinematics::GetName() const noexcept
{
	return KinematicsType::ToString(legacyType);
}

// Check whether a requested name or code number matches a particular legacy type
/*static*/ bool Kinematics::MatchesLegacyType(const char *_ecv_array _ecv_null name, int requestedLegacyType, KinematicsType::RawType t) noexcept
{
	return (name != nullptr && ReducedStringEquals(name, KinematicsType::ToString(t))) || requestedLegacyType == (int)t;
}

// End

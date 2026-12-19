/*
 * GCodes3.cpp
 *
 *  Created on: 5 Dec 2017
 *      Author: David
 *
 *  This file contains functions that are called from file GCodes2.cpp to execute various G and M codes.
 */

#include "GCodes.h"

#include "GCodeBuffer/GCodeBuffer.h"
#include <Heating/Heat.h>
#include <Movement/Move.h>
#include <Platform/RepRap.h>
#include <Platform/Event.h>
#include <Tools/Tool.h>
#include <Endstops/ZProbe.h>
#include <PrintMonitor/PrintMonitor.h>
#include <Platform/Tasks.h>
#include <Hardware/I2C.h>
#include <Movement/StepperDrivers/SmartDrivers.h>

#if HAS_WIFI_NETWORKING || NUM_ASYNC_CHANNELS != 0 || HAS_MASS_STORAGE || HAS_SBC_INTERFACE
# include <Comms/FirmwareUpdater.h>
#endif

#if SUPPORT_CAN_EXPANSION
# include <CAN/CanInterface.h>
# include <CAN/CanMessageGenericConstructor.h>
# include <CanMessageGenericTables.h>
# include <CAN/ExpansionManager.h>
# include <ClosedLoop/ClosedLoop.h>
#endif

#if defined(I2C_IFACE) && SAM4E
# include <Wire.h>
#endif

#ifdef DUET3_ATE
# include <Duet3Ate.h>
#endif

#include <cctype>

// Deal with G60
GCodeResult GCodes::SavePosition(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	uint32_t sParam = 0;
	bool dummySeen;
	gb.TryGetLimitedUIValue('S', sParam, dummySeen, NumVisibleRestorePoints);
	SavePosition(gb, sParam);
	reprap.StateUpdated();										// tell DWC/DSF that a restore point has been changed (copy in 'state')
	reprap.MotionSystemUpdated();								// tell DWC/DSF that a restore point, nextToolNumber and the previousToolNumber have been updated (copy in 'move.motionSystems')
	return GCodeResult::ok;
}

// This handles G92. Return true if completed, false if it needs to be called again.
// Note, in the NIST specification G53 doesn't affect how G92 is interpreted.
GCodeResult GCodes::SetPositions(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	MovementState& ms = GetMovementState(gb);

#if SUPPORT_COORDINATE_ROTATION
	if (ms.g68Angle != 0.0 && gb.SeenAny("XY") && gb.DoingCoordinateRotation())
	{
		reply.copy("not supported when coordinate rotation is in effect");
		return GCodeResult::error;
	}
#endif

	AxesBitmap axesIncluded;

	// Don't wait for the machine to stop if only extruder drives are being reset.
	// This avoids blobs and seams when the gcode uses absolute E coordinates and periodically includes G92 E0.
	ParameterLettersBitmap axisLettersMentioned = gb.AllParameters() & allAxisLetters;
	if (axisLettersMentioned.IsNonEmpty())
	{
		if (!LockCurrentMovementSystemAndWaitForStandstill(gb))	// lock movement and get current coordinates before we try to allocate any axes
		{
			return GCodeResult::notFinished;
		}
#if SUPPORT_ASYNC_MOVES
		// Check for setting unowned axes before processing the command
		const ParameterLettersBitmap axisLettersNeeded = axisLettersMentioned & ~ms.GetOwnedAxisLetters();
		if (axisLettersNeeded.IsNonEmpty())
		{
			AllocateAxisLetters(gb, ms, axisLettersNeeded);
		}
#endif
		for (size_t axis = 0; axis < numVisibleAxes; ++axis)
		{
			if (gb.Seen(axisLetters[axis]))
			{
				const float axisValue = gb.GetDistance();
				axesIncluded.SetBit(axis);
				ms.currentUserPosition[axis] = axisValue;
			}
		}
	}

	// Handle any E parameter in the G92 command
	if (gb.Seen(extrudeLetter))
	{
		ms.latestVirtualExtruderPosition = gb.GetDistance();
		// To make results more consistent when debugging extrusion issues we now also reset the extrusion pending
		const auto t = ms.GetLockedCurrentTool();
		if (t.IsNotNull())
		{
			t->ClearExtrusionPending();						// note, this is not effective for remote extruders
		}
	}

	if (axesIncluded.IsNonEmpty())
	{
		ToolOffsetTransform(ms);

		Move& move = reprap.GetMove();
		if (move.GetKinematics().LimitPosition(ms.raw.coords, nullptr, numVisibleAxes, axesIncluded, false, limitAxes) != LimitPositionResult::ok)
		{
			ToolOffsetInverseTransform(ms);					// make sure the limits are reflected in the user position
		}

		ms.SetNewPositionOfOwnedAxes();
		if (!IsSimulating())
		{
			axesHomed |= reprap.GetMove().GetKinematics().AxesAssumedHomed(axesIncluded);
			axesVirtuallyHomed = axesHomed;
			if (axesIncluded.IsBitSet(Z_AXIS))
			{
				zDatumSetByProbing = false;
			}
			reprap.MoveUpdated();							// because we may have updated axesHomed or zDatumSetByProbing
		}
	}

	return GCodeResult::ok;
}

// Offset the axes by the X, Y, and Z amounts in the M226 code in gb. The actual movement occurs on the next move command.
// It's not clear from the description in the reprap.org wiki whether offsets are cumulative or not. We now assume they are not.
// Note that M206 offsets are actually negative offsets.
GCodeResult GCodes::OffsetAxes(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	bool seen = false;
	for (size_t axis = 0; axis < numVisibleAxes; axis++)
	{
		if (gb.Seen(axisLetters[axis]))
		{
			if (!LockAllMovementSystemsAndWaitForStandstill(gb))
			{
				return GCodeResult::notFinished;
			}
#if SUPPORT_ASYNC_MOVES
			if (!gb.Executing())
			{
				return GCodeResult::ok;
			}
#endif
			workplaceCoordinates[GetMovementState(gb).currentCoordinateSystem][axis] = -gb.GetDistance();
			seen = true;
		}
	}

	if (seen)
	{
		reprap.MoveUpdated();
	}
	else
	{
		reply.printf("Axis offsets:");
		for (size_t axis = 0; axis < numVisibleAxes; axis++)
		{
			reply.catf(" %c%.2f", axisLetters[axis], -(double)(gb.InverseConvertDistance(workplaceCoordinates[0][axis])));
		}
	}

	return GCodeResult::ok;
}

// Set workspace coordinates
GCodeResult GCodes::GetSetWorkplaceCoordinates(GCodeBuffer& gb, const StringRef& reply, bool compute) THROWS(GCodeException)
{
	// No P parameter or P0 (LinuxCNC extension) means use current coordinate system
	uint32_t cs = 0;
	bool dummySeen;
	gb.TryGetLimitedUIValue('P', cs, dummySeen, NumCoordinateSystems + 1);		// allow 0..NumCoordinateSystems inclusive
	MovementState& ms = GetMovementState(gb);
	if (cs == 0)
	{
		cs = ms.currentCoordinateSystem + 1;
	}

	bool seen = false;
	for (size_t axis = 0; axis < numVisibleAxes; axis++)
	{
		if (gb.Seen(axisLetters[axis]))
		{
			const float coord = gb.GetDistance();
			if (!seen)
			{
				if (!LockAllMovementSystemsAndWaitForStandstill(gb))			// make sure the user coordinates are stable and up to date
				{
					return GCodeResult::notFinished;
				}
#if SUPPORT_ASYNC_MOVES
				// Now that we have synced, we need only continue if we are primary
				if (!gb.Executing())
				{
					return GCodeResult::ok;
				}
#endif
				seen = true;
			}
			workplaceCoordinates[cs - 1][axis] = (compute) ? ms.currentUserPosition[axis] - coord : coord;
		}
	}

	if (seen)
	{
		reprap.MoveUpdated();
		String<StringLengthLoggedCommand> scratch;
		gb.AppendFullCommand(scratch.GetRef());
		platform.Message(MessageType::LogInfo, scratch.c_str());
	}
	else
	{
		reply.printf("Origin of workplace %" PRIu32 ":", cs);
		for (size_t axis = 0; axis < numVisibleAxes; axis++)
		{
			reply.catf(" %c%.2f", axisLetters[axis], (double)gb.InverseConvertDistance(workplaceCoordinates[cs - 1][axis]));
		}
	}
	return GCodeResult::ok;
}

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE

// Save all the workplace coordinate offsets to file returning true if successful. Used by M500 and by SaveResumeInfo.
bool GCodes::WriteWorkplaceCoordinates(FileStore *f) const noexcept
{
	if (!f->Write("; Workplace coordinates\n"))
	{
		return false;
	}

	for (size_t cs = 0; cs < NumCoordinateSystems; ++cs)
	{
		String<StringLength100> scratchString;
		scratchString.printf("G10 L2 P%u", cs + 1);
		for (size_t axis = 0; axis < numVisibleAxes; ++axis)
		{
			scratchString.catf(" %c%.2f", axisLetters[axis], (double)workplaceCoordinates[cs][axis]);
		}
		scratchString.cat('\n');
		if (!f->Write(scratchString.c_str()))
		{
			return false;
		}
	}

	return true;
}

# if SUPPORT_COORDINATE_ROTATION

bool GCodes::WriteCoordinateRotation(FileStore *f, const MovementState& ms) const noexcept
{
	String<StringLength100> buf;
	if (ms.g68Angle != 0.0)
	{
		buf.printf("G68 X%.3f Y%.3f R%.2f\n", (double)ms.g68Centre[0], (double)ms.g68Centre[1], (double)ms.g68Angle);
	}
	else
	{
		buf.copy("G69\n");
	}
	return f->Write(buf.c_str());
}

# endif
#endif

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE || HAS_EMBEDDED_FILES

// Handle M37 to simulate a whole file
GCodeResult GCodes::SimulateFile(GCodeBuffer& gb, const StringRef &reply, const StringRef& file, bool updateFile) THROWS(GCodeException)
{
	if (reprap.GetPrintMonitor().IsPrinting())
	{
		reply.copy("cannot simulate while a file is being printed");
		return GCodeResult::error;
	}

# if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES
	if (
#  if HAS_SBC_INTERFACE
		reprap.UsingSbcInterface() ||
#  endif
		QueueFileToPrint(file.c_str(), reply))
# endif
	{
		if (!IsSimulating())
		{
			// Ensure that lastKnownEndpoints is up to date with the current endpoints for drives that are owned and may have been moved
			// Also save the current tool for each machine state, the feed rate, and job file position (if any)
			// It is convenient to use a RestorePoint to save these, however we don't make use of the coordinates in the RestorePoint when the simulation ends, so we could use a smaller struct instead
			for (MovementState& ms : moveStates)
			{
				ms.SaveOwnDriveCoordinates();
				ms.SavePosition(SimulationRestorePointNumber, numVisibleAxes, gb.LatestMachineState().feedRate, gb.GetJobFilePosition());
			}

			// Now that lastKnownEndpoints is up to date, save it
			MovementState::SaveEndpointsBeforeSimulating();

			// Pretend that all axes have been homed
			axesVirtuallyHomed = AxesBitmap::MakeLowestNBits(numVisibleAxes);
		}
		simulationTime = 0.0;
		exitSimulationWhenFileComplete = true;
# if HAS_SBC_INTERFACE
		updateFileWhenSimulationComplete = updateFile && !reprap.UsingSbcInterface();
# else
		updateFileWhenSimulationComplete = updateFile;
# endif
		simulationMode = SimulationMode::normal;
		reprap.GetMove().Simulate(simulationMode);
		reprap.GetPrintMonitor().StartingPrint(file.c_str());
		StartPrinting(true);
		reply.printf("Simulating print of file %s", file.c_str());
		return GCodeResult::ok;
	}

	return GCodeResult::error;
}

// Handle M37 to change the simulation mode
GCodeResult GCodes::ChangeSimulationMode(GCodeBuffer& gb, const StringRef &reply, SimulationMode newSimMode) THROWS(GCodeException)
{
	if (newSimMode != simulationMode)
	{
		if (!LockAllMovementSystemsAndWaitForStandstill(gb))
		{
			return GCodeResult::notFinished;
		}

		if (newSimMode == SimulationMode::off)
		{
			EndSimulation(&gb);
		}
		else
		{
			if (!IsSimulating())
			{
				// Starting a new simulation, so save the current position
				axesVirtuallyHomed = AxesBitmap::MakeLowestNBits(numVisibleAxes);	// pretend all axes are homed
				for (MovementState& ms : moveStates)
				{
					ms.SaveOwnDriveCoordinates();
					ms.SavePosition(SimulationRestorePointNumber, numVisibleAxes, gb.LatestMachineState().feedRate, gb.GetJobFilePosition());
				}
				MovementState::SaveEndpointsBeforeSimulating();
			}
			simulationTime = 0.0;
		}
		exitSimulationWhenFileComplete = updateFileWhenSimulationComplete = false;
		simulationMode = newSimMode;
		reprap.GetMove().Simulate(newSimMode);
	}
	return GCodeResult::ok;
}

#endif

// Handle M577
GCodeResult GCodes::WaitForPin(GCodeBuffer& gb, const StringRef &reply) THROWS(GCodeException)
{
	AxesBitmap endstopsToWaitFor;
	for (size_t axis = 0; axis < numTotalAxes; ++axis)
	{
		if (gb.Seen(axisLetters[axis]))
		{
			endstopsToWaitFor.SetBit(axis);
		}
	}

	InputPortsBitmap portsToWaitFor;
	if (gb.Seen('P'))
	{
		uint32_t inputNumbers[MaxGpInPorts];
		size_t numValues = MaxGpInPorts;
		gb.GetUnsignedArray(inputNumbers, numValues, false);
		portsToWaitFor = InputPortsBitmap::MakeFromArray(inputNumbers, numValues);
	}

	const bool activeHigh = (!gb.Seen('S') || gb.GetUIValue() >= 1);
	Platform& pfm = platform;
	const bool ok = endstopsToWaitFor.IterateWhile([&pfm, activeHigh](unsigned int axis, unsigned int) noexcept -> bool
								{
									const bool isStopped = pfm.GetEndstops().Stopped(axis);
									return isStopped == activeHigh;
								}
							 )
				&& portsToWaitFor.IterateWhile([&pfm, activeHigh](unsigned int port, unsigned int) noexcept -> bool
								{
									return (port >= MaxGpInPorts || pfm.GetGpInPort(port).GetState() == activeHigh);
								}
							 );
	return (ok) ? GCodeResult::ok : GCodeResult::notFinished;
}

// Handle M581
GCodeResult GCodes::ConfigureTrigger(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	if (gb.GetCommandFraction() > 1) { return GCodeResult::warningNotSupported; }
	const unsigned int triggerNumber = gb.GetLimitedUIValue('T', MaxTriggers);
	return triggers[triggerNumber].Configure(triggerNumber, gb, reply);
}

// Handle M582
GCodeResult GCodes::CheckTrigger(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	const unsigned int triggerNumber = gb.GetLimitedUIValue('T', MaxTriggers);
	const bool unconditional = gb.Seen('S') && gb.GetUIValue() == 1;
	if (unconditional || triggers[triggerNumber].CheckLevel(triggerNumber))
	{
		triggersPending.SetBit(triggerNumber);
	}
	return GCodeResult::ok;
}

// Deal with a M584
GCodeResult GCodes::DoDriveMapping(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	if (!LockAllMovementSystemsAndWaitForStandstill(gb))		// we also rely on this to retrieve the current motor positions to moveBuffer
	{
		return GCodeResult::notFinished;
	}

	bool seen = false, seenExtrude = false;
	GCodeResult rslt = GCodeResult::ok;
	const char *_ecv_array lettersToTry = AllowedAxisLetters;

#if SUPPORT_CAN_EXPANSION
	AxesBitmap axesToUpdate;
#endif

	const AxisWrapType newAxesType = (gb.Seen('R')) ? (AxisWrapType)gb.GetLimitedUIValue('R', (unsigned int)AxisWrapType::undefined) : AxisWrapType::undefined;
	const bool seenS = gb.Seen('S');
	const bool newAxesAreNistRotational = seenS && gb.GetLimitedUIValue('S', 2) == 1;
	Move& move = reprap.GetMove();

	// Remote drivers on boards that have not reported yet are accepted
	const auto reportIfMissing = [&reply](DriverId driver) noexcept -> bool
	{
#if SUPPORT_CAN_EXPANSION
		if (driver.IsRemote())
		{
			const ExpansionBoardData * const data = reprap.GetExpansion().GetBoardDetails(driver.boardAddress);
			if (data == nullptr || driver.localDriver < data->numDrivers)
			{
				return false;
			}
		}
		else
#endif
		if (driver.localDriver < NumDirectDrivers)
		{
			return false;
		}

#if SUPPORT_CAN_EXPANSION
		reply.lcatf("Driver %u.%u does not exist", driver.boardAddress, driver.localDriver);
#else
		reply.lcatf("Driver %u does not exist", driver.localDriver);
#endif
		return true;
	};

	char c;
	while ((c = *lettersToTry) != 0)
	{
		if (gb.Seen(c))
		{
			// Found an axis letter. Get the drivers to assign to this axis.
			seen = true;
			size_t numValues = MaxDriversPerAxis;
			DriverId drivers[MaxDriversPerAxis];
			gb.GetDriverIdArray(drivers, numValues);

			// Check the driver array for out-of-range drives
			for (size_t i = 0; i < numValues; )
			{
				if (reportIfMissing(drivers[i]))
				{
					rslt = GCodeResult::error;
					--numValues;
					for (size_t j = i; j < numValues; ++j)
					{
						drivers[j] = drivers[j + 1];
					}
				}
				else
				{
					++i;
				}
			}
			// Find the drive number allocated to this axis, or allocate a new one if necessary
			size_t drive = 0;
			while (drive < numTotalAxes && axisLetters[drive] != c)
			{
				++drive;
			}
			if (drive < MaxAxes)
			{
				if (drive == numTotalAxes)
				{
					// We are creating a new axis
					axisLetters[drive] = c;								// assign the drive to this drive letter
					allAxisLetters.SetBit((c >= 'a') ? c - ('a' - 26) : c - 'A');	// update the map of all parameters that can be axis letters
					const AxisWrapType wrapType = (newAxesType != AxisWrapType::undefined) ? newAxesType
													: (c >= 'A' && c <= 'D') ? AxisWrapType::wrapAt360			// default A thru D to rotational but not continuous
														: AxisWrapType::noWrap;									// default other axes to linear
					const bool isNistRotational = (seenS) ? newAxesAreNistRotational : wrapType != AxisWrapType::noWrap;
					move.SetAxisType(drive, wrapType, isNistRotational);
					++numTotalAxes;
					if (numTotalAxes + numExtruders > MaxAxesPlusExtruders)
					{
						--numExtruders;
					}
					numVisibleAxes = numTotalAxes;						// assume any new axes are visible unless there is a P parameter

					// Set the initial coordinates of the new drive
					float initialCoords[MaxAxes];
					move.GetKinematics().GetAssumedInitialPosition(numTotalAxes, initialCoords);
					for (MovementState& ms : moveStates)
					{
						ms.raw.coords[drive] = initialCoords[drive];	// user has defined a new axis, so set its position
						ToolOffsetInverseTransform(ms);
					}
					reprap.MoveUpdated();
				}
#if SUPPORT_PHASE_STEPPING || SUPPORT_CAN_EXPANSION
				if (move.GetStepMode(drive) == StepMode::phase)
				{
					// Revert to step/dir while the old drivers are still mapped, else the new drivers get the reset and the old ones stay in phase stepping
					(void)move.SetStepMode(drive, StepMode::stepDir, reply);
				}
#endif
				move.SetAxisDriversConfig(drive, numValues, drivers);
#if SUPPORT_CAN_EXPANSION
				axesToUpdate.SetBit(drive);
#endif
			}
		}
		++lettersToTry;
	}

	if (gb.Seen(extrudeLetter))
	{
		seenExtrude = true;
		size_t numValues = min<size_t>(MaxExtruders, MaxAxesPlusExtruders - numTotalAxes);		// extruders take the logical drives from the top down
		DriverId drivers[MaxExtruders];
		gb.GetDriverIdArray(drivers, numValues);
		bool allDriversExist = true;
		for (size_t i = 0; i < numValues; i++)
		{
			if (reportIfMissing(drivers[i]))
			{
				allDriversExist = false;
			}
		}

		if (!allDriversExist)
		{
			rslt = GCodeResult::error;
		}
		else
		{
			numExtruders = numValues;
			for (size_t i = 0; i < numValues; i++)
			{
#if SUPPORT_CAN_EXPANSION || SUPPORT_PHASE_STEPPING
				const size_t drive = ExtruderToLogicalDrive(i);
				if (move.GetStepMode(drive) == StepMode::phase)
				{
					// Revert to step/dir while the old driver is still mapped, else the new driver gets the reset and the old one stays in phase stepping
					(void)move.SetStepMode(drive, StepMode::stepDir, reply);
				}
#endif
				move.SetExtruderDriver(i, drivers[i]);
#if SUPPORT_CAN_EXPANSION
				axesToUpdate.SetBit(drive);
#endif
			}
			if (FilamentMonitor::CheckDriveAssignments(reply) && rslt == GCodeResult::ok)
			{
				rslt = GCodeResult::warning;
			}
		}
	}

	if (gb.Seen('P'))
	{
		seen = true;
		const unsigned int nva = gb.GetUIValue();
		if (nva >= MinVisibleAxes && nva <= numTotalAxes)
		{
			numVisibleAxes = nva;
		}
		else
		{
			reply.lcat("Invalid number of visible axes");
			rslt = GCodeResult::error;
		}
	}

	if (seen || seenExtrude)
	{
#if SUPPORT_3RD_ORDER
		move.UpdateSCurveFlagAndJerk();
#endif
		reprap.MoveUpdated();
#if SUPPORT_CAN_EXPANSION
		rslt = max(rslt, move.UpdateRemoteStepsPerMmAndMicrostepping(axesToUpdate, reply));
#endif
		return rslt;
	}

	reply.copy("Driver assignments:");
	bool printed = false;
	for (size_t axis = 0; axis < numTotalAxes; ++ axis)
	{
		reply.cat(' ');
		const AxisDriversConfig& axisConfig = move.GetAxisDriversConfig(axis);
		if (move.IsAxisRotational(axis))
		{
			reply.cat("(r)");
		}
		if (move.IsAxisContinuous(axis))
		{
			reply.cat("(c)");
		}
#if 0	// shortcut axes not implemented yet
		if (move.IsAxisShortcutAllowed(axis))
		{
			reply.cat("(s)");
		}
#endif

		char c1 = axisLetters[axis];
		for (size_t i = 0; i < axisConfig.numDrivers; ++i)
		{
			printed = true;
			const DriverId id = axisConfig.driverNumbers[i];
			reply.catf("%c" PRIdriverId, c1, DRIVER_ID_PRINT_ARGS(id));
			c1 = ':';
		}
	}
	if (numExtruders != 0)
	{
		reply.cat(' ');
		char c1 = extrudeLetter;
		for (size_t extruder = 0; extruder < numExtruders; ++extruder)
		{
			const DriverId id = move.GetExtruderDriver(extruder);
			reply.catf("%c" PRIdriverId, c1, DRIVER_ID_PRINT_ARGS(id));
			c1 = ':';
		}
	}
	if (!printed)
	{
		reply.cat(" none");
	}
	reply.catf(", %u axes visible", numVisibleAxes);
	return GCodeResult::ok;
}

#if SUPPORT_REMOTE_COMMANDS

// Switch the board into expansion mode. We map all drivers to individual axes.
void GCodes::SwitchToExpansionMode() noexcept
{
	numExtruders = 0;
	numVisibleAxes = numTotalAxes = NumDirectDrivers;
	memcpy(axisLetters, AllowedAxisLetters, sizeof(axisLetters));
	for (size_t axis = 0; axis < NumDirectDrivers; ++axis)
	{
		DriverId driver;
		driver.SetLocal(axis);
		reprap.GetMove().SetAxisDriversConfig(axis, 1, &driver);
	}
	isRemotePrinting = false;
}

#endif

// Deal with a M905
GCodeResult GCodes::SetDateTime(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	tm timeInfo;
	(void)platform.GetDateTime(timeInfo);
	bool seen = false;

	if (gb.Seen('P'))
	{
		seen = true;

		// Set date
		String<12> dateString;
		gb.GetPossiblyQuotedString(dateString.GetRef());
		if (SafeStrptime(dateString.c_str(), "%Y-%m-%d", &timeInfo) == nullptr)
		{
			reply.copy("Invalid date format");
			return GCodeResult::error;
		}
	}

	if (gb.Seen('S'))
	{
		seen = true;

		// Set time
		String<12> timeString;
		gb.GetPossiblyQuotedString(timeString.GetRef());
		if (SafeStrptime(timeString.c_str(), "%H:%M:%S", &timeInfo) == nullptr)
		{
			reply.copy("Invalid time format");
			return GCodeResult::error;
		}
	}

	if (seen)
	{
		platform.SetDateTime(mktime(&timeInfo));
	}
	else
	{
		// Report current date and time
		if (platform.IsDateTimeSet())
		{
			reply.printf("Current date and time: %04u-%02u-%02u %02u:%02u:%02u",
					timeInfo.tm_year + 1900, timeInfo.tm_mon + 1, timeInfo.tm_mday,
					timeInfo.tm_hour, timeInfo.tm_min, timeInfo.tm_sec);
		}
		else
		{
			reply.copy("Clock has not been set");
		}
	}

	return GCodeResult::ok;
}

#if HAS_WIFI_NETWORKING || NUM_ASYNC_CHANNELS != 0 || HAS_MASS_STORAGE || HAS_SBC_INTERFACE

// Handle M997
GCodeResult GCodes::UpdateFirmware(GCodeBuffer& gb, const StringRef &reply) THROWS(GCodeException)
{
	if (!LockAllMovementSystemsAndWaitForStandstill(gb))
	{
		return GCodeResult::notFinished;
	}

#if SUPPORT_CAN_EXPANSION
	if (gb.Seen('B'))
	{
		const uint32_t boardNumber = gb.GetCanAddress('B', true, true);
		if (boardNumber != CanInterface::GetCanAddress())
		{
			return reprap.GetExpansion().UpdateRemoteFirmware(boardNumber, gb, reply);
		}
	}
#endif

#if NUM_ASYNC_CHANNELS != 0 && ALLOW_ARBITRARY_PANELDUE_PORT	// Disabled until we allow PanelDue on another port
	if (gb.Seen('A'))
	{
		serialChannelForPanelDueFlashing = gb.GetLimitedUIValue('A', NumSerialChannels, 1);
	}
#endif

#ifdef DUET3_ATE
	Duet3Ate::PowerOffEUT();
#endif

	reprap.GetHeat().SwitchOffAll(true);				// turn all heaters off because the main loop may get suspended
	DisableDrives();									// all motors off

	if (firmwareUpdateModuleMap.IsEmpty())				// have we worked out which modules to update?
	{
		// Find out which modules we have been asked to update
		if (gb.Seen('S'))
		{
			uint32_t modulesToUpdate[5];
			size_t numUpdateModules = ARRAY_SIZE(modulesToUpdate);
			gb.GetLimitedUnsignedArray('S', modulesToUpdate, numUpdateModules, FirmwareUpdater::NumUpdateModules, false);
			for (size_t i = 0; i < numUpdateModules; i++)
			{
				firmwareUpdateModuleMap.SetBit(modulesToUpdate[i]);
			}
		}
		else
		{
			firmwareUpdateModuleMap.SetBit(0);			// no modules specified, so update module 0 to match old behaviour
		}

		if (firmwareUpdateModuleMap.IsEmpty())
		{
			return GCodeResult::ok;						// nothing to update
		}

		String<MaxFilenameLength> filenameString;
		if (gb.Seen('P'))
		{
			if (firmwareUpdateModuleMap.CountSetBits() > 1)
			{
				reply.copy("Filename can only be provided when updating exactly one module");
				firmwareUpdateModuleMap.Clear();
				return GCodeResult::error;
			}
			gb.GetQuotedString(filenameString.GetRef());
		}

		// Check prerequisites of all modules to be updated, if any are not met then don't update any of them
#if HAS_WIFI_NETWORKING || NUM_ASYNC_CHANNELS != 0
		const auto result = FirmwareUpdater::CheckFirmwareUpdatePrerequisites(
				firmwareUpdateModuleMap, gb, reply,
# if NUM_ASYNC_CHANNELS != 0
				serialChannelForPanelDueFlashing,
# else
				0,
# endif
				filenameString.GetRef());
		if (result != GCodeResult::ok)
		{
			firmwareUpdateModuleMap.Clear();
			return result;
		}
#endif
		if (firmwareUpdateModuleMap.IsBitSet(0) && !reprap.CheckFirmwareUpdatePrerequisites(reply, filenameString.GetRef()))
		{
			firmwareUpdateModuleMap.Clear();
			return GCodeResult::error;
		}
	}

	// If we get here then we have the module map, and all prerequisites are satisfied
	isFlashing = true;										// this tells the web interface and PanelDue that we are about to flash firmware
	if (!gb.DoDwellTime(1000))								// wait a second so all HTTP clients and PanelDue are notified
	{
		return GCodeResult::notFinished;
	}

	gb.SetState(GCodeState::flashing1);
	return GCodeResult::ok;
}

#endif

#if SUPPORT_PHASE_STEPPING || SUPPORT_CAN_EXPANSION

// Deal with M970
GCodeResult GCodes::ConfigureStepMode(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	constexpr int8_t kvSubCommand = 1;
	constexpr int8_t kaSubCommand = 2;
	constexpr int8_t correctionSubCommand = 3;

	bool seen = false;
	Move& move = reprap.GetMove();
	int8_t commandFraction = gb.GetCommandFraction();
	if (commandFraction == correctionSubCommand)
	{
		// The phase correction is a property of the driver, not the axis
		gb.MustSee('P');
		const DriverId id = gb.GetDriverId();
		if (gb.Seen('S') && !LockAllMovementSystemsAndWaitForStandstill(gb))
		{
			return GCodeResult::notFinished;
		}
		if (id.IsRemote())
		{
#if SUPPORT_CAN_EXPANSION
			CanMessageGenericConstructor cons(M970Point3Params);
			cons.PopulateFromCommand(gb);
			return cons.SendAndGetResponse(CanMessageType::m970p3, id.boardAddress, reply);
#else
			reply.copy("Phase correction is not supported on remote drivers");
			return GCodeResult::error;
#endif
		}
#if SUPPORT_PHASE_STEPPING
		if (id.localDriver >= move.GetNumActualDirectDrivers())
		{
			reply.printf("Driver number %u out of range", id.localDriver);
			return GCodeResult::error;
		}
		return PhaseStep::ConfigureCorrection(id.localDriver, gb, reply);
#else
		reply.copy("Local drivers on this board do not support phase stepping");
		return GCodeResult::error;
#endif
	}

	for (size_t axis = 0; axis < numTotalAxes; axis++)
	{
		if (gb.Seen(axisLetters[axis]))
		{
			if (!seen && !LockAllMovementSystemsAndWaitForStandstill(gb))
			{
				return GCodeResult::notFinished;
			}

			seen = true;
			switch (commandFraction)
			{
			case -1:
				{
					const StepMode mode = (StepMode)gb.GetLimitedUIValue(axisLetters[axis], (uint32_t) StepMode::unknown);
					const bool ret = move.SetStepMode(axis, mode, reply);
					if (!ret)
					{
						if (reply.IsEmpty())
						{
							reply.printf("Could not set step mode for axis %c to mode %u", axisLetters[axis], (uint16_t)mode);
						}
						return GCodeResult::error;
					}
					break;
				}
			case kvSubCommand:
			case kaSubCommand:
				{
					const float value = gb.GetLimitedFValue(axisLetters[axis], 0, FLT_MAX);
					const GCodeResult rslt = move.ConfigurePhaseStepping(axis, value, commandFraction == kvSubCommand ? PhaseStepConfig::kv : PhaseStepConfig::ka, reply);
					if (rslt != GCodeResult::ok)
					{
						return rslt;
					}
					break;
				}
			}
		}
	}

	if (gb.Seen(extrudeLetter))
	{
		if (!seen && !LockAllMovementSystemsAndWaitForStandstill(gb))
		{
			return GCodeResult::notFinished;
		}

		seen = true;
		switch (commandFraction)
		{
		case -1:
			{
				uint32_t eVals[MaxExtruders];
				size_t eCount = numExtruders;
				gb.GetLimitedUnsignedArray(extrudeLetter, eVals, eCount, (uint32_t)StepMode::unknown, true);

				for (size_t e = 0; e < eCount; e++)
				{
					const bool ret = move.SetStepMode(ExtruderToLogicalDrive(e), (StepMode)eVals[e], reply);
					if (!ret)
					{
						if (reply.IsEmpty())
						{
							reply.printf("Could not set step mode for extruder %u to mode %lu", e, eVals[e]);
						}
						return GCodeResult::error;
					}
				}
				break;
			}
		case kvSubCommand:
		case kaSubCommand:
			{
				float eVals[MaxExtruders];
				size_t eCount = numExtruders;
				gb.GetLimitedFloatArray(extrudeLetter, eVals, eCount, 0.0, FLT_MAX, true);

				for (size_t e = 0; e < eCount; e++)
				{
					const GCodeResult rslt = move.ConfigurePhaseStepping(ExtruderToLogicalDrive(e), eVals[e], commandFraction == kvSubCommand ? PhaseStepConfig::kv : PhaseStepConfig::ka, reply);
					if (rslt != GCodeResult::ok)
					{
						return rslt;
					}
				}
				break;
			}
		}
	}

	if (seen)
	{
#if SUPPORT_3RD_ORDER
		move.UpdateSCurveFlagAndJerk();
#endif
		reprap.MoveUpdated();
	}
	else
	{
		switch (commandFraction)
		{
		case -1:
			reply.copy("Axis step mode - ");
			for (size_t axis = 0; axis < numTotalAxes; ++axis)
			{
				reply.catf("%c:%lu, ", axisLetters[axis], (uint32_t)move.GetStepMode(axis));
			}
			reply.cat("E");
			for (size_t extruder = 0; extruder < numExtruders; extruder++)
			{
				reply.catf(":%lu", (uint32_t)move.GetStepMode(ExtruderToLogicalDrive(extruder)));
			}
			break;
		case kvSubCommand:
		case kaSubCommand:
			reply.printf("Axis phase step K%c - ", commandFraction == kvSubCommand ? 'v' : 'a');
			for (size_t axis = 0; axis < numTotalAxes; ++axis)
			{
				reply.catf("%c:%f, ", axisLetters[axis],
						commandFraction == kvSubCommand ?
								(double)move.GetPhaseStepParams(axis).Kv :
								(double)move.GetPhaseStepParams(axis).Ka
				);
			}
			reply.cat("E");
			for (size_t extruder = 0; extruder < numExtruders; extruder++)
			{
				reply.catf(":%f",
						commandFraction == kvSubCommand ?
							(double)move.GetPhaseStepParams(ExtruderToLogicalDrive(extruder)).Kv :
							(double)move.GetPhaseStepParams(ExtruderToLogicalDrive(extruder)).Ka
				);
			}
			break;
		default:
			return GCodeResult::warningNotSupported;
		}
	}
	return GCodeResult::ok;
}

#endif

// Deal with M569
GCodeResult GCodes::ConfigureDriver(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	if (gb.GetCommandFraction() == 2 && gb.Seen('S') && !LockAllMovementSystemsAndWaitForStandstill(gb))
	{
		return GCodeResult::notFinished;
	}
	gb.MustSee('P');
	size_t drivesCount = numVisibleAxes;
	DriverId driverIds[drivesCount];
	gb.GetDriverIdArray(driverIds, drivesCount);

	bool const isSetOfReadings = (gb.GetCommandFraction() == 3 || gb.GetCommandFraction() == 8 );
	if (isSetOfReadings)
	{
		reply.copy("[");
	}

	// Hangprinter needs M569 to support multiple P parameters in M569.3, M569.4, and M569.8. This poses a problem for other uses of M569 because the output may be too long
	// to fit in the reply buffer, and we can only use an OutputBuffer instead if the overall result is success.
	// Therefore we only support multiple P parameters for subfunctions 3, 4, and 8.
	GCodeResult res = GCodeResult::ok;
	for (size_t i = 0; i < drivesCount; ++i)
	{
		DriverId const id = driverIds[i];
		res =
#if SUPPORT_CAN_EXPANSION
			(id.IsRemote())
				? CanInterface::ConfigureRemoteDriver(id, gb, reply)
					:
#endif
					reprap.GetMove().ConfigureLocalDriver(gb, reply, id.localDriver);
#if SUPPORT_CAN_EXPANSION
		// If it's M569 with an S parameter then store the direction setting
		if (res <= GCodeResult::warning && gb.GetCommandFraction() <= 0 && id.IsRemote())
		{
			bool direction;
			bool seen = false;
			if (gb.TryGetBValue('S', direction, seen))
			{
				reprap.GetExpansion().StoreDriverDirection(id, direction);
			}
			uint32_t mode;
			if (gb.TryGetUIValue('D', mode, seen))
			{
				reprap.GetExpansion().StoreDriverMode(id, mode);
			}
			if (seen)
			{
				reprap.BoardsUpdated();
			}
		}
#endif
		if (res != GCodeResult::ok || (!isSetOfReadings && gb.GetCommandFraction() != 4))
		{
			break;
		}
	}

	if (isSetOfReadings && res == GCodeResult::ok)
	{
		reply.cat(" ],\n");
	}
	return res;
}

#if SUPPORT_COORDINATE_ROTATION

// Handle G68
GCodeResult GCodes::HandleG68(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	if (!LockCurrentMovementSystemAndWaitForStandstill(gb))
	{
		return GCodeResult::notFinished;
	}

#if SUPPORT_ASYNC_MOVES
	if (gb.Executing())
#endif
	{
		if (gb.CurrentFileMachineState().selectedPlane != 0)
		{
			reply.copy("this command may only be used when the selected plane is XY");
			return GCodeResult::error;
		}

		MovementState& ms = GetMovementState(gb);
		if (gb.Seen('R'))
		{
			const float angle = gb.GetFValue();
			gb.MustSee('A', 'X');
			const float centreX = gb.GetFValue();
			gb.MustSee('B', 'Y');
			const float centreY = gb.GetFValue();

			ms.g68Centre[0] = centreX + GetWorkplaceOffset(gb, 0);
			ms.g68Centre[1] = centreY + GetWorkplaceOffset(gb, 1);
#if SUPPORT_ASYNC_MOVES
			const float oldG68Angle = ms.g68Angle;
#endif
			if (gb.Seen('I'))
			{
				ms.g68Angle += angle;
			}
			else
			{
				ms.g68Angle = angle;
			}
#if SUPPORT_ASYNC_MOVES
			if (ms.g68Angle != 0.0 && oldG68Angle == 0.0)
			{
				// We have just started doing coordinate rotation, so if we own axis letter X we need to own Y and vice versa
				// Simplest is just to say we don't own either in the axis letters bitmap
				ms.ReleaseAxisLetter('X');
				ms.ReleaseAxisLetter('Y');
			}
#endif
			UpdateCurrentUserPosition(gb);
			reprap.MoveUpdated();
		}
		else
		{
			reply.printf("XY rotation %.2f degrees centred on [%.3f %.3f]", (double)ms.g68Angle, (double)ms.g68Centre[0], (double)ms.g68Centre[1]);
		}
	}
	return GCodeResult::ok;
}

// Account for coordinate rotation. Only called when the angle to rotate is nonzero, so we don't check that here.
void GCodes::RotateCoordinates(const MovementState& ms, float angleDegrees, float coords[2]) const noexcept
{
	const float angle = angleDegrees * DegreesToRadians;
	const float newX = (coords[0] - ms.g68Centre[0]) * cosf(angle) - (coords[1] - ms.g68Centre[1]) * sinf(angle) + ms.g68Centre[0];
	const float newY = (coords[0] - ms.g68Centre[0]) * sinf(angle) + (coords[1] - ms.g68Centre[1]) * cosf(angle) + ms.g68Centre[1];
	coords[0] = newX;
	coords[1] = newY;
}

#endif

// Change a live extrusion factor
void GCodes::ChangeExtrusionFactor(unsigned int extruder, float factor, bool immediate) noexcept
{
	const float multiplier = factor/extrusionFactors[extruder];
	extrusionFactors[extruder] = factor;
	if (immediate)
	{
		for (MovementState& ms : moveStates)
		{
			ms.ChangeExtrusionFactor(extruder, multiplier);
		}
	}
	reprap.MoveUpdated();
}

// Deploy the Z probe unless it has already been deployed explicitly
// The required next state must be set up (e.g. by gb.SetState()) before calling this
void GCodes::DeployZProbe(GCodeBuffer& gb) noexcept
{
	auto zp = platform.GetEndstops().GetZProbe(currentZProbeNumber);
	if (zp.IsNotNull() && zp->GetProbeType() != ZProbeType::none && !zp->IsDeployedByUser())
	{
		String<StringLength20> fileName;
		fileName.printf(DEPLOYPROBE "%u.g", currentZProbeNumber);
		if (!DoFileMacro(gb, fileName.c_str(), false, SystemHelperMacroCode))
		{
			VariableSet vars;
			try
			{
				vars.InsertNewParameter("K", ExpressionValue((int32_t)currentZProbeNumber));
			}
			catch (const GCodeException&) { }
			DoFileMacro(gb, DEPLOYPROBE ".g", false, SystemHelperMacroCode, vars);
		}
	}
}

// Retract the Z probe unless it was deployed explicitly (in which case, wait for the user to retract it explicitly)
// The required next state must be set up (e.g. by gb.SetState()) before calling this
void GCodes::RetractZProbe(GCodeBuffer& gb) noexcept
{
	auto zp = platform.GetEndstops().GetZProbe(currentZProbeNumber);
	if (zp.IsNotNull() && zp->GetProbeType() != ZProbeType::none && !zp->IsDeployedByUser())
	{
		String<StringLength20> fileName;
		fileName.printf(RETRACTPROBE "%u.g", currentZProbeNumber);
		if (!DoFileMacro(gb, fileName.c_str(), false, SystemHelperMacroCode))
		{
			VariableSet vars;
			try
			{
				vars.InsertNewParameter("K", ExpressionValue((int32_t)currentZProbeNumber));
			}
			catch (const GCodeException&) { }
			DoFileMacro(gb, RETRACTPROBE ".g", false, SystemHelperMacroCode, vars);
		}
	}
}

// Process a whole-line comment returning true if completed
bool GCodes::ProcessWholeLineComment(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	static const char *_ecv_array const StartStrings[] =
	{
		"printing object",			// slic3r
		"MESH",						// Cura
		"process",					// S3D
		"stop printing object",		// slic3r
		"layer",					// S3D "; layer 1, z=0.200"
		"LAYER",					// Ideamaker, Cura (followed by layer number starting at zero)
		"; --- layer",				// KiriMoto (the line starts with ;;)
		"BEGIN_LAYER_OBJECT z=",	// KISSlicer (followed by Z height)
		"HEIGHT",					// Ideamaker
		"PRINTING",					// Ideamaker
		"REMAINING_TIME",			// Ideamaker
		"LAYER_CHANGE"				// SuperSlicer
	};

	String<StringLength100> comment;
	gb.GetCompleteParameters(comment.GetRef());
	const char *_ecv_array fullText = comment.c_str();
	while (*fullText == ' ')
	{
		++fullText;
	}

	for (size_t i = 0; i < ARRAY_SIZE(StartStrings); ++i)
	{
		if (StringStartsWith(fullText, StartStrings[i]))
		{
			const char *_ecv_array text = fullText + strlen(StartStrings[i]);
			if (!isAlpha(*text) && *text != '_')			// need this test to avoid recognising "processName" as "process"
			{
				while (*text == ' ' || *text == ':')
				{
					++text;
				}

				switch (i)
				{
				case 1:		// MESH (Cura)
					if (StringStartsWith(text, "NONMESH"))
					{
						StopObject(gb);
					}
					else
					{
						StartObject(gb, text);
					}
					break;

				case 9:		// PRINTING (Ideamaker)
					if (StringStartsWith(text, "NON-OBJECT"))
					{
						StopObject(gb);
					}
					else
					{
						StartObject(gb, text);
					}
					break;

				case 0:		// printing object (slic3r)
				case 2:		// process (S3D)
					StartObject(gb, text);
					break;

				case 3:		// stop printing object
					StopObject(gb);
					break;

				case 4:		// layer (counting from 1)
				case 5:		// layer (counting from 0)
				case 6:		// layer (counting from 0)
					{
						const char *_ecv_array endptr;
						const int32_t layer = StrToI32(text, &endptr);		// IdeaMaker uses negative layer numbers for the raft, so read a signed number here
						if (endptr != text && layer >= 0)
						{
							reprap.GetPrintMonitor().SetLayerNumber((uint32_t)((i == 4) ? layer : layer + 1));
						}
						text = endptr;
						if (!StringStartsWith(text, ", z = "))				// S3D gives us the height too
						{
							break;
						}
						text += 6;			// skip ", z = "
					}
					[[fallthrough]];
				case 7:		// new layer, but we are given the Z height, not the layer number
				case 8:
					{
						const char *_ecv_array endptr;
						const float layerZ = SafeStrtof(text, &endptr);
						if (endptr != text)
						{
							reprap.GetPrintMonitor().SetLayerZ(layerZ);
						}
					}
					break;

				case 10:	// REMAINING_TIME (Ideamaker), followed by time in seconds as an integer
					{
						const char *_ecv_array endptr;
						const uint32_t secondsRemaining = StrToU32(text, &endptr);
						if (endptr != text)
						{
							reprap.GetPrintMonitor().SetSlicerTimeLeft((float)secondsRemaining);
						}
					}
					break;

				case 11:	// LAYER_CHANGE (SuperSlicer). No layer number provided.
					reprap.GetPrintMonitor().LayerChange();
					break;
				}
				break;
			}
		}
	}
	return true;
}

// Decide what to do with a movement command while a feed hold is active. The job stream and macros wait, so that a macro caught by the hold
// (homing, a tool change) carries on behind the held moves on release instead of losing them. An interactive move gets an error instead,
// because a waiting one would block its channel, and in DWC that is the channel the resume command comes from
bool GCodes::CheckMovementNotHeld(const GCodeBuffer& gb, const StringRef& reply, GCodeResult& result) const noexcept
{
	if (!gb.IsFileChannel() && reprap.GetMove().IsFeedHoldActive())
	{
		if (gb.IsDoingFileMacro())
		{
			result = GCodeResult::notFinished;
		}
		else
		{
			reply.copy("Movement is not allowed while a feed hold is active");
			result = GCodeResult::error;
		}
		return false;
	}
	return true;
}

// Stop every motion system as soon as the jerk limits allow and drop the moves queued behind the stop, ending any feed hold.
// The move in flight still runs out unless it is a homing move, which the ring cancels at once
void GCodes::DiscardQueuedMotion() noexcept
{
	for (MovementState& ms : moveStates)
	{
		TaskCriticalSectionLocker lock;				// keep the Move task out until the waiting move has been discarded, else it can add that move to the ring after StopMoves emptied it
		float stopCoords[MaxAxes];
		reprap.GetMove().StopMoves(ms, stopCoords);
		ToolOffsetInverseTransform(ms, stopCoords, ms.currentUserPosition);	// the user position holds the target of the last move we read, which may be one we have just discarded
		ms.jogReadAheadSaved = false;
		ms.ClearMove();
		ms.positionMayBeInaccurate = true;			// the move in flight may still stop short of its planned end, so re-read the position at the next standstill as well
	}
}

// Drop what the job channels have read beyond the moves DiscardQueuedMotion has just thrown away: the macro frames they are in, the command being parsed
// and, in SBC mode, the codes DSF has already transferred for them. A pause does all of this before a cancel can follow it, a feed hold does not,
// so a job cancelled out of a feed hold would otherwise carry on with those codes as soon as cancel.g has finished
void GCodes::DiscardJobReadAhead() noexcept
{
	for (MovementState& ms : moveStates)
	{
		GCodeBuffer& fgb = *GetFileGCode(ms.GetNumber());
		MutexLocker fileLock(fgb.mutex);			// the SBC task pops this channel's macros too
		AbortStateMachine(fgb);
		while (fgb.LatestMachineState().doingFileMacro)
		{
			fgb.PopState(false);
		}
#if HAS_SBC_INTERFACE
		if (reprap.UsingSbcInterface())
		{
			fgb.Invalidate();						// the SBC task drops the codes it holds for this channel and clears the flag again
			if (fgb.LatestMachineState().lastCodeFromSbc && fgb.GetState() != GCodeState::normal)
			{
				fgb.SetReplyVoid(true);				// DSF has dropped the job's codes, so a frame that survived must not reply later
			}
		}
#endif
		fgb.Init();
		UnlockAll(fgb);
	}
}

// Decide what to do with a G0/G1 while a feed hold is active. The job stream is suspended and macros wait. An interactive move becomes a jog that runs
// ahead of the held moves, so the user position switches from where the held stream had got to in its read-ahead to where the machine actually stands;
// the release restores the read-ahead position, by which time the machine is on its way back to the held position
bool GCodes::AllowJogWhileHeld(GCodeBuffer& gb, const StringRef& reply, GCodeResult& result) noexcept
{
	if (gb.IsFileChannel() || !reprap.GetMove().IsFeedHoldActive())
	{
		return true;
	}
	if (gb.IsDoingFileMacro())
	{
		result = GCodeResult::notFinished;
		return false;
	}
#if SUPPORT_3RD_ORDER
	if (reprap.GetMove().IsUsingSCurve())
	{
		reply.copy("Jogging while a feed hold is active is not supported with S-curve acceleration");
		result = GCodeResult::error;
		return false;
	}
#endif
	if (gb.Seen(extrudeLetter))
	{
		reply.copy("Extrusion is not allowed while a feed hold is active");
		result = GCodeResult::error;
		return false;
	}

	MovementState& ms = GetMovementState(gb);
	if (!reprap.GetMove().CanJogWhileHeld(ms))
	{
		reply.copy("Cannot jog while the feed hold queue is full");
		result = GCodeResult::error;
		return false;
	}
	if (!ms.jogReadAheadSaved && ms.segmentsLeft == 0)				// a move still waiting in the move buffer must go to the Move task before its coordinates are replaced
	{
		// The machine coordinates switch along with the user position, because allocating an axis and segmenting a move both start from them
		memcpyf(ms.readAheadPosition, ms.currentUserPosition, MaxAxes);
		memcpyf(ms.readAheadCoords, ms.raw.coords, MaxAxes);
		reprap.GetMove().GetHeldPosition(ms, ms.raw.coords);
		reprap.GetMove().InverseAxisAndBedTransform(ms.raw.coords, ms.currentTool);
		ToolOffsetInverseTransform(ms);
		ms.jogReadAheadSaved = true;
	}
	return true;
}

void GCodes::GetHeldUserPosition(const MovementState& ms, float coords[MaxAxes]) const noexcept
{
	float machineCoords[MaxAxes];
	reprap.GetMove().GetHeldPosition(ms, machineCoords);
	reprap.GetMove().InverseAxisAndBedTransform(machineCoords, ms.currentTool);
	ToolOffsetInverseTransform(ms, machineCoords, coords);
}

// The pause restore point doubles as the feed hold position, so that G1 R1 and the object model show where the hold stopped.
// A pause in progress or a paused job keeps its own restore point, because M24 must still return to where the job paused
void GCodes::SaveHoldRestorePoints() noexcept
{
	if (!holdRestorePointSaved)
	{
		if (pauseState == PauseState::notPaused)
		{
			for (MovementState& ms : moveStates)
			{
				RestorePoint& rp = ms.GetPauseRestorePoint();
				ms.SavePosition(PauseRestorePointNumber, numVisibleAxes, rp.originalFeedRate, noFilePosition);		// no single channel owns a hold, so the feed rate stays as it was
				GetHeldUserPosition(ms, rp.moveCoords);
			}
			reprap.MoveUpdated();
		}
		holdRestorePointSaved = true;
	}
}

// After a feed hold during which jogs ran, the machine is on its way back to the held position, so the held streams carry on from where their read-ahead had got to.
// Must run before the job channel executes again, so both places that release a hold call it directly behind the release
void GCodes::RestoreReadAheadPositions() noexcept
{
	for (MovementState& ms : moveStates)
	{
		if (ms.jogReadAheadSaved)
		{
			memcpyf(ms.currentUserPosition, ms.readAheadPosition, MaxAxes);
			memcpyf(ms.raw.coords, ms.readAheadCoords, MaxAxes);
			ms.jogReadAheadSaved = false;
		}
	}
}

// The latest request counts, except that nothing replaces a stop-and-abort that the Main task has not carried out yet
void GCodes::RequestFeedHoldAction(FeedHoldRequest request) noexcept
{
	FeedHoldRequest current = feedHoldRequest.load();
	while (current != FeedHoldRequest::stopAndAbort && !feedHoldRequest.compare_exchange_weak(current, request))
	{
	}
}

// Handle M25.1. Without parameters this is a feed hold: all motion decelerates to a stop as soon as the jerk limits allow and M24 carries on from there.
// With S1 the motion stops the same way and then everything is aborted: the queued moves are discarded, the print is stopped like the abort command does it,
// and the macros on all other channels are aborted. Not an emergency stop, so the drivers stay powered and the position is kept
GCodeResult GCodes::DoFeedHold(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	if (gb.IsFileChannel())
	{
		reply.copy("M25.1 is not allowed in the file being printed, use M226 or M0 instead");
		return GCodeResult::error;
	}
	if (IsSimulating())
	{
		reply.copy("M25.1 is not allowed while simulating");
		return GCodeResult::error;
	}

	if (!gb.Seen('S') || gb.GetUIValue() != 1)
	{
		reprap.GetMove().FeedHold();
		return GCodeResult::ok;
	}

	StopAndAbortMotion(gb);
	return GCodeResult::ok;
}

// The M25.1 S1 stop-and-abort: stop as soon as the jerk limits allow, drop everything queued, abort a running or paused print and the macros on every
// channel but the requester's. Also reached from GCodes::Spin for an urgent M25.1 S1 that an input task swallowed, with the Autopause buffer as requester
void GCodes::StopAndAbortMotion(const GCodeBuffer& requester) noexcept
{
	DiscardQueuedMotion();

	if (reprap.GetPrintMonitor().IsPrinting())
	{
		AbortPrint(*FileGCode());					// this takes the forked File2 stream with it and tells the SBC to abort the job
	}
	for (GCodeBuffer *_ecv_null gbp : gcodeSources)
	{
		if (gbp != nullptr && gbp != &requester && !gbp->IsFileChannel() && gbp->IsDoingFileMacro())
		{
			MutexLocker lock(gbp->mutex, AbortLockTimeout);
			AbortPrint(*gbp);
			gbp->Init();							// drop the macro command it was executing, which may be the move we have just discarded
		}
	}
}

// Handle M957
GCodeResult GCodes::RaiseEvent(GCodeBuffer& gb, const StringRef &reply) THROWS(GCodeException)
{
	String<StringLength50> temp;
	gb.MustSee('E');
	gb.GetQuotedString(temp.GetRef(), false);
	temp.ReplaceAll('-', '_');
	const EventType et(temp.c_str());
	if (!et.IsValid())
	{
		reply.copy("Invalid event type");
		return GCodeResult::error;
	}

	const unsigned int devNum = gb.GetLimitedUIValue('D', 256);
	const unsigned int param = (gb.Seen('P')) ? gb.GetUIValue() : 0;
	const CanAddress boardAddress =
#if SUPPORT_CAN_EXPANSION
		(gb.Seen('B')) ? gb.GetCanAddress('B', true, true) : CanInterface::GetCanAddress();
#else
		0;
#endif
	temp.Clear();
	if (gb.Seen('S'))
	{
		gb.GetQuotedString(temp.GetRef(), true);
	}

	const bool added = Event::AddEvent(et, param, boardAddress, devNum, "%s", temp.c_str());
	if (added)
	{
		return GCodeResult::ok;
	}
	reply.copy("a similar event is already queued");
	return GCodeResult::warning;
}

// Process an event. The autoPauseGCode buffer calls this when there is a new event to be processed.
// This is a separate function because it allocates strings on the stack.
void GCodes::ProcessEvent(GCodeBuffer& gb) noexcept
{
	// Get the event message
	String<StringLength100> eventText;
	const MessageType mt = Event::GetTextDescription(eventText.GetRef());

	// Get the name of the macro file that we should look for
	String<StringLength50> macroName;
	Event::GetMacroFileName(macroName.GetRef());

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE || HAS_EMBEDDED_FILES
	if (platform.SysFileExists(macroName.c_str()))
	{
		// Set up the macro parameters
		VariableSet vars;
		Event::GetParameters(vars);
		try
		{
			vars.InsertNewParameter("S", ExpressionValue(StringHandle(eventText.c_str())));
		}
		catch (const GCodeException&) { }

		// Run the macro
		gb.SetState(GCodeState::finishedProcessingEvent);				// cancel the event when we have finished processing it
		if (DoFileMacro(gb, macroName.c_str(), false, AsyncSystemMacroCode, vars))
		{
			return;
		}
	}
#endif

	// We didn't execute the macro, so do the default action
	if (Event::GetDefaultPauseReason() == PrintPausedReason::dontPause)
	{
		platform.MessageF(mt, "%s\n", eventText.c_str());				// record the event on the console and log it
		Event::FinishedProcessing();									// nothing more to do
	}
	else
	{
		// It's a serious event that causes the print to pause by default, so send an alert, also log the message and include it in the DWC console
		platform.MessageF((MessageType)(HttpMessage | (mt & (LogLevelMask | ErrorMessageFlag | WarningMessageFlag))), "%s\n", eventText.c_str());	// log the event
		const bool isPrinting = IsReallyPrinting();
		reprap.SendSimpleAlert(GenericMessage, eventText.c_str(), (isPrinting) ? "Printing paused" : "Event notification");
		if (IsReallyPrinting())
		{
			// We are going to pause. It may need to wait for the movement lock, so do it in a new state.
			gb.SetState(GCodeState::processingEvent);
		}
		else
		{
			Event::FinishedProcessing();
		}
	}
}

#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES

// M38 (SHA1 hash of a file) implementation:
bool GCodes::StartHash(const char* filename) noexcept
{
	// Get a FileStore object
	fileBeingHashed = platform.OpenFile(FS_PREFIX, filename, OpenMode::read);
	if (fileBeingHashed == nullptr)
	{
		return false;
	}

	// Start hashing
	hash.Reset();
	return true;
}

GCodeResult GCodes::AdvanceHash(const StringRef &reply) noexcept
{
	// Read and process some more data from the file
	alignas(4) char buffer[FILE_BUFFER_SIZE];
	const int bytesRead = fileBeingHashed->Read(buffer, FILE_BUFFER_SIZE);
	if (bytesRead != -1)
	{
		hash.Update(buffer, bytesRead);

		if (bytesRead != FILE_BUFFER_SIZE)
		{
			fileBeingHashed->Close();
			fileBeingHashed = nullptr;
			reply.printf("%08" PRIx32, hash.Get());
			return GCodeResult::ok;
		}
		return GCodeResult::notFinished;
	}

	// Something went wrong, we cannot read any more from the file
	fileBeingHashed->Close();
	fileBeingHashed = nullptr;
	reply.copy("error reading file");
	return GCodeResult::error;
}

#endif

// End

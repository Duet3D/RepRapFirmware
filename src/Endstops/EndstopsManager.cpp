/*
 * Endstop.cpp
 *
 *  Created on: 3 Apr 2019
 *      Author: David
 */

#include "EndstopsManager.h"

#include "Endstop.h"
#include "SwitchEndstop.h"
#include "StallDetectionEndstop.h"
#include "GpInPortEndstop.h"
#include "ZProbeEndstop.h"

#include "ZProbe.h"
#include "LocalZProbe.h"
#include "RemoteZProbe.h"

#include <Platform/RepRap.h>
#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <GCodes/GCodes.h>
#include <Movement/Move.h>
#include <Platform/OutputMemory.h>
#include <Heating/Heat.h>
#include <Heating/Sensors/TemperatureSensor.h>

#if SUPPORT_ACCELEROMETERS
# include <Accelerometers/Accelerometers.h>
#endif

#if SUPPORT_CAN_EXPANSION
# include <CanMessageBuffer.h>
# include <CAN/CanInterface.h>
#endif

ReadWriteLock EndstopsManager::endstopsLock;
ReadWriteLock EndstopsManager::zProbesLock;

// Object model table and functions
// Note: if using GCC version 7.3.1 20180622 and lambda functions are used in this table, you must compile this file with option -std=gnu++17.
// Otherwise the table will be allocated in RAM instead of flash, which wastes too much RAM.

// Macro to build a standard lambda function that includes the necessary type conversions
#define OBJECT_MODEL_FUNC(...)					OBJECT_MODEL_FUNC_BODY(EndstopsManager, __VA_ARGS__)
#define OBJECT_MODEL_FUNC_IF(_condition, ...)	OBJECT_MODEL_FUNC_IF_BODY(EndstopsManager, _condition, __VA_ARGS__)
#define OBJECT_MODEL_ARRAY_COUNT(_value)		OBJECT_MODEL_ARRAY_COUNT_BODY(EndstopsManager, _value)
#define OBJECT_MODEL_ARRAY_VALUE(...)			OBJECT_MODEL_ARRAY_VALUE_BODY(EndstopsManager, __VA_ARGS__)

constexpr ObjectModelArrayTableEntry EndstopsManager::objectModelArrayTable[] =
{
	// 0. Analog sensors
	{
		&Heat::sensorsLock,
		OBJECT_MODEL_ARRAY_COUNT_NOSELF(reprap.GetHeat().GetNumSensorsToReport()),
		OBJECT_MODEL_ARRAY_VALUE_NOSELF(reprap.GetHeat().FindSensor(context.GetLastIndex()).Ptr())
	},
	// 1. Axis endstops
	{
		&endstopsLock,
		OBJECT_MODEL_ARRAY_COUNT_NOSELF(reprap.GetGCodes().GetTotalAxes()),
		OBJECT_MODEL_ARRAY_VALUE(self->FindEndstopWhenLockOwned(context.GetLastIndex()))
	},
	// 2. Filament monitors
	{
		&FilamentMonitor::filamentMonitorsLock,
		OBJECT_MODEL_ARRAY_COUNT_NOSELF(FilamentMonitor::GetNumMonitorsToReport()),
		OBJECT_MODEL_ARRAY_VALUE_NOSELF(FilamentMonitor::GetMonitorAlreadyLocked(context.GetLastIndex()))
	},
	// 3. GpIn ports
	{
		nullptr,
		OBJECT_MODEL_ARRAY_COUNT_NOSELF(reprap.GetPlatform().GetNumGpInputsToReport()),
		[] (const ObjectModel *self, ObjectExplorationContext& context) noexcept -> ExpressionValue
						{
							const GpInputPort& port = reprap.GetPlatform().GetGpInPort(context.GetLastIndex());
							return (port.IsUnused()) ? ExpressionValue(nullptr) : ExpressionValue(&port);
						}
	},
	// 4. Z probes
	{
		&zProbesLock,
		OBJECT_MODEL_ARRAY_COUNT(self->GetNumProbesToReport()),
		OBJECT_MODEL_ARRAY_VALUE(self->GetZProbe(context.GetLastIndex()).Ptr())
	},
#if SUPPORT_ACCELEROMETERS
	// 5. Accelerometers
	{
		nullptr,
		OBJECT_MODEL_ARRAY_COUNT_NOSELF(Accelerometers::GetNumAccelerometersToReport()),
		OBJECT_MODEL_ARRAY_VALUE_NOSELF(Accelerometers::GetAccelerometer(context.GetLastIndex()))
	},
#endif
};

DEFINE_GET_OBJECT_MODEL_ARRAY_TABLE(EndstopsManager)

constexpr ObjectModelTableEntry EndstopsManager::objectModelTable[] =
{
	// Within each group, these entries must be in alphabetical order
	// 0. sensors members
#if SUPPORT_ACCELEROMETERS
	{ "accelerometers",		OBJECT_MODEL_FUNC_ARRAY(5),		ObjectModelEntryFlags::none },
#endif
	{ "analog",				OBJECT_MODEL_FUNC_ARRAY(0),		ObjectModelEntryFlags::liveNotPanelDue },
	{ "endstops",			OBJECT_MODEL_FUNC_ARRAY(1), 	ObjectModelEntryFlags::live },
	{ "filamentMonitors",	OBJECT_MODEL_FUNC_ARRAY(2),		ObjectModelEntryFlags::liveNotPanelDue },
	{ "gpIn",				OBJECT_MODEL_FUNC_ARRAY(3), 	ObjectModelEntryFlags::liveNotPanelDue },
	{ "probes",				OBJECT_MODEL_FUNC_ARRAY(4),		ObjectModelEntryFlags::live },
};

constexpr uint8_t EndstopsManager::objectModelTableDescriptor[] = { 1, 5 + SUPPORT_ACCELEROMETERS };

DEFINE_GET_OBJECT_MODEL_TABLE(EndstopsManager)

EndstopsManager::EndstopsManager() noexcept
		: activeEndstops(nullptr),
#if HAS_STALL_DETECT || SUPPORT_CAN_EXPANSION
		  extrudersEndstop(nullptr),
#endif
		  extruderInputEndstop(nullptr),
		  isHomingMove(false)
{
	for (Endstop *_ecv_from _ecv_null & es : axisEndstops)
	{
		es = nullptr;
	}
	for (uint8_t& gpinNumber : extruderGpinNumbers)
	{
		gpinNumber = NoGpinPort;
	}
	for (ZProbe *_ecv_from _ecv_null & zp : zProbes)
	{
		zp = nullptr;
	}
}

void EndstopsManager::Init() noexcept
{
	activeEndstops = nullptr;

#if ALLOCATE_DEFAULT_PORTS
	// Configure default endstops
	String<1> dummy;
	for (size_t axis = 0; axis < ARRAY_SIZE(DefaultEndstopPinNames); ++axis)
	{
		SwitchEndstop * const sw = new SwitchEndstop(axis, EndStopPosition::lowEndStop);
		sw->Configure(DefaultEndstopPinNames[axis], dummy.GetRef());
		axisEndstops[axis] = sw;
	}
#endif

	// Z probes
	reprap.GetPlatform().InitZProbeFilters();

#if ALLOCATE_DEFAULT_PORTS
	LocalZProbe * const zp = new LocalZProbe(0);
	zp->AssignPorts(DefaultZProbePinNames, dummy.GetRef());
	zProbes[0] = zp;
#endif

	defaultZProbe = new DummyZProbe(0);			// we must always have a non-null current Z probe so we use this one if none is defined
}

// Return a pointer to an endstop. Caller must already own a read lock on endstopsLock.
// We don't lock endstopsLock because if we already own a read lock and someone else is requesting a write lock, when using 3.4.x version of ReadWriteLock we will deadlock (fixed in 3.5).
const Endstop *_ecv_from _ecv_null EndstopsManager::FindEndstopWhenLockOwned(size_t axis) const noexcept
{
	return (axis < MaxAxes) ? axisEndstops[axis] : nullptr;
}

ReadLockedPointer<ZProbe> EndstopsManager::GetZProbe(size_t index) const noexcept
{
	return ReadLockedPointer<ZProbe>(zProbesLock, (index < ARRAY_SIZE(zProbes)) ? zProbes[index] : nullptr);
}

// Return the current Z probe if there is one, else a default Z probe
ReadLockedPointer<ZProbe> EndstopsManager::GetZProbeOrDefault(size_t index) const noexcept
{
	return ReadLockedPointer<ZProbe>(zProbesLock,
										(index < ARRAY_SIZE(zProbes) && zProbes[index] != nullptr)
										? zProbes[index]
										: defaultZProbe);
}

ZProbe *_ecv_from _ecv_null EndstopsManager::GetZProbeFromISR(size_t index) const noexcept
{
	return (index < ARRAY_SIZE(zProbes)) ? zProbes[index] : nullptr;
}

ZProbe &_ecv_from EndstopsManager::GetDefaultZProbeFromISR() const noexcept
{
	return (zProbes[0] != nullptr)
			? *zProbes[0]
			: *defaultZProbe;
}

// Add an endstop to the active list
void EndstopsManager::AddToActive(EndstopOrZProbe &_ecv_from e) noexcept
{
	e.SetNext(activeEndstops);
	activeEndstops = &e;
}

// Set no active endstops
void EndstopsManager::ClearEndstops() noexcept
{
	activeEndstops = nullptr;
}

// Clear any existing endstops and set up the active endstop list according to the axes commanded to move in a G0/G1 H1/H3/H4 command. Throw an exception if we fail.
void EndstopsManager::EnableAxisEndstops(AxesBitmap axes, const float speeds[MaxAxes], bool forHoming, bool& reduceAcceleration) THROWS(GCodeException)
{
	activeEndstops = nullptr;
	reduceAcceleration = false;
	isHomingMove = forHoming && axes.IsNonEmpty();
	const Kinematics &_ecv_from kin = reprap.GetMove().GetKinematics();
	while (axes.IsNonEmpty())
	{
		const unsigned int axis = axes.LowestSetBit();
		axes.ClearBit(axis);
		Endstop *_ecv_from _ecv_null const es = axisEndstops[axis];
		if (es == nullptr)
		{
			activeEndstops = nullptr;
			ThrowGCodeException("no endstop configured for axis %u", axis);
		}
		if (reprap.GetGCodes().IsSimulating())
		{
			continue;															// simulated moves never trigger endstops, and priming a stall endstop would validate driver settings that M569 didn't apply while simulating
		}
		try
		{
			es->PrimeAxis(kin, reprap.GetMove().GetAxisDriversConfig(axis), speeds[axis]);
		}
		catch (GCodeException&)
		{
			activeEndstops = nullptr;
			throw;
		}

		AddToActive(*es);
		if (es->ShouldReduceAcceleration())
		{
			reduceAcceleration = true;
		}
	}
}

// Enable extruder endstops. This adds to any existing axis endstops, so if you want to enable axis endstops too then you must call EnableAxisEndstops before calling this.
void EndstopsManager::EnableExtruderEndstops(ExtrudersBitmap extruders, const float speeds[MaxExtruders], bool& reduceAcceleration) THROWS(GCodeException)
{
	reduceAcceleration = false;
	if (extruders.IsNonEmpty() && !reprap.GetGCodes().IsSimulating())
	{
		ExtrudersBitmap inputExtruders, stallExtruders;
		extruders.Iterate([this, &inputExtruders, &stallExtruders](unsigned int extruder, unsigned int) noexcept
							{
								if (extruderGpinNumbers[extruder] != NoGpinPort)
								{
									inputExtruders.SetBit(extruder);
								}
								else
								{
									stallExtruders.SetBit(extruder);
								}
							});
		if (inputExtruders.IsNonEmpty())
		{
			if (extruderInputEndstop == nullptr)
			{
				extruderInputEndstop = new GpInPortEndstop;
			}
			extruderInputEndstop->PrimeInputs();
			// The move stops when the input reaches the state matching the direction of movement, so a positive move stops on filament present and a negative one on filament absent
			inputExtruders.Iterate([this, speeds](unsigned int extruder, unsigned int) noexcept
									{
										extruderInputEndstop->AddInput(extruderGpinNumbers[extruder], speeds[extruder] > 0.0);
									});
			AddToActive(*extruderInputEndstop);
		}
		if (stallExtruders.IsNonEmpty())
		{
#if HAS_STALL_DETECT || SUPPORT_CAN_EXPANSION
			if (extrudersEndstop == nullptr)
			{
				extrudersEndstop = new StallDetectionEndstop;
			}
			extrudersEndstop->PrimeExtruders(stallExtruders, speeds);
			reduceAcceleration = extrudersEndstop->ShouldReduceAcceleration();
			AddToActive(*extrudersEndstop);
#else
			ThrowGCodeException("extruder endstops not supported by this system");
#endif
		}
	}
}

// Set up the active endstops for Z probing, returning true if successful
bool EndstopsManager::EnableZProbe(size_t probeNumber, bool probingAway) noexcept
{
	activeEndstops = nullptr;
	isHomingMove = false;
	if (probeNumber < MaxZProbes && zProbes[probeNumber] != nullptr)
	{
		zProbes[probeNumber]->PrepareForUse(probingAway);
		AddToActive(*zProbes[probeNumber]);
	}
	return true;
}

// Check the endstops.
// If an endstop has triggered, remove it from the active list and return its details
EndstopHitDetails EndstopsManager::CheckEndstops() noexcept
{
	EndstopHitDetails ret;									// the default constructor will clear all fields
	EndstopOrZProbe *_ecv_from _ecv_null actioned = nullptr;
	for (EndstopOrZProbe *_ecv_from _ecv_null esp = activeEndstops; esp != nullptr; esp = esp->GetNext())
	{
		EndstopHitDetails hd = esp->CheckTriggered();
		if (hd.GetAction() == EndstopHitAction::stopAll)
		{
			activeEndstops = nullptr;						// no need to do anything else
			if (!isHomingMove)
			{
				hd.setAxisHigh = false;
				hd.setAxisLow = false;
			}
			return hd;
		}
		if (hd.GetAction() > ret.GetAction())
		{
			ret = hd;
			actioned = esp;
		}
	}

	if (ret.GetAction() != EndstopHitAction::none)
	{
		if (actioned->Acknowledge(ret))
		{
			// The actioned endstop has completed so remove it from the active list
			EndstopOrZProbe *_ecv_from _ecv_null prev = nullptr;
			for (EndstopOrZProbe *_ecv_from _ecv_null es = activeEndstops; es != nullptr; )
			{
				if (es == actioned)
				{
					if (prev == nullptr)
					{
						activeEndstops = es->GetNext();
					}
					else
					{
						prev->SetNext(es->GetNext());
					}
					break;
				}
				prev = es;
				es = es->GetNext();
			}
		}
		if (!isHomingMove)
		{
			ret.setAxisHigh = false;
			ret.setAxisLow = false;
		}
	}
	return ret;
}

// Configure the endstops in response to M574.
// Caller has not locked movement. If we make any changes, we must lock movement first in case a move using endstops is executing or about to be queued.
GCodeResult EndstopsManager::HandleM574(GCodeBuffer& gb, const StringRef& reply, OutputBuffer *_ecv_null & outbuf) THROWS(GCodeException)
{
	// First count how many axes we are configuring, and lock movement if necessary
	unsigned int axesSeen = 0;
	size_t lastAxisSeen = 0;											// dummy initialisation to avoid compiler warnings
	EndStopPosition lastPosSeen = EndStopPosition::noEndStop;			// dummy initialisation to avoid compiler warnings
	for (size_t axis = 0; axis < reprap.GetGCodes().GetTotalAxes(); ++axis)
	{
		if (gb.Seen(reprap.GetGCodes().GetAxisLetters()[axis]))
		{
			lastPosSeen = (EndStopPosition)gb.GetUIValue();
			if (lastPosSeen >= EndStopPosition::numPositions)
			{
				reply.copy("Invalid endstop position");
				return GCodeResult::error;
			}
			lastAxisSeen = axis;
			++axesSeen;
		}
	}

	// Check for configuring or reporting an extruder filament endstop
	if (gb.Seen('E'))
	{
		if (axesSeen != 0)
		{
			reply.copy("Cannot configure axis and extruder endstops in the same command");
			return GCodeResult::error;
		}
		const uint32_t extruder = gb.GetLimitedUIValue('E', reprap.GetGCodes().GetNumExtruders());
		if (!gb.Seen('P'))
		{
			if (extruderGpinNumbers[extruder] == NoGpinPort)
			{
				reply.printf("Extruder %" PRIu32 " endstop uses motor stall detection", extruder);
			}
			else
			{
				reply.printf("Extruder %" PRIu32 " endstop uses input pin %u", extruder, extruderGpinNumbers[extruder]);
			}
			return GCodeResult::ok;
		}

		if (!reprap.GetGCodes().LockAllMovementSystemsAndWaitForStandstill(gb))
		{
			return GCodeResult::notFinished;
		}
		activeEndstops = nullptr;

		const int32_t gpinNumber = gb.GetLimitedIValue('P', -1, MaxGpInPorts - 1);		// P-1 reverts to stall detection
		if (gpinNumber >= 0 && reprap.GetPlatform().GetGpInPort((size_t)gpinNumber).IsUnused())
		{
			reply.printf("Input pin %" PRIi32 " is not configured", gpinNumber);
			return GCodeResult::error;
		}
		extruderGpinNumbers[extruder] = (gpinNumber < 0) ? NoGpinPort : (uint8_t)gpinNumber;
		return GCodeResult::ok;
	}

	if (axesSeen == 0)
	{
		// Report current configuration
		// The response can get very long, so allocate an output buffer
		if (outbuf == nullptr && !OutputBuffer::Allocate(outbuf))
		{
			return GCodeResult::notFinished;
		}

		outbuf->copy("Endstop configuration:");
		ReadLocker lock(endstopsLock);

		for (size_t axis = 0; axis < reprap.GetGCodes().GetTotalAxes(); ++axis)
		{
			outbuf->catf("\n%c: ", reprap.GetGCodes().GetAxisLetters()[axis]);
			if (axisEndstops[axis] == nullptr)
			{
				outbuf->cat("none");
			}
			else
			{
				outbuf->cat((axisEndstops[axis]->GetAtHighEnd()) ? "high end " : "low end ");
				reply.Clear();
				axisEndstops[axis]->AppendDetails(reply);
				outbuf->cat(reply.c_str());
			}
		}
		for (size_t extruder = 0; extruder < reprap.GetGCodes().GetNumExtruders(); ++extruder)
		{
			if (extruderGpinNumbers[extruder] != NoGpinPort)
			{
				outbuf->catf("\nE%u: input pin %u", extruder, extruderGpinNumbers[extruder]);
			}
		}
		return GCodeResult::ok;
	}

	// If we get here then axes were specified so we are setting endstop parameters
	if (!reprap.GetGCodes().LockAllMovementSystemsAndWaitForStandstill(gb))
	{
		return GCodeResult::notFinished;
	}

	activeEndstops = nullptr;			// we may be about to remove endstops, so make sure they are not in the active list

	const EndStopType inputType = (gb.Seen('S')) ? (EndStopType)gb.GetUIValue() : EndStopType::inputPin;
	if (inputType >= EndStopType::numInputTypes)
	{
		reply.copy("invalid input type");
		return GCodeResult::error;
	}
	if (inputType == EndStopType::unused_wasActiveLow)
	{
		reply.copy("endstop type 0 is no longer supported. Use type 1 and invert the input pin instead.");
		return GCodeResult::error;
	}

	const uint32_t zProbeNumber = gb.Seen('K') ? gb.GetLimitedUIValue('K', MaxZProbes) : 0;

	if (gb.Seen('P'))					// we use P not C, because C may be an axis
	{
		// Setting the port name(s), so there must be just one axis and we must be using switch-type endstops
		if (axesSeen > 1 || inputType != EndStopType::inputPin)
		{
			reply.copy("Invalid use of P parameter");
			return GCodeResult::error;
		}

		// Read the names before the existing endstop is deleted. "nil" only makes sense to free the pins (M574 X0 P"nil")
		String<MaxMultiplePinNamesLength> portNames;
		gb.GetReducedString(portNames.GetRef());
		const char *_ecv_array _ecv_null p = portNames.c_str();
		while (p != nullptr)
		{
			if (IoPort::IsNoPinName(p))
			{
				if (lastPosSeen != EndStopPosition::noEndStop)
				{
					reply.printf("Pin name needed for switch-type endstop on %c axis", reprap.GetGCodes().GetAxisLetters()[lastAxisSeen]);
					return GCodeResult::error;
				}
				WriteLocker lock(endstopsLock);
				DeleteObject(axisEndstops[lastAxisSeen]);
				return GCodeResult::ok;
			}
			p = strchr(p, '+');
			if (p != nullptr)
			{
				p++;
			}
		}

		WriteLocker lock(endstopsLock);

		DeleteObject(axisEndstops[lastAxisSeen]);		// this clears the pointer before it deletes the endstop, which the CAN receive task relies on
		SwitchEndstop * const sw = new SwitchEndstop(lastAxisSeen, lastPosSeen);
		const GCodeResult rslt = sw->Configure(portNames.c_str(), reply);
		if (Succeeded(rslt))
		{
			axisEndstops[lastAxisSeen] = sw;
		}
		else
		{
			delete sw;
		}
		return rslt;
	}

	// No P parameter, so there may be multiple axes
	for (size_t axis = 0; axis < reprap.GetGCodes().GetTotalAxes(); ++axis)
	{
		const char c = reprap.GetGCodes().GetAxisLetters()[axis];
		if (gb.Seen(c))
		{
			const EndStopPosition pos = (EndStopPosition)gb.GetUIValue();		// we range-checked this earlier
			WriteLocker lock(endstopsLock);

			if (pos == EndStopPosition::noEndStop)
			{
				DeleteObject(axisEndstops[axis]);
			}
			else
			{
				switch (inputType.ToBaseType())
				{
#if HAS_STALL_DETECT || SUPPORT_CAN_EXPANSION
				case EndStopType::motorStallAny:
					// Asking for stall detection endstop, so we can delete any existing endstop(s) and create new ones
					ReplaceObject(axisEndstops[axis], new StallDetectionEndstop(axis, pos, false));
					break;

				case EndStopType::motorStallIndividual:
					// Asking for stall detection endstop, so we can delete any existing endstop(s) and create new ones
					ReplaceObject(axisEndstops[axis], new StallDetectionEndstop(axis, pos, true));
					break;

				case EndStopType::motorStallEncoder:
					// Asking for an encoder endstop, which detects a stall from the encoder position error instead of from StallGuard
					ReplaceObject(axisEndstops[axis], new StallDetectionEndstop(axis, pos, false, true));
					break;
#else
				case EndStopType::motorStallAny:
				case EndStopType::motorStallIndividual:
				case EndStopType::motorStallEncoder:
					DeleteObject(axisEndstops[axis]);
					reply.copy("Stall detection not supported by this hardware");
					return GCodeResult::error;
#endif
				case EndStopType::zProbeAsEndstop:
					// Asking for a ZProbe or stall detection endstop, so we can delete any existing endstop(s) and create new ones
					ReplaceObject(axisEndstops[axis], new ZProbeEndstop(axis, pos, zProbeNumber));
					break;

				case EndStopType::inputPin:
					if (   axisEndstops[axis] == nullptr
						|| axisEndstops[axis]->GetEndstopType() != EndStopType::inputPin
					   )
					{
						// Asking for a switch endstop but we don't already have one, so we don't know what pin number(s) it should use
						reply.printf("Pin name needed for switch-type endstop on %c axis", c);
						return GCodeResult::error;
					}
					else
					{
						axisEndstops[axis]->SetAtHighEnd(pos == EndStopPosition::highEndStop);
					}
					break;

				default:
					break;
				}
			}
		}
	}

	return GCodeResult::ok;
}

EndStopPosition EndstopsManager::GetEndStopPosition(size_t axis) const noexcept
{
	return (axisEndstops[axis] == nullptr) ? EndStopPosition::noEndStop
			: (axisEndstops[axis]->GetAtHighEnd()) ? EndStopPosition::highEndStop
				: EndStopPosition::lowEndStop;
}

// Return true if we are using a bed probe to home Z
bool EndstopsManager::HomingZWithProbe() const noexcept
{
	return axisEndstops[Z_AXIS] == nullptr || axisEndstops[Z_AXIS]->GetEndstopType() == EndStopType::zProbeAsEndstop;
}

bool EndstopsManager::Stopped(size_t axis) const noexcept
{
	return (axisEndstops[axis] != nullptr) && axisEndstops[axis]->Stopped();
}

void EndstopsManager::GetM119report(const StringRef& reply) noexcept
{
	reply.copy("Endstops - ");
	for (size_t axis = 0; axis < reprap.GetGCodes().GetTotalAxes(); ++axis)
	{
		const char *_ecv_array const status = (axisEndstops[axis] == nullptr)
										? "no endstop"
											: TranslateEndStopResult(axisEndstops[axis]->Stopped(), axisEndstops[axis]->GetAtHighEnd());
		reply.catf("%c: %s, ", reprap.GetGCodes().GetAxisLetters()[axis], status);
	}
	reply.catf("Z probe: %s", TranslateEndStopResult(GetZProbeOrDefault(0)->Stopped(), false));
}

const char *_ecv_array EndstopsManager::TranslateEndStopResult(bool hit, bool atHighEnd) noexcept
{
	if (hit)
	{
		return (atHighEnd) ? "at max stop" : "at min stop";
	}

	return "not stopped";
}

void EndstopsManager::SetZProbeDefaults() noexcept
{
	WriteLocker lock(zProbesLock);
	for (size_t i = 0; i < MaxZProbes; ++i)
	{
		DeleteObject(zProbes[i]);
	}
}

// Program the Z probe
GCodeResult EndstopsManager::ProgramZProbe(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	const unsigned int probeNumber = (gb.Seen('K')) ? gb.GetLimitedUIValue('K', MaxZProbes) : 0;
	ReadLocker lock(zProbesLock);
	ZProbe *_ecv_from _ecv_null const zProbe = zProbes[probeNumber];
	if (zProbe == nullptr)
	{
		reply.copy("Invalid Z probe index");
		return GCodeResult::error;
	}

	if (gb.Seen('S'))
	{
		uint32_t zProbeProgram[MaxZProbeProgramBytes];
		size_t len = MaxZProbeProgramBytes;
		gb.GetLimitedUnsignedArray('S', zProbeProgram, len, 256, false);
		if (len != 0)
		{
			return zProbe->SendProgram(zProbeProgram, len, reply);
		}
	}
	reply.copy("No program bytes provided");
	return GCodeResult::error;
}

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE

bool EndstopsManager::WriteZProbeParameters(FileStore *f, bool includingG31) const noexcept
{
	bool ok = true;
	bool written = false;
	for (size_t i = 0; i < MaxZProbes; ++i)
	{
		ZProbe *_ecv_from _ecv_null const zp = zProbes[i];
		if (zp != nullptr)
		{
			if (includingG31)
			{
				zp->SetSaveToConfigOverride();
			}
			if (zp->GetSaveToConfigOverride())
			{
				if (!written)
				{
					ok = f->Write("; Z probe parameters\n");
					written = true;
				}
				if (ok)
				{
					ok = zp->WriteParameters(f, i);
				}
			}
		}
	}
	return ok;
}

#endif

// Handle M558 and its subcommands M558.1 to M558.4
GCodeResult EndstopsManager::HandleM558(GCodeBuffer& gb, const StringRef &reply) THROWS(GCodeException)
{
	const unsigned int probeNumber = (gb.Seen('K')) ? gb.GetLimitedUIValue('K', MaxZProbes) : 0;

#if SUPPORT_SCANNING_PROBES
	if (gb.GetCommandFraction() > 0)
	{
		return reprap.GetGCodes().HandleM558Subcommand(gb, reply, probeNumber);
	}
#endif

	// Check what sort of Z probe we need and where it is, so see whether we need to delete any existing one and create a new one.
	// If there is no probe, we need a new one; and if it is not a motor stall one then a port number must be given.
	// If we are switching between motor stall and any other type, we need a new one. A port must be specified unless it is motor stall.
	// If it not a motor stall probe and a port number is given, we need a new one in case it is on a different board.
	// If it is a motor stall endstop, there should not be a port specified, but we can ignore the port if it is present
	uint32_t probeType = (uint32_t)ZProbeType::none;
	bool seenType = false;
	gb.TryGetLimitedUIValue('P', probeType, seenType, (uint32_t)ZProbeType::numTypes);
	if (   seenType
		&& (   probeType == (uint32_t)ZProbeType::e1Switch_obsolete
			|| probeType == (uint32_t)ZProbeType::endstopSwitch_obsolete
			|| probeType == (uint32_t)ZProbeType::zSwitch_obsolete
			|| probeType == (uint32_t)ZProbeType::alternateAnalog_obsolete
		   )
	   )
	{
		reply.printf("Invalid Z probe type %" PRIu32, probeType);
		return GCodeResult::error;
	}

	// A probe that gets replaced may be in use by a probing move, including in the step interrupt, so wait for all movement to stop first
	if ((seenType || gb.Seen('C')) && !reprap.GetGCodes().LockAllMovementSystemsAndWaitForStandstill(gb))
	{
		return GCodeResult::notFinished;
	}

	WriteLocker lock(zProbesLock);

	ZProbe *_ecv_from _ecv_null const existingProbe = zProbes[probeNumber];
	if (existingProbe == nullptr && !seenType)
	{
		reply.printf("Z probe %u not found", probeNumber);
		return GCodeResult::error;
	}

	const bool seenPort = gb.Seen('C');
	bool seen = seenType || seenPort;

	if (seen)									// we need a new probe if we have seen either P or C
	{
		if (!seenType)							// if a port is specified then the type must be specified too
		{
			reply.copy("Missing Z probe type number");
			return GCodeResult::error;
		}

		if (seenPort && probeType != (unsigned int)ZProbeType::none && probeType != (unsigned int)ZProbeType::zMotorStall)
		{
			String<StringLength100> pinNames;
			gb.GetReducedString(pinNames.GetRef());
			if (IoPort::IsNoPinName(pinNames.c_str()))
			{
				reply.copy("Z probe input pin name needed");
				return GCodeResult::error;
			}
		}

		DeleteObject(zProbes[probeNumber]);		// delete the old probe first, the new one might use the same ports

		ZProbe *_ecv_from newProbe;
		switch ((ZProbeType)probeType)
		{
		case ZProbeType::none:
			newProbe = new DummyZProbe(probeNumber);
			break;

		case ZProbeType::zMotorStall:
			newProbe = new MotorStallZProbe(probeNumber);
			break;

		default:
			if (!seenPort)
			{
				reply.copy("Missing Z probe pin name(s)");
				return GCodeResult::error;
			}
			{
#if SUPPORT_CAN_EXPANSION
				String<StringLength20> pinNames;
				gb.Seen('C');
				gb.GetReducedString(pinNames.GetRef());
				const CanAddress boardAddress = IoPort::RemoveBoardAddress(pinNames.GetRef());
				if (boardAddress != CanInterface::GetCanAddress())
				{
					RemoteZProbe *newRemoteProbe = new RemoteZProbe(probeNumber, boardAddress, (ZProbeType)probeType);
					const GCodeResult rslt = newRemoteProbe->Create(pinNames.GetRef(), reply);
					if (rslt != GCodeResult::ok)
					{
						delete newRemoteProbe;
						return rslt;
					}
					newProbe = newRemoteProbe;
				}
				else
#endif
					if (probeType == (unsigned int)ZProbeType::loadCell)
				{
					reply.copy("Z probe type 12 is only supported on expansion boards");
					return GCodeResult::error;
				}
				else if (   probeNumber != 0
						 && (   probeType == (unsigned int)ZProbeType::analog
							 || probeType == (unsigned int)ZProbeType::dumbModulated || probeType == (unsigned int)ZProbeType::digital
							)
						)
				{
					reply.copy("Types 1, 2 and 5 are available for Z probe 0 only");
					return GCodeResult::error;
				}
				else
				{
					newProbe = new LocalZProbe(probeNumber);
				}
			}
			break;
		}

		GCodeResult rslt;
		try
		{
			rslt = newProbe->Configure(gb, reply, seen);
		}
		catch (const GCodeException&)
		{
			delete newProbe;
			throw;
		}

		if (Succeeded(rslt))
		{
			zProbes[probeNumber] = newProbe;
			if (probeType == (uint32_t)ZProbeType::scanningAnalog)
			{
				Move::CreateLaserTask();					// scanning probes use the Laser task to take readings
			}
		}
		else
		{
			delete newProbe;							// the destructor releases any ports and remote handles that Create acquired
		}
		return rslt;
	}

	// If we get here then there is an existing probe of the correct type and we just need to change its configuration
	return zProbes[probeNumber]->Configure(gb, reply, seen);
}

// Set or print the Z probe. Called by G31.
// Note that G31 P or G31 P0 prints the parameters of the currently-selected Z probe.
GCodeResult EndstopsManager::HandleG31(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	const unsigned int probeNumber = (gb.Seen('K')) ? gb.GetLimitedUIValue('K', MaxZProbes) : 0;
	const auto zp = GetZProbe(probeNumber);
	if (zp.IsNull())
	{
		reply.copy("invalid Z probe index");
		return GCodeResult::error;
	}

	return zp->HandleG31(gb, reply);
}

size_t EndstopsManager::GetNumProbesToReport() const noexcept
{
	size_t ret = MaxZProbes;
	while (ret != 0 && zProbes[ret - 1] == nullptr)
	{
		--ret;
	}
	return ret;
}

#if SUPPORT_CAN_EXPANSION

// Handle signalling of a remote switch change, when the handle indicates that it is being used as an endstop.
void EndstopsManager::HandleRemoteEndstopChange(CanAddress src, uint8_t handleMajor, uint8_t handleMinor, uint32_t when, bool state) noexcept
{
	if (handleMajor < ARRAY_SIZE(axisEndstops))
	{
		TaskCriticalSectionLocker lock;					// make sure endstops are not changed or deleted while we operate on them
		Endstop * const es = axisEndstops[handleMajor];
		if (es != nullptr)
		{
			es->HandleRemoteInputChange(src, handleMinor, when, state);
		}
	}
}

// Handle signalling of a remote switch change, when the handle indicates that it is being used as a Z probe.
void EndstopsManager::HandleRemoteZProbeChange(CanAddress src, uint8_t handleMajor, uint8_t handleMinor, uint32_t when, bool state, int32_t reading) noexcept
{
	if (handleMajor < ARRAY_SIZE(zProbes))
	{
		ReadLocker lock(zProbesLock);					// make sure Z probes are not changed or deleted while we operate on them
		ZProbe * const zp = zProbes[handleMajor];
		if (zp != nullptr)
		{
			zp->HandleRemoteInputChange(src, handleMinor, when, state, reading);
		}
	}
}

void EndstopsManager::HandleRemoteAnalogZProbeValueChange(CanAddress src, uint8_t handleMajor, uint8_t handleMinor, uint32_t when, int32_t reading) noexcept
{
	if (handleMajor < ARRAY_SIZE(zProbes))
	{
		ReadLocker lock(zProbesLock);					// make sure Z probes are not changed or deleted while we operate on them
		ZProbe * const zp = zProbes[handleMajor];
		if (zp != nullptr)
		{
			zp->UpdateRemoteReading(src, handleMinor, when, reading);
		}
	}
}

void EndstopsManager::HandleStalledRemoteDrivers(CanAddress boardAddress, LocalDriversBitmap driversReportedStalled, uint32_t when) noexcept
{
	ReadLocker lock(endstopsLock);						// make sure endstops are not changed or deleted while we operate on them

	for (Endstop * es : axisEndstops)
	{
		if (es != nullptr)
		{
			es->HandleStalledRemoteDrivers(boardAddress, driversReportedStalled, when);
		}
	}

	if (extrudersEndstop != nullptr)
	{
		extrudersEndstop->HandleStalledRemoteDrivers(boardAddress, driversReportedStalled, when);
	}
}

void EndstopsManager::DisableRemoteStallEndstops() noexcept
{
	ReadLocker lock(endstopsLock);						// make sure endstops are not changed or deleted while we operate on them

	for (Endstop * es : axisEndstops)
	{
		if (es != nullptr)
		{
			es->DeleteRemoteStallEndstops();
		}
	}

	if (extrudersEndstop != nullptr)
	{
		extrudersEndstop->DeleteRemoteStallEndstops();
	}
}

#endif

// End

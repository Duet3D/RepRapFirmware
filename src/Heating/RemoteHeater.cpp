/*
 * RemoteHeater.cpp
 *
 *  Created on: 24 Jul 2019
 *      Author: David
 */

#include "RemoteHeater.h"

#if SUPPORT_CAN_EXPANSION

#include <Platform/RepRap.h>
#include "Heat.h"
#include <Platform/Platform.h>
#include <CAN/CanMessageGenericConstructor.h>
#include <CAN/CanInterface.h>
#include <CanMessageFormats.h>
#include <CanMessageBuffer.h>
#include <CanMessageGenericTables.h>

// Static variables used only during tuning
uint32_t RemoteHeater::timeSetHeating;
float RemoteHeater::currentCoolingRate;
unsigned int RemoteHeater::tuningCyclesDone;
bool RemoteHeater::newTuningResult = false;

RemoteHeater::RemoteHeater(unsigned int num, CanAddress board) noexcept
	: Heater(num), boardAddress(board), lastMode(HeaterMode::offline), averagePwm(0), tuningState(TuningState::notTuning), lastTemperature(0.0), previousExtrusionTemperatureBoost(0.0), whenLastStatusReceived(0)
{
}

RemoteHeater::~RemoteHeater() noexcept
{
	CanMessageGenericConstructor cons(M950HeaterParams);
	cons.AddUParam('H', GetHeaterNumber());
	cons.AddStringParam('C', "nil");
	String<1> dummy;
	(void)cons.SendAndGetResponse(CanMessageType::m950Heater, boardAddress, dummy.GetRef());
}

void RemoteHeater::Spin() noexcept
{
	const uint32_t now = millis();
	switch (tuningState)
	{
	case TuningState::notTuning:
		break;

	case TuningState::stabilising:
		if (tuningStartTemp.GetNumSamples() < 5000/HeatSampleIntervalMillis)
		{
			tuningStartTemp.Add(lastTemperature);						// take another reading until we have samples temperatures for 5 seconds
		}
		else if (tuningStartTemp.GetDeviation() <= 2.0)
		{
			timeSetHeating = now;
			ClearCounters();
			timeSetHeating = millis();
			String<StringLength100> reply;
			tuningState = TuningState::calibrating;
			tuningPhase = TuningPhase::calibrating_heater;
			switch (SendTuningCommand(reply.GetRef(), true, true))		// request heater calibration
			{
			case GCodeResult::ok:
				ReportTuningUpdate(true);
				if (SendTuningCommand(reply.GetRef(), true, false) == GCodeResult::ok)
				{
					tuningState = TuningState::heatingUp;
					tuningPhase = TuningPhase::heating_up;
					ReportTuningUpdate();
				}
				else
				{
					reprap.GetPlatform().MessageF(ErrorMessage, "failed to turn heater on: %s\n", reply.c_str());
					tuningState = TuningState::notTuning;
				}
				break;

			case GCodeResult::notFinished:
				ReportTuningUpdate();
				break;

			default:
				reprap.GetPlatform().Message(ErrorMessage, "failed to start heater tuning\n");
				tuningState = TuningState::notTuning;
				break;
			}
		}
		else if (now - tuningBeginTime >= 20000)						// allow up to 20 seconds for starting temperature to settle
		{
			reprap.GetPlatform().Message(ErrorMessage, "auto tune cancelled because starting temperature is not stable\n");
			StopTuning();
		}
		break;

	case TuningState::calibrating:
		{
			String<StringLength100> reply;
			switch (SendTuningCommand(reply.GetRef(), false, true))
			{
			case GCodeResult::ok:
				if (!reply.IsEmpty())
				{
					// If the expansion board returned calibration parameters, show them
					reprap.GetPlatform().MessageF(GenericMessage, "%s\n", reply.c_str());
				}
				if (SendTuningCommand(reply.GetRef(), true, false) == GCodeResult::ok)
				{
					tuningState = TuningState::heatingUp;
					tuningPhase = TuningPhase::heating_up;
					ReportTuningUpdate();
				}
				else
				{
					reprap.GetPlatform().MessageF(ErrorMessage, "failed to turn heater on: %s\n", reply.c_str());
					tuningState = TuningState::notTuning;
				}
				break;

			case GCodeResult::notFinished:
				break;

			case GCodeResult::error:
			default:
				reprap.GetPlatform().MessageF(ErrorMessage, "failed to calibrate heater: %s\n", reply.c_str());
				tuningState = TuningState::notTuning;
				break;
			}
		}
		break;

	case TuningState::heatingUp:
		{
			const HeaterFunction f = reprap.GetHeat().GetHeaterFunction(GetHeaterNumber());
			const bool isBedOrChamberHeater = (f != HeaterFunction::tool);
			const uint32_t heatingTime = now - timeSetHeating;
			const float extraTimeAllowed = (isBedOrChamberHeater) ? 120.0 : 30.0;
			if (heatingTime > (uint32_t)((GetModel().GetDeadTime() + extraTimeAllowed) * SecondsToMillis) && (lastTemperature - tuningStartTemp.GetMean()) < 3.0)
			{
				reprap.GetPlatform().Message(GenericMessage, "auto tune cancelled because temperature is not increasing\n");
				StopTuning();
				break;
			}

			const uint32_t timeoutMinutes = (isBedOrChamberHeater) ? BedOrChamberTuningTargetTemperatureTimeout : ToolHeaterTuningTargetTemperatureTimeout;
			if (heatingTime >= timeoutMinutes * 60 * (uint32_t)SecondsToMillis)
			{
				reprap.GetPlatform().Message(GenericMessage, "auto tune cancelled because target temperature was not reached\n");
				StopTuning();
				break;
			}

			if (lastTemperature >= tuningTargetTemp)							// if reached target
			{
				// Move on to next phase
				peakTemp = afterPeakTemp = lastTemperature;
				lastOffTime = peakTime = afterPeakTime = now;
				tuningVoltage.Clear();
				idleCyclesDone = 0;
				newTuningResult = false;
				tuningState = TuningState::idleCycles;
				tuningPhase = TuningPhase::settling;
				ReportTuningUpdate();
			}
		}
		break;

	case TuningState::idleCycles:
		if (newTuningResult)
		{
			// To allow for heat reservoirs, we do idle cycles until the cooling rate decreases by no more than a certain amount in a single cycle
			if (idleCyclesDone == TuningHeaterMaxIdleCycles || (idleCyclesDone >= TuningHeaterMinIdleCycles && currentCoolingRate >= lastCoolingRate * HeaterSettledCoolingTimeRatio))
			{
				tuningPhase = TuningPhase::measuring;
				tuningState = TuningState::cycling;
				ReportTuningUpdate();
			}
			else
			{
				lastCoolingRate = currentCoolingRate;
				ClearCounters();
				++idleCyclesDone;
			}
			newTuningResult = false;
		}
		break;

	case TuningState::cycling:
		if (newTuningResult)
		{
			if (coolingRateAcc.GetNumSamples() >= MinTuningHeaterCycles)
			{
				const bool isConsistent = dLow.DeviationFractionWithin(0.2)
										&& dHigh.DeviationFractionWithin(0.2)
										&& heatingRateAcc.DeviationFractionWithin(0.1)
										&& coolingRateAcc.DeviationFractionWithin(0.1);
				if (isConsistent || coolingRateAcc.GetNumSamples() == MaxTuningHeaterCycles)
				{
					if (!isConsistent)
					{
						reprap.GetPlatform().Message(WarningMessage, "heater behaviour was not consistent during tuning\n");
					}

					if (tuningPhase == TuningPhase::measuring)
					{
						CalculateModel(fanOffParams);
						if (tuningFans.IsEmpty())
						{
							SetAndReportModelAfterTuning(false);
							StopTuning();
							break;
						}
						else
						{
							ClearCounters();
#if TUNE_WITH_HALF_FAN
							tuningPhase = TuningPhase::measuring_with_50pc_fan;
							reprap.GetFansManager().SetFansValue(tuningFans,tuningFanPwm *  0.5);	// turn fans on at half PWM
#else
							tuningPhase = TuningPhase::measuring_with_fan_on;
							reprap.GetFansManager().SetFansValue(tuningFans, tuningFanPwm);		// turn fans on at full PWM
							cyclesToSkip = 2;
#endif
							ReportTuningUpdate();
						}
					}
#if TUNE_WITH_HALF_FAN
					else if (tuningPhase == TuningPhase::measuring_with_50pc_fan)
					{
						CalculateModel(fanOnParams);
						tuningPhase = TuningPhase::measuring_with_fan_on;
						ClearCounters();
						reprap.GetFansManager().SetFansValue(tuningFans, tuningFanPwm);			// turn fans fully on
						ReportTuningUpdate();
					}
#endif
					else
					{
						reprap.GetFansManager().SetFansValue(tuningFans, 0.0);					// turn fans off
						CalculateModel(fanOnParams);
						SetAndReportModelAfterTuning(true);
						StopTuning();
						break;
					}
				}
			}
			newTuningResult = false;
		}
		break;
	}
}

void RemoteHeater::ResetHeater() noexcept
{
	Heater::ResetHeater();
	previousExtrusionTemperatureBoost = 0.0;
}

GCodeResult RemoteHeater::ConfigurePortAndSensor(const char *portName, PwmFrequency freq, unsigned int sn, int ambientSn, const StringRef& reply)
{
	SetSensorNumber(sn);
	CanMessageGenericConstructor cons(M950HeaterParams);
	cons.AddUParam('H', GetHeaterNumber());
	cons.AddUParam('Q', freq);
	cons.AddUParam('T', sn);
	cons.AddStringParam('C', portName);
	cons.AddIParam('B', ambientSn);
	return cons.SendAndGetResponse(CanMessageType::m950Heater, boardAddress, reply);
}

GCodeResult RemoteHeater::SetPwmFrequency(PwmFrequency freq, const StringRef& reply)
{
	CanMessageGenericConstructor cons(M950HeaterParams);
	cons.AddUParam('H', GetHeaterNumber());
	cons.AddUParam('Q', freq);
	return cons.SendAndGetResponse(CanMessageType::m950Heater, boardAddress, reply);
}

GCodeResult RemoteHeater::ReportDetails(const StringRef& reply) const noexcept
{
	CanMessageGenericConstructor cons(M950HeaterParams);
	cons.AddUParam('H', GetHeaterNumber());
	return cons.SendAndGetResponse(CanMessageType::m950Heater, boardAddress, reply);
}

void RemoteHeater::SwitchOff() noexcept
{
	constexpr const char *errMsg = "Failed to switch off remote heater %u: %s\n";
	CanMessageBuffer * const buf = CanMessageBuffer::Allocate();
	if (buf == nullptr)
	{
		reprap.GetPlatform().MessageF(ErrorMessage, errMsg, GetHeaterNumber(), "no CAN buffer available");
	}
	else
	{
		const CanRequestId rid = CanInterface::AllocateRequestId(boardAddress, buf);
		auto msg = buf->SetupRequestMessage<CanMessageSetHeaterTemperatureV1>(rid, CanInterface::GetCanAddress(), boardAddress);
		msg->heaterNumber = GetHeaterNumber();
		msg->function = (uint16_t)reprap.GetHeat().GetHeaterFunction(GetHeaterNumber());
		msg->setPoint = GetTargetTemperature();
		msg->command = CanMessageSetHeaterTemperatureV1::commandOff;
		String<StringLength100> reply;
		if (CanInterface::SendRequestAndGetStandardReply(buf, rid, reply.GetRef()) != GCodeResult::ok)
		{
			reprap.GetPlatform().MessageF(ErrorMessage, errMsg, GetHeaterNumber(), reply.c_str());
		}
	}
	Heater::SwitchOff();
	previousExtrusionTemperatureBoost = 0.0;
}

GCodeResult RemoteHeater::ResetFault(const StringRef& reply) noexcept
{
	CanMessageBuffer * const buf = CanMessageBuffer::Allocate();
	if (buf == nullptr)
	{
		return GCodeResult::noCanBuffer;
	}

	const CanRequestId rid = CanInterface::AllocateRequestId(boardAddress, buf);
	auto msg = buf->SetupRequestMessage<CanMessageSetHeaterTemperatureV1>(rid, CanInterface::GetCanAddress(), boardAddress);
	msg->heaterNumber = GetHeaterNumber();
	msg->function =  (uint16_t)reprap.GetHeat().GetHeaterFunction(GetHeaterNumber());
	msg->setPoint = GetTargetTemperature();
	msg->command = CanMessageSetHeaterTemperatureV1::commandResetFault;
	return CanInterface::SendRequestAndGetStandardReply(buf, rid, reply);
}

float RemoteHeater::GetTemperature() const noexcept
{
	const uint32_t wlsr = whenLastStatusReceived;			// read this before calling millis() in case the CAN task updates it
	if (millis() - wlsr < RemoteStatusTimeout)
	{
		return lastTemperature;
	}

	TemperatureError err(TemperatureError::unknownError);
	return reprap.GetHeat().GetSensorTemperature(GetSensorNumber(), err);
}

float RemoteHeater::GetAveragePWM() const noexcept
{
	const uint32_t wlsr = whenLastStatusReceived;			// read this before calling millis() in case the CAN task updates it
	return (millis() - wlsr < RemoteStatusTimeout) ? (float)averagePwm / 255.0 : 0;
}

// Return the integral accumulator
float RemoteHeater::GetAccumulator() const noexcept
{
	return 0.0;		// not supported
}

// Auto tune this heater. The caller has already checked that no other heater is being tuned and has set up tuningTargetTemp, tuningPwm, tuningFans, tuningHysteresis and tuningFanPwm.
GCodeResult RemoteHeater::StartAutoTune(const StringRef& reply, bool seenA, float ambientTemp) noexcept
{
	CanMessageBuffer * const buf = CanMessageBuffer::Allocate();
	if (buf == nullptr)
	{
		return GCodeResult::noCanBuffer;
	}

	reprap.GetFansManager().SetFansValue(tuningFans, 0.0);

	tuningStartTemp.Clear();
	tuningBeginTime = millis();
	tuned = false;

	if (seenA)
	{
		tuningStartTemp.Add(ambientTemp);
		ClearCounters();
		timeSetHeating = millis();
		GCodeResult rslt = SendTuningCommand(reply, true, false);
		if (rslt != GCodeResult::ok)
		{
			return rslt;
		}
		tuningState = TuningState::heatingUp;
		tuningPhase = TuningPhase::heating_up;
		ReportTuningUpdate();
	}
	else
	{
		tuningState = TuningState::stabilising;
		tuningPhase = TuningPhase::checking_temperature_is_stable;
	}

	return GCodeResult::ok;
}

void RemoteHeater::SetFanFeedForwardPwm(float pwm) noexcept
{
	if (pwm != lastFanPwm)
	{
		lastFanPwm = pwm;
		UpdateFeedForward(true, false);
	}
}

void RemoteHeater::ApplyExtrusionFeedForward(float newExtrusionPwmBoost, float newTempBoost, bool isNonPrintingMove) noexcept
{
	if (newExtrusionPwmBoost != lastExtrusionPwmBoost || newTempBoost != extrusionTemperatureBoost)
	{
		lastExtrusionPwmBoost = newExtrusionPwmBoost;
		extrusionTemperatureBoost = newTempBoost;
		UpdateFeedForward(false, isNonPrintingMove);
	}
}

// Send a message to the remote heater to update its feedforward parameters
//TODO: should we change this to a message that doesn't wait for a response?
void RemoteHeater::UpdateFeedForward(bool fanOnly, bool nonPrintingExtruderMove) noexcept
{
	CanMessageBuffer buf;
	auto msg = buf.SetupRequestMessageNoRid<CanMessageHeaterFeedForwardV1>(CanInterface::GetCanAddress(), boardAddress);
	msg->heaterNumber = GetHeaterNumber();
	msg->fanPwmFraction = lastFanPwm;
	msg->fanOnly = fanOnly;
	msg->nonPrintingExtruderMove = nonPrintingExtruderMove;
	msg->extrusionPwmBoost = lastExtrusionPwmBoost;
	msg->extrusionTemperatureBoost = extrusionTemperatureBoost;
	CanInterface::SendMessageNoReplyNoFree(&buf);
}

void RemoteHeater::Suspend(bool sus) noexcept
{
	CanMessageBuffer * const buf = CanMessageBuffer::Allocate();
	if (buf != nullptr)
	{
		const CanRequestId rid = CanInterface::AllocateRequestId(boardAddress, buf);
		auto msg = buf->SetupRequestMessage<CanMessageSetHeaterTemperatureV1>(rid, CanInterface::GetCanAddress(), boardAddress);
		msg->heaterNumber = GetHeaterNumber();
		msg->function =  (uint16_t)reprap.GetHeat().GetHeaterFunction(GetHeaterNumber());
		msg->setPoint = GetTargetTemperature();
		msg->command = (sus) ? CanMessageSetHeaterTemperatureV1::commandSuspend : CanMessageSetHeaterTemperatureV1::commandUnsuspend;
		String<1> dummy;
		(void) CanInterface::SendRequestAndGetStandardReply(buf, rid, dummy.GetRef());
	}
}

HeaterMode RemoteHeater::GetMode() const noexcept
{
	const uint32_t wlsr = whenLastStatusReceived;			// read this before calling millis() in case the CAN task updates it
	return (tuningState != TuningState::notTuning) ? HeaterMode::tuning0_settling
		: (millis() - wlsr < RemoteStatusTimeout) ? lastMode
			: HeaterMode::offline;
}

// This isn't just called to turn the heater on, it is called when the temperature needs to be updated
GCodeResult RemoteHeater::SwitchOn(const StringRef& reply) noexcept
{
	CanMessageBuffer * const buf = CanMessageBuffer::Allocate();
	if (buf == nullptr)
	{
		return GCodeResult::noCanBuffer;
	}

	const CanRequestId rid = CanInterface::AllocateRequestId(boardAddress, buf);
	auto msg = buf->SetupRequestMessage<CanMessageSetHeaterTemperatureV1>(rid, CanInterface::GetCanAddress(), boardAddress);
	msg->heaterNumber = GetHeaterNumber();
	msg->function = (uint16_t)reprap.GetHeat().GetHeaterFunction(GetHeaterNumber());
	msg->setPoint = GetTargetTemperature();
	msg->command = CanMessageSetHeaterTemperatureV1::commandOn;
	const GCodeResult rslt = CanInterface::SendRequestAndGetStandardReply(buf, rid, reply);
	if (lastMode == HeaterMode::off && rslt <= GCodeResult::warning)
	{
		// If the heater was previously off then we need to change lastMode, otherwise if M116 is executed before we get an update from the expansion board
		// then it will treat the heater as inactive and not wait for it to reach temperature
		lastMode = HeaterMode::heating;
	}
	return rslt;
}

// Set a default model depending on the heater type
GCodeResult RemoteHeater::SetDefaultModel(HeaterFunction func) noexcept
{
	CanMessageBuffer * const buf = CanMessageBuffer::Allocate();
	if (buf == nullptr)
	{
		return GCodeResult::noCanBuffer;
	}

	const CanRequestId rid = CanInterface::AllocateRequestId(boardAddress, buf);
	auto msg = buf->SetupRequestMessage<CanMessageSetDefaultHeaterModel>(rid, CanInterface::GetCanAddress(), boardAddress);
	msg->heater = GetHeaterNumber();
	msg->heaterFunction = (uint16_t)func;
	String<1> dummy;
	const GCodeResult rslt = CanInterface::SendRequestAndGetCustomReply
								(	buf, rid, dummy.GetRef(), nullptr, nullptr, CanMessageType::heaterModelReport,
									[this, buf](const CanMessageBuffer*) noexcept->void
									{
										model.SetDefaultModel(buf->msg.heaterModelReport.model);
									}
								);
	return rslt;
}

// This is called when the heater model has been updated
GCodeResult RemoteHeater::UpdateRemoteModel(const StringRef& reply) noexcept
{
	CanMessageBuffer * const buf = CanMessageBuffer::Allocate();
	if (buf != nullptr)
	{
		const CanRequestId rid = CanInterface::AllocateRequestId(boardAddress, buf);
		CanMessageHeaterModelV3 * const msg = buf->SetupRequestMessage<CanMessageHeaterModelV3>(rid, CanInterface::GetCanAddress(), boardAddress);
		GetModel().SetupCanMessage(GetHeaterNumber(), *msg);
		return CanInterface::SendRequestAndGetStandardReply(buf, rid, reply);
	}

	return GCodeResult::noCanBuffer;
}

GCodeResult RemoteHeater::UpdateFaultDetectionParameters(const StringRef& reply) noexcept
{
	CanMessageBuffer *const buf = CanMessageBuffer::Allocate();
	if (buf != nullptr)
	{
		const CanRequestId rid = CanInterface::AllocateRequestId(boardAddress, buf);
		CanMessageSetHeaterFaultDetectionParameters * const msg = buf->SetupRequestMessage<CanMessageSetHeaterFaultDetectionParameters>(rid, CanInterface::GetCanAddress(), boardAddress);
		msg->heater = GetHeaterNumber();
		msg->maxFaultTime = GetMaxHeatingFaultTime();
		msg->maxTempExcursion = GetMaxTemperatureExcursion();
		msg->maxBadTemperatureCount = GetMaxBadTemperatureCount();
		msg->version35 = true;
		return CanInterface::SendRequestAndGetStandardReply(buf, rid, reply);
	}

	return GCodeResult::noCanBuffer;
}

GCodeResult RemoteHeater::UpdateHeaterMonitors(const StringRef& reply) noexcept
{
	CanMessageBuffer * const buf = CanMessageBuffer::Allocate();
	if (buf != nullptr)
	{
		const CanRequestId rid = CanInterface::AllocateRequestId(boardAddress, buf);
		CanMessageSetHeaterMonitors * const msg = buf->SetupRequestMessage<CanMessageSetHeaterMonitors>(rid, CanInterface::GetCanAddress(), boardAddress);
		msg->heater = GetHeaterNumber();
		msg->numMonitors = MaxMonitorsPerHeater;
		for (size_t i = 0; i < MaxMonitorsPerHeater; ++i)
		{
			msg->monitors[i].limit = monitors[i].GetTemperatureLimit();
			msg->monitors[i].sensor = monitors[i].GetSensorNumber();
			msg->monitors[i].action = (uint8_t)monitors[i].GetAction();
			msg->monitors[i].trigger = (int8_t)monitors[i].GetTrigger();
			msg->monitors[i].zero = 0;										// this was added after release 3.7.1 so may not be zero in earlier firmware versions
		}
		return CanInterface::SendRequestAndGetStandardReply(buf, rid, reply);
	}

	return GCodeResult::noCanBuffer;
}

// This function processes an incoming heater report from an expansion board
void RemoteHeater::UpdateRemoteStatus(CanAddress src, const CanHeaterReport& report) noexcept
{
	if (src == boardAddress)
	{
		lastMode = (HeaterMode)report.mode;
		averagePwm = report.averagePwm;
		lastTemperature = report.GetTemperature();
		whenLastStatusReceived = millis();
	}
}

// This function processes an incoming heater tuning report from an expansion board
void RemoteHeater::UpdateHeaterTuning(CanAddress src, const CanMessageHeaterTuningReport& msg) noexcept
{
	if (src == boardAddress && tuningState >= TuningState::idleCycles && !newTuningResult)
	{
		// The first one or two cycles after turning the fan on may be measured before the fan is up to speed, especially on INDX
		if (tuningPhase == TuningPhase::measuring_with_fan_on && cyclesToSkip != 0)
		{
			--cyclesToSkip;								// give the fan time to reach speed
		}
		else
		{
			tOn.Add((float)msg.ton);
			tOff.Add((float)msg.toff);
			dHigh.Add((float)msg.dhigh);
			dLow.Add((float)msg.dlow);
			heatingRateAcc.Add(msg.heatingRate);
			coolingRateAcc.Add(msg.coolingRate);
			tuningVoltage.Add(msg.voltage);
			currentCoolingRate = msg.coolingRate;
			tuningCyclesDone = msg.cyclesDone;
			newTuningResult = true;
		}
	}
}

GCodeResult RemoteHeater::SendTuningCommand(const StringRef& reply, bool on, bool calibrate) noexcept
{
	CanMessageBuffer * const buf = CanMessageBuffer::Allocate();
	if (buf == nullptr)
	{
		return GCodeResult::noCanBuffer;
	}

	const CanRequestId rid = CanInterface::AllocateRequestId(boardAddress, buf);
	auto msg = buf->SetupRequestMessage<CanMessageHeaterTuningCommand>(rid, CanInterface::GetCanAddress(), boardAddress);
	msg->heaterNumber = GetHeaterNumber();
	msg->on = on;
	msg->calibrate = calibrate;
	msg->highTemp = tuningTargetTemp;
	msg->lowTemp = tuningTargetTemp - tuningHysteresis;
	msg->pwm = tuningPwm;
	msg->peakTempDrop = TuningPeakTempDrop;
	return CanInterface::SendRequestAndGetStandardReply(buf, rid, reply);
}

void RemoteHeater::StopTuning() noexcept
{
	tuningState = TuningState::notTuning;
	tuningPhase = TuningPhase::checking_temperature_is_stable;
	String<StringLength100> reply;
	if (SendTuningCommand(reply.GetRef(), false, false) != GCodeResult::ok)
	{
		reprap.GetPlatform().MessageF(ErrorMessage, "%s\n", reply.c_str());
		reprap.GetPlatform().MessageF(ErrorMessage, "DANGER! Failed to stop tuning heater %u on CAN board %u, suggest turn power off\n", GetHeaterNumber(), boardAddress);
	}
}

#if SUPPORT_REMOTE_COMMANDS

// This should never be called
GCodeResult RemoteHeater::TuningCommand(const CanMessageHeaterTuningCommand& msg, const StringRef& reply) noexcept
{
	reply.copy("not supported on remote heaters");
	return GCodeResult::error;
}

#endif

#endif

// End

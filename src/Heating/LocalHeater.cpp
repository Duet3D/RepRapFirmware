/*
 * Pid.cpp
 *
 *  Created on: 21 Jul 2016
 *      Author: David
 */

#include "LocalHeater.h"
#include <GCodes/GCodes.h>
#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include "Heat.h"
#include "HeaterMonitor.h"
#include <Platform/Platform.h>
#include <Platform/RepRap.h>
#include <Platform/Event.h>
#include <Tools/Tool.h>

#if SUPPORT_REMOTE_COMMANDS

# include <CAN/CanInterface.h>

namespace ExpansionMode
{

// Variables used during heater tuning
static float tuningHighTemp;							// the target upper temperature
static float tuningLowTemp;								// the target lower temperature
static float tuningPeakTempDrop;						// must be well below TuningHysteresis

static uint32_t dHigh;
static uint32_t dLow;
static uint32_t tOn;
static uint32_t tOff;
static float heatingRate;
static float coolingRate;
static float tuningVoltage;								// the VIN voltage with the heater on

static uint16_t cyclesDone;
static bool tuningCycleComplete;

}

#endif

// Member functions and constructors

LocalHeater::LocalHeater(unsigned int heaterNum) noexcept : Heater(heaterNum), mode(HeaterMode::off)
{
	LocalHeater::ResetHeater();
	SetHeater(0.0);							// set up the pin even if the heater is not enabled (for PCCB)

	// Time the sensor was last sampled.  During startup, we use the current
	// time as the initial value so as to not trigger an immediate warning from the Tick ISR.
	lastSampleTime = millis();
}

LocalHeater::~LocalHeater() noexcept
{
	LocalHeater::SwitchOff();
	for (auto& port : ports)
	{
		port.Release();
	}
}

float LocalHeater::GetTemperature() const noexcept
{
	return temperature;
}

float LocalHeater::GetAccumulator() const noexcept
{
	return iAccumulator;
}

inline void LocalHeater::SetHeater(float power) const noexcept
{
	for (auto& port : ports)
	{
		port.WriteAnalog(power);
	}
}

void LocalHeater::ResetHeater() noexcept
{
	Heater::ResetHeater();
	lastExtrusionTemperatureBoost = 0.0;
	mode = HeaterMode::off;
	previousTemperaturesGood = 0;
	previousTemperatureIndex = 0;
	iAccumulator = 0.0;
	badTemperatureCount = 0;
	averagePWM = lastPwm = 0.0;
	heaterExcursionFaultCount = 0;
#if CHECK_HEATER_PWM
	heaterPwmFaultCount = 0;
#endif
	temperature = BadErrorTemperature;
}

// Configure the heater port and the sensor number
GCodeResult LocalHeater::ConfigurePortAndSensor(const char *_ecv_array portName, PwmFrequency freq, unsigned int sn, int ambientSn, const StringRef& reply)
{
	if constexpr (MaxPortsPerHeater == 1)
	{
		if (!ports[0].AssignPort(portName, reply, PinUsedBy::heater, PinAccess::pwm))
		{
			return GCodeResult::error;
		}
	}
	else
	{
		PinAccess access[MaxPortsPerHeater];
		IoPort *_ecv_from portAddrs[MaxPortsPerHeater];
		for (size_t i = 0; i < MaxPortsPerHeater; ++i)
		{
			access[i] = PinAccess::pwm;
			portAddrs[i] = &ports[i];
		}
		if (IoPort::AssignPorts(portName, reply, PinUsedBy::heater, MaxPortsPerHeater, portAddrs, access) == 0)
		{
			return GCodeResult::error;
		}
	}

	for (auto& port : ports)
	{
		port.SetFrequency(freq);
	}

	SetSensorNumber(sn);
	SetAmbientSensorNumber(ambientSn);
	if (reprap.GetHeat().FindSensor(sn).IsNull())
	{
		reply.printf("Sensor number %u has not been defined", sn);
		return GCodeResult::warning;
	}
	return GCodeResult::ok;
}

GCodeResult LocalHeater::SetPwmFrequency(PwmFrequency freq, const StringRef& reply) noexcept
{
	for (auto& port : ports)
	{
		port.SetFrequency(freq);
	}
	return GCodeResult::ok;
}

GCodeResult LocalHeater::ReportDetails(const StringRef& reply) const noexcept
{
	reply.printf("Heater %u pins(s) ", GetHeaterNumber());
	ports[0].AppendPinName(reply);
	if constexpr (MaxPortsPerHeater > 1)
	{
		for (size_t i = 1; i < MaxPortsPerHeater && ports[i].IsValid(); ++i)
		{
			reply.cat('+');
			ports[i].AppendPinName(reply);
		}
	}

	ports[0].AppendFrequency(reply);

	if (GetSensorNumber() >= 0)
	{
		reply.catf(", sensor %d", GetSensorNumber());
	}
	else
	{
		reply.cat(", no sensor");
	}
	if (GetAmbientSensorNumber() >= 0)
	{
		reply.catf(", ambient sensor %d", GetAmbientSensorNumber());
	}
	else
	{
		reply.cat(", no ambient sensor");
	}
	return GCodeResult::ok;
}

// Read and store the temperature of this heater and returns the error code.
TemperatureError LocalHeater::ReadTemperature() noexcept
{
	TemperatureError err(TemperatureError::unknownError);
	temperature = reprap.GetHeat().GetSensorTemperature(GetSensorNumber(), err);		// in the event of an error, err is set and BAD_ERROR_TEMPERATURE is returned
	if (GetAmbientSensorNumber() >= 0)
	{
		TemperatureError err2(TemperatureError::unknownError);
		ambientTemperature = reprap.GetHeat().GetSensorTemperature(GetAmbientSensorNumber(), err2);		// in the event of an error, err is set and BAD_ERROR_TEMPERATURE is returned
		if (err2 != TemperatureError::ok)
		{
			ambientTemperature = NormalAmbientTemperature;
		}
	}
	else
	{
		ambientTemperature = NormalAmbientTemperature;
	}
	return err;
}

// This must be called whenever the heater is turned on, and any time the heater is active and the target temperature is changed
GCodeResult LocalHeater::SwitchOn(const StringRef& reply) noexcept
{
	if (!GetModel().IsEnabled())
	{
		reply.printf("Heater %u not switched on due to bad model", GetHeaterNumber());
		return GCodeResult::error;
	}

	if (mode == HeaterMode::fault)
	{
		reply.printf("Heater %u not switched on due to temperature fault", GetHeaterNumber());
		return GCodeResult::error;
	}

	const float target = min<float>(GetTargetTemperature() + extrusionTemperatureBoost, GetHighestTemperatureLimit());
	UpdateHeaterMode(target);
	return GCodeResult::ok;
}

// Determine and if necessary change the current heater mode
void LocalHeater::UpdateHeaterMode(float targetTemperature) noexcept
{
	const HeaterMode newMode = (temperature + TemperatureCloseEnough < targetTemperature) ? HeaterMode::heating
					: (temperature > targetTemperature + TemperatureCloseEnough) ? HeaterMode::cooling
						: HeaterMode::stable;
	if (newMode != mode)
	{
		// The Heat task can preempt the GCodes task that calls this, so lock out the Heat task while we update multiple variables
		TaskCriticalSectionLocker lock;
		if (newMode == HeaterMode::heating)
		{
			lastTemperatureValue = temperature;
			lastTemperatureMillis = timeSetHeating = millis();
		}
		heaterExcursionFaultCount = 0;
#if CHECK_HEATER_PWM
		heaterPwmFaultCount = 0;
#endif
		mode = newMode;
	}
}

// Switch off the specified heater. If in tuning mode, delete the array used to store tuning temperature readings.
void LocalHeater::SwitchOff() noexcept
{
	lastPwm = 0.0;
	if (GetModel().IsEnabled())
	{
		SetHeater(0.0);
		if (mode > HeaterMode::off)
		{
			mode = HeaterMode::off;
			if (reprap.Debug(Module::Heat))
			{
				reprap.GetPlatform().MessageF(GenericMessage, "Heater %u switched off\n", GetHeaterNumber());
			}
		}
	}
	Heater::SwitchOff();
	lastExtrusionTemperatureBoost = 0.0;
}

// Set a default model depending on the heater type
GCodeResult LocalHeater::SetDefaultModel(HeaterFunction func) noexcept
{
	GCodeResult rslt = GCodeResult::ok;
	switch (func)
	{
	default:
		rslt = GCodeResult::error;
		// Return an error but set the default tool model, which is safest as it has the highest expected heating rate
		[[fallthrough]];
	case HeaterFunction::tool:
		model.SetDefaultModel(DefaultToolHeaterModel);
		break;

	case HeaterFunction::bed:
		model.SetDefaultModel(DefaultBedHeaterModel);
		break;

	case HeaterFunction::chamber:
		model.SetDefaultModel(DefaultChamberHeaterModel);
		break;
	}
	return rslt;
}

// This is called when the heater model has been updated. Returns true if successful.
GCodeResult LocalHeater::UpdateRemoteModel(const StringRef& reply) noexcept
{
	return GCodeResult::ok;
}

// This is the main heater control loop function
void LocalHeater::Spin() noexcept
{
	// Read the temperature even if the heater is suspended or the model is not enabled
	const TemperatureError err = ReadTemperature();

	// Handle any temperature reading error and calculate the temperature rate of change, if possible
	if (err != TemperatureError::ok)
	{
		previousTemperaturesGood <<= 1;				// this reading isn't a good one
		if (mode > HeaterMode::suspended)			// don't worry about errors when reading heaters that are switched off or flagged as having faults
		{
			// Error may be a temporary error and may correct itself after a few additional reads
			badTemperatureCount++;
			if (badTemperatureCount > GetMaxBadTemperatureCount())
			{
				RaiseHeaterFault(HeaterFaultType::failedToReadSensor, "%s", err.ToString());
			}
		}
		// We leave lastPWM alone if we have a temporary temperature reading error
	}
	else
	{
		// We have an apparently-good temperature reading. Calculate the derivative, if possible.
		float derivative = 0.0;
		bool gotDerivative = false;
		badTemperatureCount = 0;
		if ((previousTemperaturesGood & (1u << (NumPreviousTemperatures - 1))) != 0)
		{
			const float tentativeDerivative = (SecondsToMillis/(float)HeatSampleIntervalMillis) * (temperature - previousTemperatures[previousTemperatureIndex])
							/ (float)(NumPreviousTemperatures);
			// Some sensors give occasional temperature spikes. We don't expect the temperature to increase by more than 10C/second.
			if (fabsf(tentativeDerivative) <= 10.0)
			{
				derivative = tentativeDerivative;
				gotDerivative = true;
			}
		}
		previousTemperatures[previousTemperatureIndex] = temperature;
		previousTemperaturesGood = (previousTemperaturesGood << 1) | 1u;
		previousTemperatureIndex = (previousTemperatureIndex + 1) % NumPreviousTemperatures;

		if (GetModel().IsEnabled())
		{
			// Get the target temperature and the error
			const float targetTemperature = min<float>(GetTargetTemperature() + extrusionTemperatureBoost, GetHighestTemperatureLimit());

			if (IsPidMode(mode) && extrusionTemperatureBoost != lastExtrusionTemperatureBoost)
			{
				UpdateHeaterMode(targetTemperature);									// calculate new heater mode to prevent heater fault due to exceededAllowedExcursion
				lastExtrusionTemperatureBoost = extrusionTemperatureBoost;
			}

			const float error = targetTemperature - temperature;

#if HAS_VOLTAGE_MONITOR
			const float currentVoltage = (GetFunction() == HeaterFunction::tool) ? reprap.GetPlatform().GetCurrentPowerVoltage() : 0.0;		// correct PWM for voltage if it is a tool heater
#else
			constexpr float currentVoltage = 0.0;
#endif
			// Do the heating checks
			switch (mode)
			{
			case HeaterMode::heating:
				if (error <= TemperatureCloseEnough)
				{
					mode = HeaterMode::stable;
					heaterExcursionFaultCount = 0;
#if CHECK_HEATER_PWM
					heaterPwmFaultCount = 0;
#endif
				}
				else
				{
					const uint32_t now = millis();
					if ((float)(now - timeSetHeating) < GetModel().GetDeadTime() * SecondsToMillis * 2)		// wait for twice the dead time before we start looking at the temperature rise
					{
						// Record the temperature for when we are past the dead time
						lastTemperatureValue = temperature;
						lastTemperatureMillis = now;
					}
					else if (gotDerivative)												// this is a check in case we just had a temperature spike
					{
						const float expectedRate = GetExpectedHeatingRate(currentVoltage);
						const float minSamplingInterval = 3.0/expectedRate;				// only check the temperature when we expect at least 3C rise since last time
						const float actualInterval = (float)(now - lastTemperatureMillis) * MillisToSeconds;
						if (actualInterval >= minSamplingInterval)
						{
							// Check that we are heating fast enough, and if so, take another sample
							const float expectedTemperatureRise = expectedRate * actualInterval;
							const float actualTemperatureRise = temperature - lastTemperatureValue;
							// Bed heaters sometimes have much slower long term heating rates than their short term heating rates, so allow them a lower measured heating rate
							if (actualTemperatureRise < expectedTemperatureRise * MinTemperatureRiseFactors[(unsigned int)GetFunction()])
							{
								++heaterExcursionFaultCount;
								if ((float)(heaterExcursionFaultCount * HeatSampleIntervalMillis) > GetMaxHeatingFaultTime() * SecondsToMillis)
								{
									RaiseHeaterFault(HeaterFaultType::temperatureRisingTooSlowly,
														"expected %.2f" DEGREE_SYMBOL "C/sec measured %.2f" DEGREE_SYMBOL "C/sec",
															(double)expectedRate, (double)(actualTemperatureRise/actualInterval));
								}
							}
							else
							{
								lastTemperatureValue = temperature;
								lastTemperatureMillis = now;
								if (heaterExcursionFaultCount != 0)
								{
									--heaterExcursionFaultCount;
								}
							}
						}
					}
				}
				break;

			case HeaterMode::stable:
				// Check for maximum temperature excursion exceeded when we were at a stable temperature.
				if (   fabsf(error) > GetMaxTemperatureExcursion()
					&& (   error > 0.0											// if the temperature we are reading has dropped unexpectedly, e.g. indirect sensor can no longer see a tool
						|| temperature > MaxAmbientTemperature					// or the temperature reading is too high and greater than a reasonable ambient temperature (should we use chamber temperature instead, for a tool heater?)
					   )
				   )
				{
					++heaterExcursionFaultCount;
					if ((float)(heaterExcursionFaultCount * HeatSampleIntervalMillis) > GetMaxHeatingFaultTime() * SecondsToMillis)
					{
						RaiseHeaterFault(HeaterFaultType::exceededAllowedExcursion,
											"target %.1f" DEGREE_SYMBOL "C actual %.1f" DEGREE_SYMBOL "C",
												(double)targetTemperature, (double)temperature);
					}
				}
				else if (heaterExcursionFaultCount != 0)
				{
					--heaterExcursionFaultCount;
				}
				break;

			case HeaterMode::cooling:
				if (-error <= TemperatureCloseEnough && targetTemperature > MaxAmbientTemperature)
				{
					// We have cooled to close to the target temperature, so we should now maintain that temperature
					mode = HeaterMode::stable;
					heaterExcursionFaultCount = 0;
#if CHECK_HEATER_PWM
					heaterPwmFaultCount = 0;
#endif
				}
				else
				{
					// We could check for temperature excessive or not falling here, but without an alarm or a power-off mechanism, there is not much we can do
					// TODO emergency stop?
				}
				break;

			default:		// this covers off, fault, suspended, and the auto tuning states
				break;
			}

			// Calculate the PWM
			if (mode <= HeaterMode::suspended)
			{
				lastPwm = 0.0;
			}
			else if (mode >= HeaterMode::firstTuningMode)
			{
				DoTuningStep();
			}
			else
			{
				// Performing normal temperature control
				if (GetModel().UsePid())
				{
					// Using PID mode. Determine the PID parameters to use.
					const bool inLoadMode = (mode == HeaterMode::stable) || fabsf(error) < 3.0;		// use standard PID when maintaining temperature
					const PidParameters& params = GetModel().GetPidParameters(inLoadMode);

					// If the P and D terms together demand that the heater is full on or full off, disregard the I term
					const float errorMinusDterm = error - (params.tD * derivative);
					const float pPlusD = params.kP * errorMinusDterm;
					const float expectedActualPwm = GetModel().EstimateRequiredPwm(temperature - ambientTemperature, lastFanPwm, currentVoltage, lastExtrusionPwmBoost);
					if (pPlusD + expectedActualPwm > GetModel().GetMaxPwm())
					{
						lastPwm = GetModel().GetMaxPwm();
						// If we are heating up, preset the I term to the expected PWM at this temperature, ready for the switch over to PID
						if (mode == HeaterMode::heating && error > 0.0 && derivative > 0.0)
						{
							iAccumulator = expectedActualPwm;
						}
					}
					else if (pPlusD + expectedActualPwm < 0.0)
					{
						lastPwm = 0.0;
					}
					else
					{
						TaskCriticalSectionLocker lock;					// avoid a race with tasks that implement feedforward
						iAccumulator = constrain<float>
										(iAccumulator + (error * params.kP * params.recipTi * (HeatSampleIntervalMillis * MillisToSeconds)),
											0.0, GetModel().GetMaxPwm());
						lastPwm = constrain<float>(pPlusD + iAccumulator, 0.0, GetModel().GetMaxPwm());
					}

					// The following safety check is no good for bed heaters that have a large thermal reservoir loosely coupled to the heater,
					// because the required PWM is higher than the expected value from tuning until the reservoir has heated up.
					// So we apply it to tool heaters only.
#if CHECK_HEATER_PWM
					if (mode == HeaterMode::stable && GetFunction() == HeaterFunction::tool)
					{
						const float limitedAccumulator = min<float>(iAccumulator, GetModel().GetMaxPwm());
						const float expectedMaxPwm = GetModel().EstimateRequiredPwm(temperature - ambientTemperature, lastFanPwm, currentVoltage, allowedExtrusionPwmBoost);
						if (limitedAccumulator > expectedMaxPwm * GetPwmFaultLevel())
						{
							++heaterPwmFaultCount;
							if (heaterPwmFaultCount * HeatSampleIntervalMillis > GetMaxPwmFaultTime() * SecondsToMillis)
							{
								RaiseHeaterFault(HeaterFaultType::pwmTooHigh,
													"expected %.3f actual %.3f",
														(double)expectedMaxPwm, (double)limitedAccumulator);
							}
						}
						else if (heaterPwmFaultCount != 0)
						{
							--heaterPwmFaultCount;
						}
					}
#endif
				}
				else
				{
					// Using bang-bang mode
					lastPwm = (error > 0.0) ? GetModel().GetMaxPwm() : 0.0;
				}

				// Check if the generated PWM signal needs to be inverted for inverse temperature control
				if (GetModel().IsInverted())
				{
					lastPwm = GetModel().GetMaxPwm() - lastPwm;
				}
			}

			// Verify that everything is operating in the required temperature range
			for (size_t i = 0; i < ARRAY_SIZE(monitors); ++i)
			{
				HeaterMonitor& prot = monitors[i];
				if (!prot.Check(GetMaxBadTemperatureCount()))
				{
					if (reprap.Debug(Module::Heat))
					{
						reprap.GetPlatform().MessageF(GenericMessage, "Heater %u protection kicked in\n", GetHeaterNumber());
					}
					lastPwm = 0.0;
					switch (prot.GetAction())
					{
					case HeaterMonitorAction::ShutDown:
						reprap.GetHeat().SwitchOffAll(true);
						reprap.GetPlatform().AtxPowerOff();
						break;

					case HeaterMonitorAction::GenerateFault:
						RaiseHeaterFault(HeaterFaultType::monitorTriggered, "monitor %u was triggered", i);
						break;

					case HeaterMonitorAction::TemporarySwitchOff:
						// Do nothing, the PWM value has already been set above
						break;

					case HeaterMonitorAction::PermanentSwitchOff:
						SwitchOff();
						break;
					}
				}
			}
		}
		else
		{
			lastPwm = 0.0;
		}

		// Set the heater power and update the average PWM
		SetHeater(lastPwm);
		constexpr float avgFactor = HeatSampleIntervalMillis/(HeatPwmAverageTime * SecondsToMillis);
		averagePWM = (averagePWM * (1.0 - avgFactor)) + (lastPwm * avgFactor);

		// For temperature sensors which do not require frequent sampling and averaging,
		// their temperature is read here and error/safety handling performed.  However,
		// unlike the Tick ISR, this code is not executed at interrupt level and consequently
		// runs the risk of having undesirable delays between calls.  To guard against this,
		// we record for each PID object when it was last sampled and have the Tick ISR
		// take action if there is a significant delay since the time of last sampling.
		lastSampleTime = millis();

//  	debugPrintf("Heater %d: e=%f, P=%f, I=%f, d=%f, r=%f\n", heater, error, pp.kP*error, temp_iState, temp_dState, result);
	}
}

GCodeResult LocalHeater::ResetFault(const StringRef& reply) noexcept
{
	badTemperatureCount = 0;
	if (mode == HeaterMode::fault)
	{
		mode = HeaterMode::off;
		SwitchOff();
	}
	return GCodeResult::ok;
}

float LocalHeater::GetAveragePWM() const noexcept
{
	return averagePWM;
}

// Get a conservative estimate of the expected heating rate at the current temperature and average PWM. The result may be negative.
float LocalHeater::GetExpectedHeatingRate(float voltage) const noexcept
{
	const float temperatureRise = max<float>(temperature - LowAmbientTemperature, 0.0);
	const float pwm = min<float>(GetAveragePWM(), lastPwm);
	return GetModel().GetExpectedHeatingRate(temperatureRise, 1.0, pwm, voltage, 0.0);
}

// Auto tune this heater. The caller has already checked that no other heater is being tuned and has set up tuningTargetTemp, tuningPwm, tuningFans, tuningHysteresis and tuningFanPwm.
GCodeResult LocalHeater::StartAutoTune(const StringRef& reply, bool seenA, float ambientTemp) noexcept
{
	if (lastPwm > 0.0 || GetAveragePWM() > 0.02)
	{
		reply.printf("heater %u must be off and cold before auto tuning it", GetHeaterNumber());
		return GCodeResult::error;
	}

	reprap.GetFansManager().SetFansValue(tuningFans, 0.0);

	tuningStartTemp.Clear();
	tuningBeginTime = millis();
	tuned = false;					// assume failure

	if (seenA)
	{
		tuningStartTemp.Add(ambientTemp);
		ClearCounters();
		timeSetHeating = millis();
		{
			TaskCriticalSectionLocker lock;							// the Heat task clears lastPwm for as long as the heater is off
			lastPwm = tuningPwm;									// turn on heater at specified power
			tuningPhase = TuningPhase::heating_up;
			mode = HeaterMode::tuning1_heating_up;
		}
		ReportTuningUpdate();
	}
	else
	{
		tuningPhase = TuningPhase::checking_temperature_is_stable;
		mode = HeaterMode::tuning0_settling;
	}

	return GCodeResult::ok;
}

// Call this when the PWM of a cooling fan has changed. If there are multiple fans, caller must divide pwmChange by the number of fans.
void LocalHeater::SetFanFeedForwardPwm(float pwm) noexcept
{
	if (mode == HeaterMode::stable)
	{
		const float oldFanPwm = lastFanPwm;
		lastFanPwm = pwm;
		const float boost = GetModel().GetPwmCorrectionForFan(GetTargetTemperature() - ambientTemperature, oldFanPwm, pwm) * FanFeedForwardMultiplier;
		TaskCriticalSectionLocker lock;
		iAccumulator += boost;
	}
}

// Set extrusion feedforward
void LocalHeater::ApplyExtrusionFeedForward(float newExtrusionPwmBoost, float newTempBoost, bool isNonPrintingMove) noexcept
{
	// The logic here is similar to the logic in function LocalHeater::ApplyFeedForward except that the fan PWM is handled separately
	TaskCriticalSectionLocker lock;										// we need to update lastExtrusionPwmBoost and iAccumulator atomically to avoid a race condition
	allowedExtrusionPwmBoost = newExtrusionPwmBoost;
	float requiredPwmBoostChange;
	if (isNonPrintingMove)
	{
		requiredPwmBoostChange = -lastExtrusionPwmBoost;
		lastExtrusionPwmBoost = 0.0;
	}
	else
	{
		requiredPwmBoostChange = newExtrusionPwmBoost - lastExtrusionPwmBoost;
		lastExtrusionPwmBoost = newExtrusionPwmBoost;
		extrusionTemperatureBoost = newTempBoost;
	}

	if (mode == HeaterMode::stable)
	{
		iAccumulator += requiredPwmBoostChange;
	}
}

/* Notes on the auto tune algorithm
 *
 * We use Cohen-Coon tuning. This models the heating process as a first-order process (i.e. one that with constant heating
 * power approaches the equilibrium temperature exponentially) with dead time. This process is defined by three constants:
 *
 *  G is the gain of the system, i.e. the increase in ultimate temperature increase per unit of additional PWM
 *  td is the dead time, i.e. the time between increasing the heater PWM and the temperature following an exponential curve
 *  tc is the time constant of the exponential curve
 *
 * If the temperature is stable at T0 to begin with, the temperature at time t after increasing heater PWM by p is:
 *  T = T0 when t <= td
 *  T = T0 + G * p * (1 - exp((t - td)/tc)) when t >= td
 * In practice the transition from no change to the exponential curve is not instant, however this model is a reasonable approximation.
 *
 * Having a process model allows us to preset the I accumulator to a suitable value when switching between heater full on/off and using PID.
 * It also makes it easier to include feedforward terms.
 *
 * We can calculate the P, I and D parameters from G, td and tc using the modified Cohen-Coon tuning rules, or the Ho et al tuning rules.
 *    Cohen-Coon (modified to use half the original Kc value):
 *     Kc = (0.67/G) * (tc/td + 0.185)
 *     Ti = 2.5 * td * (tc + 0.185 * td)/(tc + 0.611 * td)
 *     Td = 0.37 * td * tc/(tc + 0.185 * td)
 *    Ho et al, best response to load changes:
 *     Kc = (1.435/G) * (td/tc)^-0.921
 *     Ti = 1.14 * (td/tc)^0.749
 *     Td = 0.482 * tc * (td/tc)^1.137
 *    Ho et al, best response to setpoint changes:
 *     Kc = (1.086/G) * (td/tc)^-0.869
 *     Ti = tc/(0.74 - 0.13 * td/tc)
 *     Td = 0.348 * tc * (td/tc)^0.914
 */

// This is called on each temperature sample when auto tuning
// It must set lastPWM to the required PWM before returning, unless it is the same as last time.
void LocalHeater::DoTuningStep() noexcept
{
	const uint32_t now = millis();
	switch (mode)
	{
	case HeaterMode::tuning0_settling:		// Waiting for initial temperature to settle after any thermostatic fans have turned on
		if (tuningStartTemp.GetNumSamples() < 5000/HeatSampleIntervalMillis)
		{
			tuningStartTemp.Add(temperature);							// take another reading until we have samples temperatures for 5 seconds
			return;
		}

		if (tuningStartTemp.GetDeviation() <= 2.0)
		{
			// Currently, local heaters never need to be calibrated, so we always skip that phase
			mode = HeaterMode::tuning0a_calibrating_heater;
			tuningPhase = TuningPhase::calibrating_heater;
			ReportTuningUpdate(true);

			mode = HeaterMode::tuning1_heating_up;
			tuningPhase = TuningPhase::heating_up;
			ReportTuningUpdate();
			timeSetHeating = now;
			lastPwm = tuningPwm;										// turn on heater at specified power
			return;
		}

		if (now - tuningBeginTime < 20000)
		{
			// Allow up to 20 seconds for starting temperature to settle
			return;
		}

		reprap.GetPlatform().Message(GenericMessage, "Auto tune cancelled because starting temperature is not stable\n");
		break;

	case HeaterMode::tuning1_heating_up:								// Heating up
#if SUPPORT_REMOTE_COMMANDS
		if (CanInterface::InExpansionMode())
		{
			if (temperature >= ExpansionMode::tuningHighTemp)			// if reached target
			{
				// Move on to next phase
				lastPwm = 0.0;
				SetHeater(0.0);
				peakTemp = afterPeakTemp = temperature;
				lastOffTime = peakTime = afterPeakTime = now;
				mode = HeaterMode::tuning2_heater_off;
			}
			else
			{
				lastPwm = tuningPwm;
			}
			return;
		}
#endif
		{
			const bool isBedOrChamberHeater = (GetFunction() != HeaterFunction::tool);
			const uint32_t heatingTime = now - timeSetHeating;
			const float extraTimeAllowed = (isBedOrChamberHeater) ? 120.0 : 30.0;
			if (heatingTime > (uint32_t)((GetModel().GetDeadTime() + extraTimeAllowed) * SecondsToMillis) && (temperature - tuningStartTemp.GetMean()) < 3.0)
			{
				reprap.GetPlatform().Message(GenericMessage, "Auto tune cancelled because temperature is not increasing\n");
				break;
			}

			const uint32_t timeoutMinutes = (isBedOrChamberHeater) ? BedOrChamberTuningTargetTemperatureTimeout : ToolHeaterTuningTargetTemperatureTimeout;
			if (heatingTime >= timeoutMinutes * 60 * (uint32_t)SecondsToMillis)
			{
				reprap.GetPlatform().Message(GenericMessage, "Auto tune cancelled because target temperature was not reached\n");
				break;
			}
		}

		if (temperature >= tuningTargetTemp)							// if reached target
		{
			// Move on to next phase
			lastPwm = 0.0;
			SetHeater(0.0);
			peakTemp = afterPeakTemp = temperature;
			lastOffTime = peakTime = afterPeakTime = now;
			tuningVoltage.Clear();
			idleCyclesDone = 0;
			mode = HeaterMode::tuning2_heater_off;
			tuningPhase = TuningPhase::settling;
			ReportTuningUpdate();
		}
		return;

	case HeaterMode::tuning2_heater_off:		// Heater is off, record the peak temperature and time
#if SUPPORT_REMOTE_COMMANDS
		if (CanInterface::InExpansionMode())
		{
			if (temperature >= peakTemp)
			{
				peakTemp = afterPeakTemp = temperature;
				peakTime = afterPeakTime = now;
			}
			else if (temperature < ExpansionMode::tuningLowTemp)
			{
				// Temperature has dropped below the low limit.
				// If we have been doing idle cycles, see whether we can switch to collecting data, and turn the heater on.
				// If we have been collecting data, see if we have enough, and either turn the heater on to start another cycle or finish tuning.

				// Save the data (don't know whether we need it yet)
				ExpansionMode::dHigh = peakTime - lastOffTime;
				ExpansionMode::tOff = now - lastOffTime;
				ExpansionMode::coolingRate = (afterPeakTemp - temperature) * SecondsToMillis/(now - afterPeakTime);
				lastOnTime = peakTime = afterPeakTime = now;
				peakTemp = afterPeakTemp = temperature;
				lastPwm = tuningPwm;						// turn on heater at specified power
				mode = HeaterMode::tuning3_heater_on;
			}
			else if (afterPeakTime == peakTime && ExpansionMode::tuningHighTemp - temperature >= ExpansionMode::tuningPeakTempDrop)
			{
				afterPeakTime = now;
				afterPeakTemp = temperature;
			}
			return;
		}
#endif
		if (temperature >= peakTemp)
		{
			peakTemp = afterPeakTemp = temperature;
			peakTime = afterPeakTime = now;
		}
		else if (temperature < tuningTargetTemp - tuningHysteresis)
		{
			// Temperature has dropped below the low limit.
			// If we have been doing idle cycles, see whether we can switch to collecting data, and turn the heater on.
			// If we have been collecting data, see if we have enough, and either turn the heater on to start another cycle or finish tuning.

			const float currentCoolingRate = (afterPeakTemp - temperature) * SecondsToMillis/(now - afterPeakTime);
			if (tuningPhase == TuningPhase::measuring_with_fan_on && cyclesToSkip != 0)
			{
				--cyclesToSkip;
			}
			else
			{
				// Save the data (don't know whether we need it yet)
				dHigh.Add((float)(peakTime - lastOffTime));
				tOff.Add((float)(now - lastOffTime));
				coolingRateAcc.Add(currentCoolingRate);
			}

			// Decide whether to finish this phase
			if (tuningPhase == TuningPhase::settling)				// if we are doing idle cycles
			{
				// To allow for heat reservoirs, we do idle cycles until the cooling rate decreases by no more than a certain amount in a single cycle
				if (idleCyclesDone == TuningHeaterMaxIdleCycles || (idleCyclesDone >= TuningHeaterMinIdleCycles && currentCoolingRate >= lastCoolingRate * HeaterSettledCoolingTimeRatio))
				{
					tuningPhase = TuningPhase::measuring;
					ReportTuningUpdate();
				}
				else
				{
					lastCoolingRate = currentCoolingRate;
					ClearCounters();
					++idleCyclesDone;
				}
			}
			else if (coolingRateAcc.GetNumSamples() >= MinTuningHeaterCycles)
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
							break;
						}
						else
						{
							ClearCounters();
#if TUNE_WITH_HALF_FAN
							tuningPhase = TuningPhase::measuring_with_50pc_fan;
							reprap.GetFansManager().SetFansValue(tuningFans, tuningFanPwm * 0.5);	// turn fans on at half PWM
#else
							tuningPhase = TuningPhase::measuring_with_fan_on;
							reprap.GetFansManager().SetFansValue(tuningFans, tuningFanPwm);		// turn fans on
							cyclesToSkip = 2;
#endif
							ReportTuningUpdate();
						}
					}
#if TUNE_WITH_HALF_FAN
					else if (tuningPhase == 4)
					{
						CalculateModel(fanOnParams);
						tuningPhase = 5;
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
						break;
					}
				}
			}
			lastOnTime = peakTime = afterPeakTime = now;
			peakTemp = afterPeakTemp = temperature;
			lastPwm = tuningPwm;						// turn on heater at specified power
			mode = HeaterMode::tuning3_heater_on;
		}
		else if (afterPeakTime == peakTime && tuningTargetTemp - temperature >= TuningPeakTempDrop)
		{
			afterPeakTime = now;
			afterPeakTemp = temperature;
		}
		return;

	case HeaterMode::tuning3_heater_on:	// Heater is turned on, record the lowest temperature and time
#if SUPPORT_REMOTE_COMMANDS
		if (CanInterface::InExpansionMode())
		{
			if (temperature <= peakTemp)
			{
				peakTemp = afterPeakTemp = temperature;
				peakTime = afterPeakTime = now;
			}
			else if (temperature >= ExpansionMode::tuningHighTemp)
			{
				// We have reached the target temperature, so record a data point and turn the heater off
# if HAS_VOLTAGE_MONITOR
				ExpansionMode::tuningVoltage = reprap.GetPlatform().GetCurrentPowerVoltage();	// save this while the heater is on
# else
				ExpansionMode::tuningVoltage = 0.0;
# endif
				ExpansionMode::dLow = peakTime - lastOnTime;
				ExpansionMode::tOn = now - lastOnTime;
				ExpansionMode::heatingRate = (temperature - afterPeakTemp) * SecondsToMillis/(now - afterPeakTime);
				lastOffTime = peakTime = afterPeakTime = now;
				peakTemp = afterPeakTemp = temperature;
				lastPwm = 0.0;										// turn heater off
				mode = HeaterMode::tuning2_heater_off;
				++ExpansionMode::cyclesDone;
				ExpansionMode::tuningCycleComplete = true;
			}
			else if (afterPeakTime == peakTime && temperature - ExpansionMode::tuningLowTemp >= ExpansionMode::tuningPeakTempDrop)
			{
				afterPeakTime = now;
				afterPeakTemp = temperature;
			}
			return;
		}
#endif
#if HAS_VOLTAGE_MONITOR
		tuningVoltage.Add(reprap.GetPlatform().GetCurrentPowerVoltage());
#endif
		if (temperature <= peakTemp)
		{
			peakTemp = afterPeakTemp = temperature;
			peakTime = afterPeakTime = now;
		}
		else if (temperature >= tuningTargetTemp)
		{
			// We have reached the target temperature, so record a data point and turn the heater off
			if (tuningPhase != TuningPhase::measuring_with_fan_on || cyclesToSkip == 0)
			{
				dLow.Add((float)(peakTime - lastOnTime));
				tOn.Add((float)(now - lastOnTime));
				heatingRateAcc.Add((temperature - afterPeakTemp) * SecondsToMillis/(now - afterPeakTime));
			}
			lastOffTime = peakTime = afterPeakTime = now;
			peakTemp = afterPeakTemp = temperature;
			lastPwm = 0.0;								// turn heater off
			mode = HeaterMode::tuning2_heater_off;
		}
		else if (afterPeakTime == peakTime && temperature - tuningTargetTemp >= TuningPeakTempDrop - tuningHysteresis)
		{
			afterPeakTime = now;
			afterPeakTemp = temperature;
		}
		return;

	case HeaterMode::tuning0a_calibrating_heater:
	default:
		// Should not happen, but if it does then quit
		break;
	}

	// If we get here, we have finished
	SwitchOff();										// sets mode and lastPWM, also deletes tuningTempReadings
}

// Calculate the heater model from the accumulated heater parameters
// Suspend the heater, or resume it
void LocalHeater::Suspend(bool sus) noexcept
{
	if (sus)
	{
		if (mode == HeaterMode::stable || mode == HeaterMode::heating || mode == HeaterMode::cooling)
		{
			mode = HeaterMode::suspended;
			SetHeater(0.0);
			lastPwm = 0.0;
		}
	}
	else if (mode == HeaterMode::suspended)
	{
		String<1> dummy;
		(void)SwitchOn(dummy.GetRef());
	}
}

void LocalHeater::RaiseHeaterFault(HeaterFaultType type, const char *_ecv_array format, ...) noexcept
{
	lastPwm = 0.0;
	SetHeater(0.0);
	if (mode != HeaterMode::fault)
	{
		mode = HeaterMode::fault;
		Tool::FlagTemperatureFault(GetHeaterNumber());

		va_list vargs;
		va_start(vargs, format);

#if SUPPORT_REMOTE_COMMANDS
		if (CanInterface::InExpansionMode())
		{
			CanInterface::RaiseEvent(EventType::heater_fault, (uint16_t)type, GetHeaterNumber(), format, vargs);
		}
		else
#endif
		{
			Event::AddEventV(EventType::heater_fault, (uint16_t)type, CanInterface::GetCanAddress(), GetHeaterNumber(), format, vargs);
		}
		va_end(vargs);
	}
}

#if SUPPORT_REMOTE_COMMANDS

// Start or stop running heater tuning cycles
GCodeResult LocalHeater::TuningCommand(const CanMessageHeaterTuningCommand& msg, const StringRef& reply) noexcept
{
	if (msg.on)
	{
		if (lastPwm > 0.0 || GetAveragePWM() > 0.02)
		{
			reply.printf("heater %u must be off and cold before auto tuning it", GetHeaterNumber());
			return GCodeResult::error;
		}

		// We could do some more checks here but the main board should have done all the checks needed already
		if (!msg.calibrate)							// we don't do any heater calibration on main boards so just return completed if asked to calibrate
		{
			ExpansionMode::tuningHighTemp = msg.highTemp;
			ExpansionMode::tuningLowTemp = msg.lowTemp;
			tuningPwm = msg.pwm;
			ExpansionMode::tuningPeakTempDrop = msg.peakTempDrop;
			timeSetHeating = millis();
			ExpansionMode::tuningCycleComplete = false;
			ExpansionMode::cyclesDone = 0;
			mode = HeaterMode::tuning1_heating_up;
		}
	}
	else if (!msg.calibrate)						// we don't do any heater calibration on main boards so just return completed if asked to calibrate
	{
		SwitchOff();
	}
	return GCodeResult::ok;
}

// Update heater feedforward
GCodeResult LocalHeater::ApplyFeedForward(const CanMessageHeaterFeedForwardV1& msg, const StringRef& reply) noexcept
{
	float requiredPwmBoostChange;

	// Calculate the PWM change required due to fan speed change
	if (msg.fanPwmFraction != lastFanPwm)
	{
		const float oldFanPwm = lastFanPwm;
		lastFanPwm = msg.fanPwmFraction;
		requiredPwmBoostChange = GetModel().GetPwmCorrectionForFan(GetTargetTemperature() - ambientTemperature, oldFanPwm, msg.fanPwmFraction) * FanFeedForwardMultiplier;
	}
	else
	{
		requiredPwmBoostChange = 0.0;
	}

	// We need to update iAccumulator atomically and we need the Heat task to see consistency between iAccumulator and allowedExtruderPwmBoost
	TaskCriticalSectionLocker lock;
	if (!msg.fanOnly)
	{
		allowedExtrusionPwmBoost = msg.extrusionPwmBoost;
		if (msg.nonPrintingExtruderMove)
		{
			requiredPwmBoostChange -= lastExtrusionPwmBoost;
			lastExtrusionPwmBoost = 0.0;
		}
		else
		{
			requiredPwmBoostChange += msg.extrusionPwmBoost - lastExtrusionPwmBoost;
			lastExtrusionPwmBoost = msg.extrusionPwmBoost;
			extrusionTemperatureBoost = msg.extrusionTemperatureBoost;
		}
	}

	if (mode == HeaterMode::stable)				// we only apply feedforward when the temperature is stable
	{
		iAccumulator += requiredPwmBoostChange;
	}
	return GCodeResult::ok;
}

// Get a heater tuning cycle report, if we have one. Caller must fill in the heater number.
/*static*/ bool LocalHeater::GetTuningCycleData(CanMessageHeaterTuningReport& msg) noexcept
{
	if (ExpansionMode::tuningCycleComplete)
	{
		msg.cyclesDone = ExpansionMode::cyclesDone;
		msg.dhigh = ExpansionMode::dHigh;
		msg.dlow = ExpansionMode::dLow;
		msg.ton = ExpansionMode::tOn;
		msg.toff = ExpansionMode::tOff;
		msg.heatingRate = ExpansionMode::heatingRate;
		msg.coolingRate = ExpansionMode::coolingRate;
		msg.voltage = ExpansionMode::tuningVoltage;
		ExpansionMode::tuningCycleComplete = false;
		return true;
	}

	return false;
}

// Set and return the default heater model
void LocalHeater::SetDefaultHeaterModel(CanMessageBuffer& buf) noexcept
{
	const CanRequestId rid = buf.msg.setDefaultHeaterModel.requestId;
	const CanAddress src = buf.id.Src();
	switch ((HeaterFunction)buf.msg.setDefaultHeaterModel.heaterFunction)
	{
		default:
		{
			auto msg1 = buf.SetupResponseMessage<CanMessageStandardReply>(rid, CanInterface::GetCanAddress(), src);
			strcpy(msg1->text, "unknown heater function");
			msg1->resultCode = (uint32_t)GCodeResult::error;
		}
		return;

	case HeaterFunction::tool:
		model.SetDefaultModel(DefaultToolHeaterModel);
		break;

	case HeaterFunction::bed:
		model.SetDefaultModel(DefaultBedHeaterModel);
		break;

	case HeaterFunction::chamber:
		model.SetDefaultModel(DefaultChamberHeaterModel);
		break;
	}

	auto msg = buf.SetupResponseMessage<CanMessageHeaterModelReport>(rid, CanInterface::GetCanAddress(), src);
	msg->model = model.GetBasicModel();
	msg->resultCode = (uint32_t)GCodeResult::ok;
}

#endif

// End

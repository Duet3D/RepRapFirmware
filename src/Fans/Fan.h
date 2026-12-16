/*
 * Fan.h
 *
 *  Created on: 29 Jun 2016
 *      Author: David
 */

#ifndef SRC_FAN_H_
#define SRC_FAN_H_

#include <RepRapFirmware.h>
#include <ObjectModel/ObjectModel.h>
#include <Hardware/IoPorts.h>

#if SUPPORT_CAN_EXPANSION
# include <CanMessageFormats.h>
#endif

class GCodeBuffer;

class Fan INHERIT_OBJECT_MODEL
{
public:
	explicit Fan(unsigned int fanNum) noexcept;
	Fan(const Fan& _ecv_from) = delete;

	virtual ~Fan() noexcept override { }
	virtual bool Check(bool checkSensors) noexcept = 0;						// update the fan PWM returning true if it is a thermostatic fan that is on
	virtual GCodeResult SetFanParameters(bool setFreq, PwmFrequency freq, bool setPpr, float ppr, const StringRef& reply) noexcept = 0;
	virtual bool IsEnabled() const noexcept = 0;
	virtual int32_t GetRPM() const noexcept = 0;
	virtual float GetPwm() const noexcept = 0;
	virtual GCodeResult ReportPortDetails(const StringRef& str) const noexcept = 0;
#if SUPPORT_CAN_EXPANSION
	virtual void UpdateFromRemote(CanAddress src, const FanReport& report) noexcept = 0;
#endif
#if SUPPORT_REMOTE_COMMANDS
	virtual bool IsLocal() const noexcept = 0;

	// Set or report the parameters for this fan
	// If errors were discovered while processing parameters, put an appropriate error message in 'reply' and set 'error' to true.
	// If no relevant parameters are found, print the existing ones to 'reply' and return false.
	GCodeResult Configure(const CanMessageFanParameters& msg, const StringRef& reply) noexcept;
#endif

	// Set or report the parameters for this fan
	// If 'mCode' is an M-code used to set parameters (which should only ever be 106 or 107)
	// then search for parameters used to configure the fan. If any are found, perform appropriate actions and return true.
	// If errors were discovered while processing parameters, put an appropriate error message in 'reply' and set 'error' to true.
	// If no relevant parameters are found, print the existing ones to 'reply' and return false.
	bool Configure(unsigned int mcode, size_t fanNum, GCodeBuffer& gb, const StringRef& reply, bool& error) THROWS(GCodeException);

	GCodeResult ConfigureTachoMonitor(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);	// set or report the tacho monitoring parameters (M106.1)
	void CheckTacho() noexcept;										// raise a tacho error event if the fan is running outside its allowed RPM range
	virtual CanAddress GetBoardAddress() const noexcept;			// the address of the board that the fan is connected to

	float GetConfiguredPwm() const noexcept { return val; }			// returns the configured PWM. Actual PWM may be different, e.g. due to blipping or for thermostatic fans.

	GCodeResult SetPwm(float speed, const StringRef& reply) noexcept;
	bool HasMonitoredSensors() const noexcept { return sensorsMonitored.IsNonEmpty(); }
	unsigned int GetNumber() const noexcept { return fanNumber; }
	AutoStringHandle GetName() const noexcept { return name; }

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
	bool WriteSettings(FileStore *f, size_t fanNum) const noexcept;	// save the settings of this fan if it isn't thermostatic
#endif

protected:
	DECLARE_OBJECT_MODEL

	static constexpr uint32_t FanReportTimeout = 2000;		// any reading older than this number of milliseconds is considered unreliable

	virtual GCodeResult Refresh(const StringRef& reply) noexcept = 0;
	virtual bool UpdateFanConfiguration(const StringRef& reply) noexcept = 0;

	unsigned int fanNumber;

	// Variables that control the fan
	float val;												// the value requested in the M106 command
	float minVal;
	float maxVal;
	float triggerTemperatures[2];
	float tachoPulsesPerRev;
	PwmFrequency pwmFreq;
	uint32_t blipTime;										// how long we blip the fan for, in milliseconds
	SensorsBitmap sensorsMonitored;
	AutoStringHandle name;

private:
	static constexpr uint32_t DefaultTachoSpinUpTime = 3000;	// milliseconds
	static constexpr uint32_t TachoErrorConfirmTime = 1000;		// how long the RPM must stay out of range before it is an error, in milliseconds

	bool IsTachoMonitored() const noexcept { return tachoMinRpm != 0 || tachoMaxRpm != 0; }

	// Variables that control tacho monitoring
	uint32_t tachoMinRpm;									// the lowest RPM allowed while the fan is running
	uint32_t tachoMaxRpm;									// the highest RPM allowed, or 0 if there is no upper limit
	uint32_t tachoSpinUpTime;								// how long the fan is given to get into the allowed range after it is turned on, in milliseconds
	uint32_t whenTurnedOn;
	uint32_t whenOutOfRange;								// when the current excursion started
	bool wasRunning;
	bool outOfRange;
	bool tachoErrorRaised;									// true if the current excursion has been reported already
};

#endif /* SRC_FAN_H_ */

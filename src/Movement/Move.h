/*
 * Move.h
 *
 *  Created on: 7 Dec 2014
 *      Author: David
 */

#ifndef MOVE_H_
#define MOVE_H_

#include <RepRapFirmware.h>
#include "MoveTiming.h"
#include "AxisShaper.h"
#include "ExtruderShaper.h"
#include "DDARing.h"
#include "DDA.h"								// needed because of our inline functions
#include "BedProbing/RandomProbePointSet.h"
#include "BedProbing/Grid.h"
#include "Kinematics/Kinematics.h"
#include "MoveSegment.h"
#include "DriveMovement.h"
#include "StepTimer.h"
#include <GCodes/RestorePoint.h>
#include <Math/Deviation.h>
#include <Hardware/IoPorts.h>
#include <Endstops/EndstopDefs.h>

#if SUPPORT_PHASE_STEPPING || SUPPORT_CAN_EXPANSION
#include <Movement/PhaseStep.h>
#endif

#if SUPPORT_REMOTE_COMMANDS
# include <CanMessageFormats.h>
class CanMessageBuffer;
#endif

constexpr bool DirectionForwards = true;
constexpr bool DirectionBackwards = !DirectionForwards;

// Define the number of DDAs and DMs.
// A DDA represents a move in the queue.
// Each DDA needs one DM per drive that it moves, but only when it has been prepared and frozen

#if SAME70

constexpr unsigned int InitialDdaRingLength = 60;
constexpr unsigned int AuxDdaRingLength = 5;
const unsigned int InitialNumDms = (InitialDdaRingLength/2 * 4) + AuxDdaRingLength;

#elif SAM4E || SAM4S || SAME5x

constexpr unsigned int InitialDdaRingLength = 40;
constexpr unsigned int AuxDdaRingLength = 3;
const unsigned int InitialNumDms = (InitialDdaRingLength/2 * 4) + AuxDdaRingLength;

#else

// We are more memory-constrained on the SAM3X and LPC
const unsigned int DdaRingLength = 20;
const unsigned int NumDms = 20 * 5;												// suitable for e.g. a delta + 2-input hot end

#endif

template<class T> class CanMessageMultipleDrivesRequest;
class CanMessageRevertPosition;

struct AxisDriversConfig
{
	AxisDriversConfig() noexcept { numDrivers = 0; }
	LocalDriversBitmap GetLocalDriversBitmap() const noexcept;

	uint8_t numDrivers;								// Number of drivers assigned to each axis
	DriverId driverNumbers[MaxDriversPerAxis];		// The driver numbers assigned - only the first numDrivers are meaningful
};

// A note rotational axes
// The only type of rotational axis supported by the NIST standard is one that behaves as follows (see NIST 2.1.2.2):
//
/* The rotational axes are measured in degrees as wrapped linear axes in which the direction of
positive rotation is counterclockwise when viewed from the positive end of the corresponding X,
Y, or Z-axis. By “wrapped linear axis,” we mean one on which the angular position increases
without limit (goes towards plus infinity) as the axis turns counterclockwise and deceases without
limit (goes towards minus infinity) as the axis turns clockwise. Wrapped linear axes are used
regardless of whether or not there is a mechanical limit on rotation.*/
//
// The above definition means that rotational axes behave exactly the same as linear axes EXCEPT in how
// the feedrate in a movement command is interpreted. See NIST 2.1.2.5. Therefore we need to distinguish
// between NIST-style (i.e. non-wrapping) rotational axes only for the purpose of feedrate interpretation.
//
// NIST defines axes XYZ and linear and ABC as rotational. RRF defines XYZ as linear, but additional axes
// may be created as either linear or rotational, with ABCD defaulting to rotational if not specified.

// RRF 3.7.1 and earlier support only linear axes and NIST-style rotational axes. However, it allows
// the user to define separately whether an axis is considered rotational, and whether feedrate interpretation
// should treat it as linear or rotational. This distinction was redundant because NIST-style rotational axes
// behave the same as linear axes except with regard to feedrate interpretation.
//
// RRF 3.7.2 and later support wrapped rotational axes. These are axes in which the positions are reported
// modulo 360 degrees. For such axes, it further allows a choice in how G0/G1 moves with absolute move
// coordinates are interpreted with regard to the move direction. One option is to take the shortest path
// to the required position. The other option is to take the sign of the required end position as indicating
// the direction of movement. In both cases, after movement the end position will be taken modulo 360 degrees
// to give the reported endpoint and the starting position of the following move.
//
// The number of microsteps per complete rotation may not be an integer, therefore we cannot perform the
// module 360 degree wrapping at the microstep level. Nevertheless we need to wrap the number of microsteps
// at some point so that we can exceed 2^31 microsteps in either direction, and to prevent the conversion of
// microstep position to angle losing precision if we calculate it using single precision maths.

// Type of an axis. The values must correspond to values of the R parameter in the M584 command.
enum class AxisType : uint8_t
{
	linear = 0,										// standard linear axis
	rotationalNoWrap,								// NIST-style rotational axis
	rotationalWrappedShortestPath,					// wrapping rotational axis, shortest path taken
	rotationalWrappedSignedPath,					// wrapping rotational axis, sign of endpoint determines direction taken
	undefined										// this one must be last - used as a limit+1 on the value and to indicate that a default axis type must be used
};

#if SUPPORT_NONLINEAR_EXTRUSION

struct NonlinearExtrusion
{
	float A;
	float B;
	float limit;
};

#endif

// This is the master movement class.  It controls all movement in the machine.
class Move final INHERIT_OBJECT_MODEL
{
public:
	// Enumeration to describe the status of a drive
	NamedEnum(DriverStatus, uint8_t, disabled, idle, enabled);

	Move() noexcept;
	void Init() noexcept;													// Start me up
	void Exit() noexcept;													// Shut down

	[[noreturn]] void MoveLoop() noexcept;									// Main loop called by the Move task

	// Drivers configuration
	size_t GetNumActualDirectDrivers() const noexcept;

	void SetDriversDirection(size_t axisOrExtruder, bool direction) noexcept;
	void SetDirectionValue(size_t driver, bool dVal) noexcept;				// this is for local drivers only
	bool GetDirectionValue(size_t driver) const noexcept;					// this version is for local drivers only
	bool GetDirectionValue(DriverId did) const noexcept;					// this version is for local or remote drivers

	void SetOneDriverAbsoluteDirection(size_t driver, bool dVal) noexcept;
	void SetEnableValue(size_t driver, int8_t eVal) noexcept;
	int8_t GetEnableValue(size_t driver) const noexcept;
	void EnableDrivers(size_t axisOrExtruder, bool unconditional) noexcept;
	void EnableOneLocalDriver(size_t driver, float requiredCurrent) noexcept;
	void DisableAllDrivers() noexcept;
	void DisableDrivers(size_t axisOrExtruder) noexcept;
	void DisableOneLocalDriver(size_t driver) noexcept;
	void EmergencyDisableDrivers() noexcept;
	void SetDriversIdle() noexcept;

	GCodeResult ConfigureLocalDriver(GCodeBuffer& gb, const StringRef& reply, uint8_t drive) THROWS(GCodeException);	// Deal with M569 for one local driver
	GCodeResult ConfigureLocalDriverBasicParameters(GCodeBuffer& gb, const StringRef& reply, uint8_t drive) THROWS(GCodeException)
		pre(drive < GetNumActualDirectDrivers());														// Deal with M569.0 for one local driver
	GCodeResult ConfigureDriverBrakePort(GCodeBuffer& gb, const StringRef& reply, size_t driver) THROWS(GCodeException)
		pre(driver < GetNumActualDirectDrivers());
	GCodeResult SetMotorCurrent(size_t axisOrExtruder, float currentOrPercent, int code, const StringRef& reply) noexcept;

	int GetMotorCurrent(size_t axisOrExtruder, int code) const noexcept;
	void SetIdleCurrentFactor(float f) noexcept;
	float GetIdleCurrentFactor() const noexcept { return idleCurrentFactor; }
	uint32_t GetIdleTimeout() const noexcept { return idleTimeout; }
	bool SetDriverMicrostepping(size_t driver, unsigned int microsteps, bool interpolate) noexcept;
	bool SetDriversMicrostepping(size_t axisOrExtruder, unsigned int microsteps, bool interpolate, const StringRef& reply) noexcept;
	void SetDriverStepTiming(size_t driver, const float microseconds[4]) noexcept;
	bool GetDriverStepTiming(size_t driver, float microseconds[4]) const noexcept;

#if HAS_SMART_DRIVERS
	void SetNumSmartDrivers(size_t p_numSmartDrivers) noexcept { numSmartDrivers = p_numSmartDrivers; }
	unsigned int GetNumSmartDrivers() const noexcept { return numSmartDrivers; }
	static void SpinSmartDrivers(bool driversPowered) noexcept;
	static StandardDriverStatus GetSmartDriverStatus(size_t driver, bool accumulated, bool clearAccumulated) noexcept;
	float GetTmcDriversTemperature(unsigned int boardNumber) const noexcept;
	void DriversJustPoweredUp() noexcept;
	void TurnSmartDriversOff() noexcept;
#endif

#ifdef DUET3_MB6XD
	void GetActualDriverTimings(float timings[4]) noexcept;
#endif

	float NormalAcceleration(size_t axisOrExtruder) const noexcept;
	float Acceleration(size_t axisOrExtruder, bool reduced) const noexcept;
	const float *_ecv_array Accelerations(bool reduced) const noexcept { return (reduced) ? reducedAccelerations : normalAccelerations; }
	void SetAcceleration(size_t axisOrExtruder, float value, bool reduced) noexcept;
#if SUPPORT_3RD_ORDER
	const float *_ecv_array Jerks() const noexcept { return jerks; }
	void SetAccelerationTime(float value) noexcept;
	float AccelerationTime() const noexcept { return accelerationTime; }
	void UpdateSCurveFlagAndJerk() noexcept;
	bool IsUsingSCurve() const noexcept { return usingSCurve; }
# if SUPPORT_CAN_EXPANSION
	bool AnyDriveHasRemoteDriver() const noexcept;
# endif
#endif

	float MaxFeedrate(size_t axisOrExtruder) const noexcept;
	const float *_ecv_array MaxFeedrates() const noexcept { return maxFeedrates; }
	void SetMaxFeedrate(size_t axisOrExtruder, float value) noexcept;
	float MinMovementSpeed() const noexcept { return minimumMovementSpeed; }
	void SetMinMovementSpeed(float value) noexcept;
	float GetPrintingInstantDv(size_t axis) const noexcept;
	float GetMaxInstantDv(size_t axis) const noexcept;
	void SetInstantDv(size_t axis, float value, bool includingMax) noexcept;
	float AxisMaximum(size_t axis) const noexcept;
	void SetAxisMaximum(size_t axis, float value, bool byProbing) noexcept;
	float AxisMinimum(size_t axis) const noexcept;
	void SetAxisMinimum(size_t axis, float value, bool byProbing) noexcept;
	float AxisTotalLength(size_t axis) const noexcept;

	int32_t GetEndstopPositionSteps(size_t drive, bool highEnd) noexcept;

	GCodeResult ConfigureBacklashCompensation(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);	// process M425
	void UpdateBacklashSteps() noexcept;
	int32_t ApplyBacklashCompensation(size_t drive, int32_t delta) noexcept
		pre(drive < MaxAxes);
	uint32_t GetBacklashCorrectionDistanceFactor() const noexcept { return backlashCorrectionDistanceFactor; }
	int32_t GetCurrentBacklashSteps(size_t drive) const noexcept { return (drive < MaxAxes) ? currentBacklashSteps[drive] : 0; }

	inline AxesBitmap GetNistLinearAxes() const noexcept { return nistLinearAxes; }
	inline AxesBitmap GetNistRotationalAxes() const noexcept { return nistRotationalAxes; }
	inline bool IsAxisNistLinear(size_t axis) const noexcept { return nistLinearAxes.IsBitSet(axis); }
	inline bool IsAxisWrapping(size_t axis) const noexcept { return wrappingAxes.IsBitSet(axis); }
	inline bool IsAxisSignedPath(size_t axis) const noexcept { return signedPathAxes.IsBitSet(axis); }
	inline bool IsAxisNistRotational(size_t axis) const noexcept { return nistRotationalAxes.IsBitSet(axis); }

#if HAS_STALL_DETECT || SUPPORT_CAN_EXPANSION
	GCodeResult ConfigureStallDetection(GCodeBuffer& gb, const StringRef& reply, OutputBuffer *_ecv_null & buf) THROWS(GCodeException);
#endif

	void SetAxisType(size_t axis, AxisType axisType, bool isNistRotational) noexcept;

	const AxisDriversConfig& GetAxisDriversConfig(size_t axis) const noexcept
		pre(axis < MaxAxes)
		{ return axisDrivers[axis]; }
	void SetAxisDriversConfig(size_t axis, size_t numValues, const DriverId driverNumbers[]) noexcept
		pre(axis < MaxAxes);
	DriverId GetExtruderDriver(size_t extruder) const noexcept
		pre(extruder < MaxExtruders)
		{ return extruderDrivers[extruder]; }
	void SetExtruderDriver(size_t extruder, DriverId driver) noexcept
		pre(extruder < MaxExtruders);

#ifdef DUET3_MB6XD		// the first element has a special meaning when we use a TC to generate the steps
	uint32_t GetSlowDriverStepPeriodClocks() { return stepPulseMinimumPeriodClocks; }
	uint32_t GetSlowDriverDirHoldClocksFromLeadingEdge() { return directionHoldClocksFromLeadingEdge; }
	uint32_t GetSlowDriverDirSetupClocks() const noexcept { return directionSetupClocks; }
#else
	uint32_t GetSlowDriverStepHighClocks() const noexcept { return slowDriverStepTimingClocks[0]; }
	uint32_t GetSlowDriverStepLowClocks() const noexcept { return slowDriverStepTimingClocks[1]; }
	uint32_t GetSlowDriverDirHoldClocksFromTrailingEdge() const noexcept { return slowDriverStepTimingClocks[3]; }
	uint32_t GetSlowDriverDirSetupClocks() const noexcept { return slowDriverStepTimingClocks[2]; }
#endif

	void PollOneDriver(size_t driver) noexcept pre(driver < NumDirectDrivers);

#if VARIABLE_NUM_DRIVERS
	void AdjustNumDrivers(size_t numDriversNotAvailable) noexcept;
#endif

#ifdef DUET3_MB6XD
	bool HasDriverError(size_t driver) const noexcept;
#endif

#if SUPPORT_NONLINEAR_EXTRUSION
	const NonlinearExtrusion& GetExtrusionCoefficients(size_t extruder) const noexcept pre(extruder < MaxExtruders) { return nonlinearExtrusion[extruder]; }
#endif

	float DriveStepsPerMm(size_t axisOrExtruder) const noexcept pre(axisOrExtruder < MaxAxesPlusExtruders) { return driveStepsPerMm[axisOrExtruder]; }
	float SetDriveStepsPerMm(size_t axisOrExtruder, float value, uint32_t requestedMicrostepping) noexcept pre(axisOrExtruder < MaxAxesPlusExtruders);

	bool SetMicrostepping(size_t drive, unsigned int microsteps, bool mode, const StringRef& reply) noexcept pre(drive < MaxAxesPlusExtruders);
	unsigned int GetMicrostepping(size_t drive, bool& interpolation) const noexcept pre(drive < MaxAxesPlusExtruders);
	unsigned int GetMicrostepping(size_t drive) const noexcept pre(drive < MaxAxesPlusExtruders) { return microstepping[drive] & 0x7FFF; }
	bool GetMicrostepInterpolation(size_t drive) const noexcept pre(drive < MaxAxesPlusExtruders) { return (microstepping[drive] & 0x8000) != 0; }
	uint16_t GetRawMicrostepping(size_t drive) const noexcept pre(drive < MaxAxesPlusExtruders) { return microstepping[drive]; }

#if SUPPORT_CAN_EXPANSION
	GCodeResult UpdateRemoteStepsPerMmAndMicrostepping(AxesBitmap axesAndExtruders, const StringRef& reply) noexcept;
#endif

	// Various functions called from GCodes module
	MovementSystemNumber GetMsNumber(const DDARing& ring) const noexcept { return (MovementSystemNumber)(&ring - rings); }	// Get the number of the movement system that owns this ring
	void GetCurrentMachinePosition(float m[MaxAxes], MovementSystemNumber msNumber) const noexcept // Get the current position in untransformed coords
		pre(msNumber < NumMovementSystems);
	void GetLastEndpoints(MovementSystemNumber msNumber, LogicalDrivesBitmap logicalDrives, int32_t returnedEndpoints[MaxAxesPlusExtruders]) const noexcept
		pre(msNumber < NumMovementSystems);
	int32_t GetLastEndpoint(MovementSystemNumber msNumber, size_t drive) const noexcept
		pre(msNumber < NumMovementSystems; drive < MaxAxesPlusExtruders);
	void SetLastEndpoints(MovementSystemNumber msNumber, LogicalDrivesBitmap logicalDrives, const int32_t *_ecv_array ep) noexcept
		pre(msNumber < NumMovementSystems);									// Set the current position to be this without transforming them first
	void ChangeEndpointsAfterHoming(MovementSystemNumber msNumber, LogicalDrivesBitmap drives, const int32_t endpoints[MaxAxes]) noexcept
		pre(msNumber < NumMovementSystems);									// Set the current position to be this without transforming them first
	void ChangeSingleEndpointAfterHoming(MovementSystemNumber msNumber, size_t drive, int32_t ep) noexcept
		pre(msNumber < NumMovementSystems);									// Set the current position to be this without transforming them first

	void UpdateStartCoordinates(MovementSystemNumber msNumber, const float *_ecv_array coords) noexcept
		pre(msNumber < NumMovementSystems)
		{ rings[msNumber].UpdateStartCoordinates(coords); }

	void GetCurrentUserPosition(float m[MaxAxes], MovementSystemNumber msNumber, bool doBedCompensation, const Tool *tool) const noexcept;
																			// Return the position (after all queued moves have been executed) in transformed coords
	int32_t GetLiveMotorPosition(size_t driver) const noexcept pre(driver < MaxAxesPlusExtruders);
	void SetMotorPosition(size_t drive, int32_t pos, bool clearBacklash) noexcept pre(drive < MaxAxesPlusExtruders);
	void SetMotorPositions(LogicalDrivesBitmap drives, const int32_t *_ecv_array positions, bool clearBacklash) noexcept;

	void MoveAvailable() noexcept;											// Called from GCodes to tell the Move task that a move is available
	bool WaitingForAllMovesFinished(MovementSystemNumber msNumber
#if SUPPORT_ASYNC_MOVES
									, LogicalDrivesBitmap logicalDrivesOwned
#endif
								   ) noexcept
		pre(msNumber < rings.upb);											// Tell the lookahead ring we are waiting for it to empty and return true if it is
	void DoLookAhead() noexcept SPEED_CRITICAL;								// Run the look-ahead procedure
	void ResetExtruderPositions() noexcept;									// Resets the extrusion amounts of the live coordinates
	void SetXYBedProbePoint(size_t index, float x, float y) noexcept;		// Record the X and Y coordinates of a probe point
	void SetZBedProbePoint(size_t index, float z, bool wasXyCorrected, bool wasError) noexcept;			// Record the Z coordinate of a probe point
	float GetProbeCoordinates(int count, float& x, float& y, bool wantNozzlePosition) const noexcept;	// Get pre-recorded probe coordinates
	GCodeResult FinishedBedProbing(MovementState& ms, int sParam, const StringRef& reply) noexcept;		// Calibrate or set the bed equation after probing
	void SetAxisCompensation(unsigned int axis, float tangent) noexcept;	// Set an axis-pair compensation angle
	float AxisCompensation(unsigned int axis) const noexcept;				// The tangent value
	bool IsXYCompensated() const;											// Check if XY axis compensation applies to the X or Y axis
	void SetXYCompensation(bool xyCompensation);							// Define whether XY compensation applies to X (default) or to Y
	void SetIdentityTransform() noexcept;									// Cancel the bed equation; does not reset axis angle compensation
	void AxisAndBedTransform(float move[], const Tool *_ecv_null tool, bool useBedCompensation) const noexcept;
																			// Take a position and apply the bed and the axis-angle compensations
	void InverseAxisAndBedTransform(float move[], const Tool *_ecv_null tool) const noexcept;
																			// Go from a transformed point back to user coordinates
	void SetZeroHeightError(const float coords[MaxAxes], const ZProbe *zp) noexcept;	// Set zero height error at these bed coordinates
	float GetTaperHeight() const noexcept { return (useTaper) ? taperHeight : 0.0; }
	void SetTaperHeight(float h) noexcept;
	bool UseMesh(bool b) noexcept;											// Try to enable mesh bed compensation and report the final state
	bool IsUsingMesh() const noexcept { return usingMesh; }					// Return true if we are using mesh compensation
	unsigned int GetNumProbedProbePoints() const noexcept;					// Return the number of actually probed probe points
	void SetLatestCalibrationDeviation(const Deviation& d, uint8_t numFactors) noexcept;
	void SetInitialCalibrationDeviation(const Deviation& d) noexcept;
	void SetLatestMeshDeviation(const Deviation& d) noexcept;

	float PushBabyStepping(MovementSystemNumber msNumber, size_t axis, float amount) noexcept;						// Try to push some babystepping through the lookahead queue

	GCodeResult ConfigureMovementQueue(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);				// process M595
	GCodeResult ConfigurePressureAdvance(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);			// process M572
	GCodeResult ConfigureAxisLimits(GCodeBuffer& gb, const StringRef& reply, const char *_ecv_array axisLetters, size_t numTotalAxes, bool inM501) THROWS(GCodeException);	// process M208
	GCodeResult ConfigureNonlinearExtrusion(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);		// process M592

	ExtruderShaper& GetExtruderShaperForExtruder(size_t extruder) noexcept;
	const ExtruderShaper& GetExtruderShaperForExtruder(size_t extruder) const noexcept;
	void ClearExtruderMovementPending(size_t extruder) noexcept;
	float GetPressureAdvanceK0ClocksForLogicalDrive(size_t drive) const noexcept;

#if SUPPORT_REMOTE_COMMANDS
	GCodeResult EutSetMotorCurrents(const CanMessageMultipleDrivesRequest<float>& msg, size_t dataLength, const StringRef& reply) noexcept;
	GCodeResult EutSetStepsPerMmAndMicrostepping(const CanMessageMultipleDrivesRequest<StepsPerUnitAndMicrostepping>& msg, size_t dataLength, const StringRef& reply) noexcept;
	GCodeResult EutHandleSetDriverStates(const CanMessageMultipleDrivesRequest<DriverStateControl>& msg, size_t dataLength, const StringRef& reply) noexcept;
	GCodeResult EutProcessM569(const CanMessageGeneric& msg, const StringRef& reply) noexcept;
	GCodeResult EutProcessM569Point2(const CanMessageGeneric& msg, const StringRef& reply) noexcept;
	GCodeResult EutProcessM569Point7(const CanMessageGeneric& msg, const StringRef& reply) noexcept;
	GCodeResult EutProcessM915(const CanMessageGeneric& msg, const StringRef& reply) noexcept;
	void SendDriversStatus(CanMessageBuffer& buf) noexcept;

	void AddMoveFromRemote(const CanMessageMovementLinearShaped& msg) noexcept;				// add a move to the movement queue when we are in expansion board mode
	void StopDriversFromRemote(uint16_t whichDrives) noexcept;
	void RevertPosition(const CanMessageRevertPosition& msg) noexcept;

	GCodeResult EutSetStandstillCurrentFactor(const CanMessageMultipleDrivesRequest<float>& msg, size_t dataLength, const StringRef& reply) noexcept;
# if SUPPORT_PHASE_STEPPING
	GCodeResult EutProcessM970(const CanMessageGeneric& msg, const StringRef& reply) noexcept;
	GCodeResult EutProcessM970Point3(const CanMessageGeneric& msg, const StringRef& reply) noexcept;
# endif
	GCodeResult EutSetRemotePressureAdvanceV1(const CanMessageMultipleDrivesRequest<float>& msg, size_t dataLength, const StringRef& reply) noexcept;
	GCodeResult EutSetRemotePressureAdvanceV2(const CanMessageMultipleDrivesRequest<ShortPressureAdvanceParameters>& msg, size_t dataLength, const StringRef& reply) noexcept;
	GCodeResult EutSetInputShaping(const CanMessageSetInputShapingV1& msg, size_t dataLength, const StringRef& reply) noexcept
	{
		return axisShaper.EutSetInputShaping(msg, dataLength, reply);
	}

	// Stall endstops
	GCodeResult SetStallEndstopReporting(const CanMessageEnableStallEndstop& msg, const StringRef& reply) noexcept;
	void SwitchToExpansionMode() noexcept { inExpansionMode = true; }						// we could consider terminating the Move task too
#endif

	AxisShaper& GetAxisShaper() noexcept { return axisShaper; }

	// Functions called by DDA::Prepare to generate segments for executing DDAs
	void AddLinearSegments(size_t logicalDrive, uint32_t startTime, const PrepParams& params, motioncalc_t steps, MovementFlags moveFlags) noexcept;

	bool AreDrivesStopped(LogicalDrivesBitmap drives) const noexcept;						// return true if none of the drives passed has any movement pending

	void Diagnostics(unsigned int part, const StringRef& reply) noexcept;					// Report useful stuff

	// Kinematics and related functions
	Kinematics &_ecv_from GetKinematics() const noexcept { return *kinematics; }
	bool SetKinematics(const char *_ecv_array _ecv_null name, int legacyType) noexcept;		// Set kinematics, return true if successful
	MovementError CartesianToMotorSteps(const float machinePos[MaxAxes], int32_t motorPos[MaxAxes], bool isCoordinated) const noexcept;
																							// Convert Cartesian coordinates to motor coordinates, return true if successful
	void MotorStepsToCartesian(const int32_t motorPos[], size_t numVisibleAxes, size_t numTotalAxes, float machinePos[]) const noexcept;
																							// Convert motor coordinates to machine coordinates
	const char *_ecv_array GetGeometryString() const noexcept { return kinematics->GetName(); }
	bool IsAccessibleProbePoint(float axesCoords[MaxAxes], AxesBitmap axes) const noexcept;

	bool IsRawMotorMove(uint8_t moveType) const noexcept;									// Return true if this is a raw motor move

	float IdleTimeout() const noexcept;														// Returns the idle timeout in seconds
	void SetIdleTimeout(float timeout) noexcept;											// Set the idle timeout in seconds

	void Simulate(SimulationMode simMode) noexcept;											// Enter or leave simulation mode
	float GetSimulationTime() const noexcept { return rings[0].GetSimulationTime(); }		// Get the accumulated simulation time

	bool PausePrint(MovementState& ms) noexcept;											// Pause the print as soon as we can, returning true if we were able to
#if HAS_VOLTAGE_MONITOR || HAS_STALL_DETECT
	bool LowPowerOrStallPause(MovementState& ms) noexcept;									// Pause the print immediately, returning true if we were able to
	bool CancelStepping(DDA *abandonedMove) noexcept;										// Stop generating steps, returning true if a remote driver was told to stop
#endif
	void FeedHold() noexcept;																// Stop all rings as soon as we can and keep their queued moves for ReleaseFeedHold
	void ReleaseFeedHold() noexcept;														// Carry on with the moves kept back by FeedHold, returning to the held position first if we jogged away from it
	bool IsFeedHoldActive() const noexcept { return rings[0].IsHeld(); }					// all rings are held and released together
	bool IsReturningToHeldPosition() const noexcept;										// Is any ring still on its way back to where the last feed hold stopped it?
	void GetHeldPosition(const MovementState& ms, float coords[MaxAxes]) const noexcept;	// Where the feed hold stopped this motion system, in machine coordinates
	bool CanJogWhileHeld(const MovementState& ms) const noexcept { return rings[ms.GetNumber()].CanAddHoldJog(); }	// Is there room in the held ring for a jog?
	void StopMoves(MovementState& ms, float stopCoords[MaxAxes]) noexcept;					// Stop as soon as we can and discard the queued moves of this motion system, ending any feed hold, returning where it will stop

	static constexpr size_t NumStuckDiagnosticWords = 5;									// how many words GetStuckDiagnostics writes
	void GetStuckDiagnostics(uint32_t *_ecv_array words) const noexcept;					// collect the movement state that explains a stuck task

	bool NoLiveMovement(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].IsIdle(); }		// Is a move running, or are there any queued?

	uint32_t GetScheduledMoves(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetScheduledMoves(); }	// How many moves have been scheduled?
	uint32_t GetCompletedMoves(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetCompletedMoves(); }	// How many moves have been completed?
	void ResetMoveCounters(size_t msNumber) noexcept pre(msNumber < NumMovementSystems) { rings[msNumber].ResetMoveCounters(); }
	void UpdateExtrusionPendingLimits(float extrusionPending) noexcept;

	HeightMap& AccessHeightMap() noexcept { return heightMap; }								// Access the bed probing grid
	const GridDefinition& GetGrid() const noexcept { return heightMap.GetGrid(); }			// Get the grid definition

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
	bool LoadHeightMapFromFile(FileStore *f, const char *_ecv_array fname, const StringRef& r) noexcept;	// Load the height map from a file returning true if an error occurred
	bool SaveHeightMapToFile(FileStore *f, const char *_ecv_array fname) noexcept;							// Save the height map to a file returning true if an error occurred
# if SUPPORT_PROBE_POINTS_FILE
	bool LoadProbePointsFromFile(FileStore *f, const char *_ecv_array fname, const StringRef& r) noexcept;	// Load the probe points map from a file returning true if an error occurred
	void ClearProbePointsInvalid() noexcept;
# endif
#endif

	const RandomProbePointSet& GetProbePoints() const noexcept { return probePoints; }		// Return the probe point set constructed from G30 commands

	float GetTopSpeedMmPerSec(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetTopSpeedMmPerSec(); }
	float GetRequestedSpeedMmPerSec(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetRequestedSpeedMmPerSec(); }
	float GetAccelerationMmPerSecSquared(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetAccelerationMmPerSecSquared(); }	// Get the (peak) acceleration for reporting in the object model
	float GetDecelerationMmPerSecSquared(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetDecelerationMmPerSecSquared(); }	// Get the (peak) deceleration for reporting in the object model
	float GetCurrentMoveDistance(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetCurrentMoveDistance(); }
	float GetCurrentMoveDuration(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetCurrentMoveDuration(); }
	FilePosition GetCurrentMoveFilePosition(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetCurrentMoveFilePosition(); }		// Get the file position of the move being executed, or noFilePosition if there is none
	float GetTotalExtrusionRate(size_t msNumber) const noexcept pre(msNumber < NumMovementSystems) { return rings[msNumber].GetTotalExtrusionRate(); }

	void UpdateLiveMachineCoordinates(float coords[MaxAxesPlusExtruders], const Tool *_ecv_null tool) const noexcept;		// Force an update of the live machine coordinates, extruders included

	void AdjustLeadscrews(const floatc_t corrections[]) noexcept;							// Called by some Kinematics classes to adjust the leadscrews

	// Filament monitor support
	int32_t GetAccumulatedExtrusion(size_t logicalDrive, bool& isPrinting) noexcept;		// Return and reset the accumulated commanded extrusion amount
	uint32_t ExtruderPrintingSince(size_t logicalDrive) const noexcept;						// When we started doing normal moves after the most recent extruder-only move

	void ChangeExtrusionFactor(size_t msNumber, unsigned int extruder, float multiplier) noexcept	// fast extrusion factor change
		pre(msNumber < NumMovementSystems);

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
	bool WriteResumeSettings(FileStore *f) const noexcept;									// Write settings for resuming the print
	bool WriteMoveParameters(FileStore *f) const noexcept;
#endif

	unsigned int GetJerkPolicy() const noexcept { return jerkPolicy; }
	void SetJerkPolicy(unsigned int jp) noexcept { jerkPolicy = jp; }

#if SUPPORT_SCANNING_PROBES
	void PrepareScanningProbeDataCollection(const DDA& dda, const PrepParams& params) noexcept;
	void ScanningProbeTimerCallback() noexcept;
#endif

#if HAS_SMART_DRIVERS
	uint32_t GetStepInterval(size_t drive, uint32_t microstepShift) const noexcept;				// Get the current step interval for this axis or extruder
#endif

#if SUPPORT_CLOSED_LOOP
	bool EnableIfIdle(size_t driver) noexcept;													// if the driver is idle, enable it; return true if driver enabled on return
	void InvertCurrentMotorSteps(size_t driver) noexcept;
#endif

#if SUPPORT_PHASE_STEPPING || SUPPORT_CAN_EXPANSION
	GCodeResult ConfigurePhaseStepping(size_t axisOrExtruder, float value, PhaseStepConfig config, const StringRef& reply) noexcept;	// configure Ka & Kv parameters for phase stepping
	PhaseStepParams GetPhaseStepParams(size_t axisOrExtruder) const noexcept;
	bool SetStepMode(size_t axisOrExtruder, StepMode mode, const StringRef& reply) noexcept;
	StepMode GetStepMode(size_t axisOrExtruder) const noexcept;
#endif
#if SUPPORT_PHASE_STEPPING
	bool UpdateCurrentMotion(size_t driver, uint32_t when, MotionParameters& mParams) noexcept;	// get the net full steps taken, including in the current move so far, also speed and acceleration; return true if moving
	void PrepareLeadscrewAdjustmentDM(size_t localDriver) noexcept;							// set up the DM that adjusts a leadscrew so that it executes the same way as the Z axis
	void ResetPhaseStepMonitoringVariables() noexcept;

	bool PhaseStepControlLoop() noexcept;					// update the coil currents of the phase stepping drivers, returning true if any of them is moving fast enough to need the higher SPI cadence
#endif

	void Interrupt() noexcept;

#if SUPPORT_CAN_EXPANSION
	void OnEndstopOrZProbeStatesChanged() noexcept;
	bool CheckEndstops(bool executingMove) noexcept;
#else
	void CheckEndstops(bool executingMove) noexcept;
#endif

	MovementError MotorMovementToSteps(size_t drive, float coord, int32_t& whereToStore) const noexcept;	// Convert a single motor position to number of steps
	float MotorStepsToMovement(size_t drive, int32_t endpoint) const noexcept;				// Convert number of motor steps to motor position

	void DeactivateDM(DriveMovement *dmToRemove) noexcept;									// remove a DM from the active list

#if HAS_STALL_DETECT
	void CheckStallDetectionViable(uint8_t localDriver, float speed) const THROWS(GCodeException);		// check that stall detection will work at this speed
#endif

	// Movement error handling
	void StepErrorHalt() noexcept { hadStepError = true; }
	void AddPrepareHiccup() noexcept { ++numPrepareHiccups; }

	// We now use the laser task to take readings from scanning Z probes, so we always need it
	[[noreturn]] void LaserTaskRun() noexcept;

	static void CreateLaserTask() noexcept;													// create the laser task if we haven't already
	static void WakeLaserTask() noexcept;													// wake up the laser task, called at the start of a new move

	void WakeMoveTask() noexcept;
	static const TaskBase *_ecv_from GetMoveTaskHandle() noexcept { return &moveTask; }

	static void TimerCallback(CallbackParameter p) noexcept;

protected:
	DECLARE_OBJECT_MODEL_WITH_ARRAYS

	size_t GetMaxElementsToReturn(const ObjectModelArrayTableEntry *entry, const ObjectExplorationContext& context) const noexcept override;

private:
	enum class MoveState : uint8_t
	{
		idle = 0,		// no moves being executed or in queue, motors are at idle hold
		collecting,		// no moves currently being executed but we are collecting moves ready to execute them
		executing,		// we are executing moves
		timing			// no moves being executed or in queue, motors are at full current
	};

	enum class StepErrorState : uint8_t
	{
		noError = 0,	// no error
		haveError,		// had an error, movement is stopped
		resetting		// had an error, ready to reset it
	};

#if SUPPORT_SCANNING_PROBES
	struct ScanningProbeControl
	{
		StepTimer timer;
		size_t numReadingsNeeded = 0;
		size_t nextReadingNeeded = 1;
		uint32_t startTime;
		float distancePerReading;
		float accelDistance;
		float decelStartDistance;
		float acceleration;			// the acceleration at the start of this move, always positive
		float deceleration;			// the acceleration at the end of this move, always negative
		float initialSpeed;
		float topSpeed;
		uint32_t accelClocks;
		uint32_t steadyClocks;
		bool readingNeeded = false;
	};
#endif

	MoveSegment *AddSegment(MoveSegment *list, uint32_t startTime, uint32_t duration, motioncalc_t distance, motioncalc_t a,
#if SUPPORT_3RD_ORDER
	 	 	 	 	 	 	 motioncalc_t j, MovementFlags moveFlags, motioncalc_t pressureAdvanceClocks
#else
							 	 	 	 	 MovementFlags moveFlags, motioncalc_t pressureAdvanceClocksTimesDuration
#endif
						  ) noexcept;

	void BedTransform(float xyzPoint[MaxAxes], const Tool *_ecv_null tool) const noexcept;						// Take a position and apply the bed compensations
	void InverseBedTransform(float xyzPoint[MaxAxes], const Tool *_ecv_null tool) const noexcept;				// Go from a bed-transformed point back to user coordinates
	void AxisTransform(float xyzPoint[MaxAxes], const Tool *_ecv_null tool) const noexcept;						// Take a position and apply the axis-angle compensations
	void InverseAxisTransform(float xyzPoint[MaxAxes], const Tool *_ecv_null tool) const noexcept;				// Go from an axis transformed point back to user coordinates
	float ComputeHeightCorrection(float xyzPoint[MaxAxes], const Tool *_ecv_null tool) const noexcept;			// Compute the height correction needed at a point, ignoring taper
	void GetLiveMachineCoordinates(float coords[MaxAxes]) const noexcept;										// Get the current machine coordinates, independently of the above functions, so not affected by other tasks calling them

	const char *_ecv_array GetCompensationTypeString() const noexcept;

	float tanXY() const noexcept { return tangents[0]; }
	float tanYZ() const noexcept { return tangents[1]; }
	float tanXZ() const noexcept { return tangents[2]; }

	void StepDrivers(uint32_t now) noexcept SPEED_CRITICAL;							// Take one step of the DDA, called by timer interrupt.
	void PrepareForNextSteps(DriveMovement *stopDm, MovementFlags flags, uint32_t now) noexcept SPEED_CRITICAL;
	void SimulateSteppingDrivers(Platform& p) noexcept;								// For debugging use
	bool ScheduleNextStepInterrupt() noexcept SPEED_CRITICAL;						// Schedule the next interrupt, returning true if we can't because it is already due
	bool StopAxisOrExtruder(bool executingMove, size_t logicalDrive, uint32_t when) noexcept;		// stop movement of a drive and recalculate the endpoint
#if SUPPORT_REMOTE_COMMANDS
	void StopDriveFromRemote(size_t drive) noexcept;
	int32_t GetLastMoveStepsTaken(size_t drive) const noexcept;						// get the number of steps taken by the last move, if it was an isolated move
#endif
	bool StopAllDrivers(bool executingMove, uint32_t when) noexcept;				// cancel the current isolated move
	void InsertDM(DriveMovement *dm) noexcept;										// insert a DM into the active list, keeping it in step time order
	void SetDirection(size_t axisOrExtruder, bool direction) noexcept;				// set the direction of a driver, observing timing requirements

#if SUPPORT_CAN_EXPANSION
	void IterateDrivers(size_t axisOrExtruder, function_ref_noexcept<void(uint8_t) noexcept> localFunc, function_ref_noexcept<void(DriverId) noexcept> remoteFunc) noexcept;
	void IterateLocalDrivers(size_t axisOrExtruder, function_ref_noexcept<void(uint8_t) noexcept> func) noexcept { IterateDrivers(axisOrExtruder, func, [](DriverId) noexcept -> void {}); }
	void IterateRemoteDrivers(size_t axisOrExtruder, function_ref_noexcept<void(DriverId) noexcept> func) noexcept { IterateDrivers(axisOrExtruder, [](uint8_t) noexcept -> void {}, func); }
#else
	void IterateDrivers(size_t axisOrExtruder, function_ref_noexcept<void(uint8_t) noexcept> localFunc) noexcept;
	void IterateLocalDrivers(size_t axisOrExtruder, function_ref_noexcept<void(uint8_t) noexcept> func) noexcept { IterateDrivers(axisOrExtruder, func); }
#endif

#if SUPPORT_3RD_ORDER && SUPPORT_CAN_EXPANSION
	bool AxisHasLocalDriver(size_t axis) const noexcept;
	bool ExtruderHasLocalDriver(size_t extruder) const noexcept;
#endif

	void InternalDisableDriver(size_t driver) noexcept;
#if SUPPORT_PHASE_STEPPING
	bool SetLocalDriverStepMode(DriveMovement& dm, uint8_t driver, StepMode mode, unsigned int microsteps) noexcept;	// switch one local driver between step/dir and phase stepping, keeping MSCNT and the commanded phase in sync
#endif
	void EngageBrake(size_t driver) noexcept;
	void DisengageBrake(size_t driver) noexcept;

	void UpdateMotorCurrent(size_t driver, float current) noexcept;

	void SetOneDriverDirection(uint8_t driver, bool direction) noexcept pre(driver < GetNumActualDirectDrivers());

	StandardDriverStatus GetLocalDriverStatus(size_t driver) const noexcept;
	void ReportM569Parameters(size_t drive, const StringRef& reply) noexcept pre(drive < GetNumActualDirectDrivers());

#if defined(DUET3_MB6XD)
	void UpdateDriverTimings() noexcept;
#endif

#if SUPPORT_SCANNING_PROBES
	void SetupNextScanningProbeReading() noexcept;
#endif

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
	static bool WriteAxisLimits(FileStore *f, AxesBitmap axesProbed, const float limits[MaxAxes], int sParam) noexcept;
#endif

	// Move task stack size
	// 250 is not enough when Move and DDA debug are enabled
	// deckingman's system (MB6HC with CAN expansion) needs at least 365 in 3.3beta3
	static constexpr unsigned int MoveTaskStackWords = 450;
	static Task<MoveTaskStackWords> moveTask;

	static constexpr size_t LaserTaskStackWords = 300;				// stack size in dwords for the laser and IOBits task (increased to support scanning Z probes)
	static Task<LaserTaskStackWords> *_ecv_null laserTask;			// the task used to manage laser power or IOBits
	static ReadWriteLock laserTaskLock;								// held while the laser task is created

	// Member data
	DDARing rings[NumMovementSystems];

	DriveMovement dms[MaxAxesPlusExtruders + NumDirectDrivers];		// One DriveMovement object per logical drive, plus an extra one for each local driver to support bed levelling moves

	float driveStepsPerMm[MaxAxesPlusExtruders];
	uint16_t microstepping[MaxAxesPlusExtruders];					// the microstepping used for each axis or extruder, top bit is set if interpolation enabled

#ifdef DUET3_MB6XD
	volatile uint32_t lastStepHighTime;								// when we last started a step pulse
#else
	volatile uint32_t lastStepLowTime;								// when we last completed a step pulse to a slow driver
#endif
	volatile uint32_t lastDirChangeTime;							// when we last changed the DIR signal to a slow driver

	StepTimer stepsTimer;											// Timer object to control getting step interrupts
	DriveMovement *_ecv_null activeDMs;
#if SUPPORT_PHASE_STEPPING || SUPPORT_CLOSED_LOOP
	DriveMovement *_ecv_null phaseStepDMs;
	float phaseStepMultiplier[MaxAxesPlusExtruders];				// the negative of the reciprocal of the microstepping of each drive

	// These variables monitor how fast the phase stepping control loop is running etc.
	StepTimer::Ticks prevPSControlLoopCallTime;				// The last time the control loop was called
	StepTimer::Ticks minPSControlLoopRuntime;				// The minimum time the control loop has taken to run
	StepTimer::Ticks maxPSControlLoopRuntime;				// The maximum time the control loop has taken to run
	StepTimer::Ticks minPSControlLoopCallInterval;			// The minimum interval between the control loop being called
	StepTimer::Ticks maxPSControlLoopCallInterval;			// The maximum interval between the control loop being called

	bool phaseStepMovingFast;								// Whether any phase stepping driver is above the speed at which we defer the driver status poll
#endif

#if SUPPORT_CAN_EXPANSION
	LogicalDrivesBitmap remotePhaseStepDrives;				// logical drives whose remote drivers have been switched to phase stepping
#endif
#if SUPPORT_CAN_EXPANSION && !SUPPORT_PHASE_STEPPING
	PhaseStepParams remotePhaseStepParams[MaxAxesPlusExtruders];	// Kv/Ka per logical drive for reporting; boards with local phase stepping keep these in the DMs instead
#endif

	SimulationMode simulationMode;						// Are we simulating, or really printing?
	MoveState moveState;								// whether the idle timer is active

	unsigned int jerkPolicy;							// When we allow jerk
	unsigned int idleCount;								// The number of times Spin was called and had no new moves to process
	unsigned int numInterruptHiccups;					// The number of hiccups inserted by the ISR
	unsigned int numPrepareHiccups;						// The number of hiccups inserted when preparing the move

	uint32_t whenLastMoveAdded[NumMovementSystems];		// The time when we last added a move to each DDA ring
	uint32_t whenIdleTimerStarted;						// The approximate time at which the state last changed, except we don't record timing -> idle

	uint32_t idleTimeout;								// How long we wait with no activity before we reduce motor currents to idle, in milliseconds
	uint32_t longestGcodeWaitInterval;					// the longest we had to wait for a new GCode

	float tangents[3]; 									// Axis compensation - 90 degrees + angle gives angle between axes
	bool compensateXY;									// If true then we compensate for XY skew by adjusting the Y coordinate; else we adjust the X coordinate

	HeightMap heightMap;    							// The grid definition in use and height map for G29 bed probing
	RandomProbePointSet probePoints;					// G30 bed probe points
	float taperHeight;									// Height over which we taper
	float recipTaperHeight;								// Reciprocal of the taper height
	float zShift;										// Height to add to the bed transform

	Deviation latestCalibrationDeviation;
	Deviation initialCalibrationDeviation;
	Deviation latestMeshDeviation;

	Kinematics *_ecv_from kinematics;					// What kinematics we are using

	float minExtrusionPending = 0.0, maxExtrusionPending = 0.0;

	AxisShaper axisShaper;								// the input shaping that we use for axes - currently just one for all axes

	float specialMoveCoords[MaxDriversPerAxis];			// Amounts by which to move individual Z motors (leadscrew adjustment move)

	// Drives
#if VARIABLE_NUM_DRIVERS && SUPPORT_DIRECT_LCD
	size_t numActualDirectDrivers;
#endif

#if HAS_SMART_DRIVERS
	size_t numSmartDrivers;									// the number of TMC drivers we have, any remaining drivers are simple enable/step/dir drivers
	LocalDriversBitmap temperatureShutdownDrivers, temperatureWarningDrivers, shortToGroundDrivers;
# if HAS_STALL_DETECT
	LocalDriversBitmap logOnStallDrivers, eventOnStallDrivers;
# endif
	MillisTimer openLoadTimers[MaxSmartDrivers];
#endif

	StandardDriverStatus lastEventStatus[NumDirectDrivers];
	bool directions[NumDirectDrivers];						// the configured driver directions (M569 S parameter): true = forwards (default), false = backwards
	int8_t enableValues[NumDirectDrivers];

#ifdef DUET3_MB6XD
	bool driverErrPinsActiveLow;
#endif

	// Stepper motor brake control
#if SUPPORT_BRAKE_PWM
	PwmPort brakePorts[NumDirectDrivers];					// the brake ports for each driver
	float brakeVoltages[NumDirectDrivers];
	static constexpr float FullyOnBrakeVoltage = 100.0;		// this value means always use full voltage (don't PWM)
	float currentBrakePwm[NumDirectDrivers];
#else
	IoPort brakePorts[NumDirectDrivers];					// the brake ports for each driver
#endif
	MillisTimer brakeOffTimers[NumDirectDrivers];
	MillisTimer motorOffTimers[NumDirectDrivers];
	uint16_t brakeOffDelays[NumDirectDrivers];				// how many milliseconds we wait between energising the driver and energising the brake
	uint16_t motorOffDelays[NumDirectDrivers];				// how many milliseconds we wait between de-energising the brake (to turn it on) and de-energising the driver

	float motorCurrents[MaxAxesPlusExtruders];				// the normal motor current for each stepper driver
	float motorCurrentFraction[MaxAxesPlusExtruders];		// the percentages of normal motor current that each driver is set to
	float standstillCurrentPercent[MaxAxesPlusExtruders];	// the percentages of normal motor current that each driver uses when in standstill

	volatile DriverStatus driverState[MaxAxesPlusExtruders];
	float maxFeedrates[MaxAxesPlusExtruders];				// max feed rates in mm per step clock
	float normalAccelerations[MaxAxesPlusExtruders];		// max accelerations in mm per step clock squared for normal moves
	float reducedAccelerations[MaxAxesPlusExtruders];		// max accelerations in mm per step clock squared for probing and stall detection moves
	float printingInstantDvs[MaxAxesPlusExtruders];			// current max jerk in mm per step clock (changed by M205 and M206)
	float maxInstantDvs[MaxAxesPlusExtruders];				// max instant velocity change in mm per step clock (changed by M206 only)

#if SUPPORT_3RD_ORDER
	float accelerationTime;									// time taken to each max acceleration in step clocks, single value used for all axes.
	float jerks[MaxAxesPlusExtruders];						// max rate of change of acceleration, calculated from accelerationTime and normalAccelerations. Only used if accelerationTime > 0.0.
	bool usingSCurve = false;
#endif

	AxisDriversConfig axisDrivers[MaxAxes];					// the driver numbers assigned to each axis
	AxesBitmap nistLinearAxes;								// axes that behave like linear axes w.r.t. feedrate handling
	AxesBitmap nistRotationalAxes;							// axes that behave like rotational axes w.r.t. feedrate handling
	AxesBitmap wrappingAxes;								// axes that wrap modulo 360
	AxesBitmap signedPathAxes;								// axes that wrap modulo 360 and take the sign of the final position to be the movement direction

	// Axes and endstops
	float axisMaxima[MaxAxes];
	float axisMinima[MaxAxes];
	AxesBitmap axisMinimaProbed, axisMaximaProbed;

	// Backlash compensation user configuration
	float backlashMm[MaxAxes];								// amount of backlash in mm for each axis motor
	uint32_t backlashCorrectionDistanceFactor;				// what multiple of the backlash we apply the correction over

	// Backlash compensation system variables
	uint32_t backlashSteps[MaxAxes];						// the backlash converted to microsteps
	int32_t targetBacklashSteps[MaxAxes];					// how many backlash compensation microsteps we need for each axis
	int32_t currentBacklashSteps[MaxAxes];					// how many backlash compensation microsteps have already been done for each axis
	LogicalDrivesBitmap lastDirections;						// each bit is set if the corresponding axes motor last moved backwards

#if SUPPORT_NONLINEAR_EXTRUSION
	NonlinearExtrusion nonlinearExtrusion[MaxExtruders];	// nonlinear extrusion coefficients
#endif

	DriverId extruderDrivers[MaxExtruders];					// the driver number assigned to each extruder
#ifdef DUET3_MB6XD
	float driverTimingMicroseconds[NumDirectDrivers][4];	// step high time, step low time, direction setup time to step high, direction hold time from step low (1 set per driver)
	uint32_t stepPulseMinimumPeriodClocks;					// minimum period between leading edges of step pulses, in step clocks
	uint32_t directionSetupClocks;							// minimum direction change to step high time, in step clocks
	uint32_t directionHoldClocksFromLeadingEdge;			// minimum step high to direction low step clocks, calculated from the step low to direction change hold time
	const Pin *DriverEnablePins;							// 6XD version 0.1 uses different enable pins from version 1.0 and later
#else
	uint32_t slowDriversBitmap;								// bitmap of driver port bits that need extended step pulse timing
	uint32_t slowDriverStepTimingClocks[4];					// minimum step high, step low, dir setup and dir hold timing for slow drivers
#endif

	float idleCurrentFactor;
	float minimumMovementSpeed;								// minimum allowed movement speed in mm per step clock

#if SUPPORT_SCANNING_PROBES
	ScanningProbeControl probeControl;
#endif

	// Calibration and bed compensation
	uint8_t numCalibratedFactors;
	bool bedLevellingMoveAvailable;							// True if a leadscrew adjustment move is pending
	bool usingMesh;											// True if we are using the height map, false if we are using the random probe point set
	bool useTaper;											// True to taper off the compensation

	// Expansion mode control, tracks CanInterface::InExpansionMode()), duplicated here for faster access
#if SUPPORT_REMOTE_COMMANDS
	bool inExpansionMode = false;
#endif

	// Reporting of step errors
	volatile bool hadStepError = false;
};

//******************************************************************************************************

inline float Move::NormalAcceleration(size_t drive) const noexcept
{
	return normalAccelerations[drive];
}

inline float Move::Acceleration(size_t drive, bool useReduced) const noexcept
{
	return (useReduced) ? reducedAccelerations[drive] : normalAccelerations[drive];
}

inline float Move::MaxFeedrate(size_t drive) const noexcept
{
	return maxFeedrates[drive];
}

inline void Move::SetMaxFeedrate(size_t drive, float value) noexcept
{
	maxFeedrates[drive] = max<float>(value, minimumMovementSpeed);						// don't allow zero or negative, but do allow small values
}

inline void Move::SetMinMovementSpeed(float value) noexcept
{
	minimumMovementSpeed = max<float>(value, ConvertSpeedFromMmPerSec(AbsoluteMinFeedrate));
}

inline float Move::GetPrintingInstantDv(size_t drive) const noexcept
{
	return printingInstantDvs[drive];
}

inline float Move::GetMaxInstantDv(size_t drive) const noexcept
{
	return maxInstantDvs[drive];
}

inline size_t Move::GetNumActualDirectDrivers() const noexcept
{
#if VARIABLE_NUM_DRIVERS
	return numActualDirectDrivers;
#else
	return NumDirectDrivers;
#endif
}

#if VARIABLE_NUM_DRIVERS

inline void Move::AdjustNumDrivers(size_t numDriversNotAvailable) noexcept
{
	numActualDirectDrivers = NumDirectDrivers - numDriversNotAvailable;
}

#endif

// Get the direction setting for a local driver
inline bool Move::GetDirectionValue(size_t drive) const noexcept
{
	return directions[drive];
}

inline void Move::SetOneDriverDirection(uint8_t driver, bool direction) noexcept
{
	if (driver < GetNumActualDirectDrivers())
	{
		const bool d = (direction == DirectionForwards) ? directions[driver] : !directions[driver];
#if SAME5x
		IoPort::WriteDigital(DIRECTION_PINS[driver], d);
#else
		digitalWrite(DIRECTION_PINS[driver], d);
#endif
	}
}

inline void Move::SetOneDriverAbsoluteDirection(size_t driver, bool direction) noexcept
{
	if (driver < GetNumActualDirectDrivers())
	{
#if SAME5x
		IoPort::WriteDigital(DIRECTION_PINS[driver], direction);
#else
		digitalWrite(DIRECTION_PINS[driver], direction);
#endif
	}
}

inline int8_t Move::GetEnableValue(size_t driver) const noexcept
{
	return enableValues[driver];
}

inline float Move::AxisMaximum(size_t axis) const noexcept
{
	return axisMaxima[axis];
}

inline float Move::AxisMinimum(size_t axis) const noexcept
{
	return axisMinima[axis];
}

inline float Move::AxisTotalLength(size_t axis) const noexcept
{
	return axisMaxima[axis] - axisMinima[axis];
}

// Get the current position in untransformed coords
inline void Move::GetCurrentMachinePosition(float m[MaxAxes], MovementSystemNumber msNumber) const noexcept
{
	rings[msNumber].GetCurrentMachinePosition(m);
}

// Update the min and max extrusion pending values. These are reported by M122 to assist with debugging print quality issues.
// Inlined because this is only called from one place.
inline void Move::UpdateExtrusionPendingLimits(float extrusionPending) noexcept
{
	if (extrusionPending > maxExtrusionPending) { maxExtrusionPending = extrusionPending; }
	else if (extrusionPending < minExtrusionPending) { minExtrusionPending = extrusionPending; }
}

inline int32_t Move::GetLiveMotorPosition(size_t driver) const noexcept
{
	return dms[driver].currentMotorPosition;
}

inline ExtruderShaper& Move::GetExtruderShaperForExtruder(size_t extruder) noexcept
{
	return dms[ExtruderToLogicalDrive(extruder)].extruderShaper;
}

inline const ExtruderShaper& Move::GetExtruderShaperForExtruder(size_t extruder) const noexcept
{
	return dms[ExtruderToLogicalDrive(extruder)].extruderShaper;
}

inline float Move::GetPressureAdvanceK0ClocksForLogicalDrive(size_t drive) const noexcept
{
	return dms[drive].extruderShaper.GetK0Clocks();
}

// Schedule the next interrupt, returning true if we can't because it is already due
// Base priority must be >= NvicPriorityStep when calling this
inline __attribute__((always_inline)) bool Move::ScheduleNextStepInterrupt() noexcept
{
	if (activeDMs != nullptr)
	{
		return stepsTimer.ScheduleMovementCallbackFromIsr(activeDMs->nextStepTime);
	}
	return false;
}

inline void Move::ChangeExtrusionFactor(size_t msNumber, unsigned int extruder, float multiplier) noexcept	// fast extrusion factor change
{
	const size_t drive = ExtruderToLogicalDrive(extruder);
	rings[msNumber].ChangeExtrusionFactor(drive, multiplier, maxInstantDvs[drive]);
}

// Insert the specified drive into the step list, in step time order.
// We insert the drive before any existing entries with the same step time for best performance.
// Now that we generate step pulses for multiple motors simultaneously, there is no need to preserve round-robin order.
// Base priority must be >= NvicPriorityStep when calling this, unless we are simulating.
inline void Move::InsertDM(DriveMovement *dm) noexcept
{
#if SUPPORT_PHASE_STEPPING || SUPPORT_CLOSED_LOOP
	DriveMovement *_ecv_null *dmp = dm->state == DMState::phaseStepping ? &phaseStepDMs : &activeDMs;
#else
	DriveMovement *_ecv_null *dmp = &activeDMs;
#endif
	while (*dmp != nullptr && (int32_t)((*dmp)->nextStepTime - dm->nextStepTime) < 0)
	{
		dmp = &((*dmp)->nextDM);
	}
	dm->nextDM = *dmp;
	*dmp = dm;
}

#if HAS_SMART_DRIVERS

// Get the current step interval for this axis or extruder, or 0 if it is not moving
// This is called from the stepper drivers SPI interface ISR
inline __attribute__((always_inline)) uint32_t Move::GetStepInterval(size_t drive, uint32_t microstepShift) const noexcept
{
	if (likely(simulationMode == SimulationMode::off))
	{
		AtomicCriticalSectionLocker lock;
		return dms[drive].GetStepInterval(microstepShift);
	}
	return 0;
}

#endif

#if SUPPORT_CLOSED_LOOP

// Invert the current number of microsteps taken. Called when the driver direction control is changed.
inline void Move::InvertCurrentMotorSteps(size_t driver) noexcept
{
	dms[driver].currentMotorPosition = -dms[driver].currentMotorPosition;
}

#endif

#if SUPPORT_3RD_ORDER

// Set the acceleration time
inline void Move::SetAccelerationTime(float value) noexcept
{
	accelerationTime = value * (float)StepClockRate;
}

#endif

#endif /* MOVE_H_ */

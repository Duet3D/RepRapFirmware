/*
 * Accelerometers.cpp
 *
 *  Created on: 19 Mar 2021
 *      Author: David
 */

#include "Accelerometers.h"

#if SUPPORT_ACCELEROMETERS

#include "LISAccelerometer.h"
#include <Storage/MassStorage.h>
#include <Platform/Platform.h>
#include <Platform/RepRap.h>
#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <RTOSIface/RTOSIface.h>
#include <Platform/TaskPriorities.h>
#include <SPI/SharedSpiDevice.h>
#include <AppNotifyIndices.h>

#if SUPPORT_CAN_EXPANSION
# include <CanMessageFormats.h>
# include <CAN/CanInterface.h>
# include <CAN/CanMessageGenericConstructor.h>
# include <CanMessageGenericTables.h>
#endif

#ifdef DUET3_ATE
# include <Duet3Ate.h>
#endif

constexpr size_t ActualMaxAccelerometers = (SUPPORT_CAN_EXPANSION) ? MaxAccelerometers : 1;

static LISAccelerometer *_ecv_null accelerometer = nullptr;		// the local accelerometer, if any
static size_t localAccelerometerNumber = 0;						// the number it is configured under, valid while accelerometer != nullptr

// Object model table and functions
// Note: if using GCC version 7.3.1 20180622 and lambda functions are used in this table, you must compile this file with option -std=gnu++17.
// Otherwise the table will be allocated in RAM instead of flash, which wastes too much RAM.

// Macro to build a standard lambda function that includes the necessary type conversions
#define OBJECT_MODEL_FUNC(...)					OBJECT_MODEL_FUNC_BODY(Accelerometer, __VA_ARGS__)

constexpr ObjectModelTableEntry Accelerometer::objectModelTable[] =
{
	// Within each group, these entries must be in alphabetical order
	// 0. sensors.accelerometers[] members
	{ "orientation",	OBJECT_MODEL_FUNC((int32_t)self->orientation),			ObjectModelEntryFlags::none },
	{ "points",			OBJECT_MODEL_FUNC((int32_t)self->lastRunDataPoints),	ObjectModelEntryFlags::none },
	{ "port",			OBJECT_MODEL_FUNC(self->port),							ObjectModelEntryFlags::none },
	{ "resolution",		OBJECT_MODEL_FUNC((int32_t)self->resolution),			ObjectModelEntryFlags::none },
	{ "runs",			OBJECT_MODEL_FUNC((int32_t)self->runs),					ObjectModelEntryFlags::none },
	{ "samplingRate",	OBJECT_MODEL_FUNC((int32_t)self->samplingRate),			ObjectModelEntryFlags::none },
};

constexpr uint8_t Accelerometer::objectModelTableDescriptor[] = { 1, 6 };

DEFINE_GET_OBJECT_MODEL_TABLE(Accelerometer)

Accelerometer::Accelerometer() noexcept
{
	Clear();
}

void Accelerometer::Clear() noexcept
{
#if SUPPORT_CAN_EXPANSION
	boardAddress = CanId::NoAddress;
#endif
	port.Delete();
	lastRunDataPoints = 0;
	runs = 0;
	samplingRate = 0;
	resolution = 0;
	orientation = DefaultAccelerometerOrientation;
}

bool Accelerometer::IsConfigured() const noexcept
{
#if SUPPORT_CAN_EXPANSION
	return boardAddress != CanId::NoAddress;
#else
	return accelerometer != nullptr;
#endif
}

#if SUPPORT_CAN_EXPANSION

bool Accelerometer::IsRemote() const noexcept
{
	return boardAddress != CanInterface::GetCanAddress();
}

#endif

static Accelerometer accelerometers[ActualMaxAccelerometers];

size_t Accelerometers::GetNumAccelerometersToReport() noexcept
{
	size_t num = ActualMaxAccelerometers;
	while (num != 0 && !accelerometers[num - 1].IsConfigured())
	{
		num--;
	}
	return num;
}

const Accelerometer *_ecv_null Accelerometers::GetAccelerometer(size_t index) noexcept
{
	return (index < ActualMaxAccelerometers && accelerometers[index].IsConfigured()) ? &accelerometers[index] : nullptr;
}

#if SUPPORT_CAN_EXPANSION

static Accelerometer *_ecv_null FindRemoteAccelerometer(CanAddress boardAddress) noexcept
{
	for (Accelerometer& acc : accelerometers)
	{
		if (acc.boardAddress == boardAddress)
		{
			return &acc;
		}
	}
	return nullptr;
}

// Record the result of a run on a remote accelerometer, which may have been deleted while it was running
static void AddRemoteAccelerometerRun(CanAddress boardAddress, unsigned int numDataPoints) noexcept
{
	Accelerometer *_ecv_null const acc = FindRemoteAccelerometer(boardAddress);
	if (acc != nullptr)
	{
		acc->lastRunDataPoints = numDataPoints;
		acc->runs++;
		reprap.SensorsUpdated();
	}
}

static unsigned int expectedRemoteSampleNumber = 0;
static CanAddress expectedRemoteBoardAddress = CanId::NoAddress;
static uint8_t expectedRemoteAxes;
static unsigned int numRemoteOverflows;

#endif

// Get the number of binary digits after the decimal point
static inline unsigned int GetBitsAfterPoint(uint8_t dataResolution) noexcept
{
	return dataResolution - 2;							// assumes the range is +/- 2g
}

// Get the number of decimal places that we should use when we print each acceleration value
static unsigned int GetDecimalPlaces(uint8_t dataResolution) noexcept
{
	return (GetBitsAfterPoint(dataResolution) >= 11) ? 4 : (GetBitsAfterPoint(dataResolution) >= 8) ? 3 : 2;
}

// Local accelerometer handling

constexpr size_t AccelerometerTaskStackWords = 400;			// big enough to handle printf and file writes
static Task<AccelerometerTaskStackWords> *_ecv_null accelerometerTask;

static volatile uint32_t numSamplesRequested;
static volatile uint8_t axesRequested;
static FileStore *_ecv_null volatile accelerometerFile = nullptr;		// this is non-null when the accelerometer is running, null otherwise
static uint8_t axisLookup[3];
static bool axisInverted[3];
static volatile bool successfulStart = false;
static volatile bool failedStart = false;

static IoPort spiCsPort;
static IoPort irqPort;

// Add a local accelerometer run
static void AddLocalAccelerometerRun(unsigned int numDataPoints) noexcept
{
	accelerometers[localAccelerometerNumber].lastRunDataPoints = numDataPoints;
	accelerometers[localAccelerometerNumber].runs++;
	reprap.SensorsUpdated();
}

static uint8_t TranslateAxes(uint8_t axes) noexcept
{
	uint8_t rslt = 0;
	for (unsigned int i = 0; i < 3; ++i)
	{
		if ((axes & (1u << i)) != 0)
		{
			rslt |= 1u << axisLookup[i];
		}
	}
	return rslt;
}

[[noreturn]] void AccelerometerTaskCode(void*) noexcept
{
	for (;;)
	{
		TaskBase::TakeIndexed(NotifyIndices::AccelerometerDataCollector);
		FileStore *_ecv_null f = accelerometerFile;			// capture volatile variable
		if (f != nullptr)
		{
			// Collect and write the samples
			unsigned int samplesWritten = 0;
			unsigned int samplesWanted = numSamplesRequested;
			unsigned int numOverflows = 0;
			const uint8_t resolution = accelerometers[localAccelerometerNumber].resolution;
			const uint16_t mask = (1u << resolution) - 1;
			const int decimalPlaces = GetDecimalPlaces(resolution);
			bool recordFailedStart = false;

			if (not_null(accelerometer)->StartCollecting(TranslateAxes(axesRequested)))
			{
				successfulStart = true;
				uint16_t dataRate = 0;
				do
				{
					const uint16_t *_ecv_array data;
					bool overflowedOrSpuriousInterrupts;
					unsigned int samplesRead = not_null(accelerometer)->CollectData(&data, dataRate, overflowedOrSpuriousInterrupts);
					if (samplesRead == 0)
					{
						// samplesRead == 0 indicates an error, e.g. no interrupt
						samplesWanted = 0;
						not_null(f)->Write((overflowedOrSpuriousInterrupts) ? "Too many spurious interrupts from accelerometer\n" : "Failed to collect data from accelerometer\n");
						not_null(f)->Truncate();				// truncate the file in case we didn't write all the preallocated space
						not_null(f)->Close();
						f = nullptr;
						AddLocalAccelerometerRun(0);
					}
					else
					{
						if (overflowedOrSpuriousInterrupts)
						{
							++numOverflows;
						}
						if (samplesWritten == 0)
						{
							// The first sample taken after waking up is inaccurate, so discard it
							--samplesRead;
							data += 3;
						}
						if (samplesRead >= samplesWanted)
						{
							samplesRead = samplesWanted;
						}

						while (samplesRead != 0)
						{
							// Write a row of data
							String<StringLength50> temp;
							temp.printf("%u", samplesWritten);

							for (unsigned int axis = 0; axis < 3; ++axis)
							{
								if ((axesRequested & (1u << axis)) != 0)
								{
									uint16_t dataVal = data[axisLookup[axis]];
									if (axisInverted[axis])
									{
										dataVal = (dataVal == 0x8000) ? ~dataVal : ~dataVal + 1;
									}
									dataVal >>= (16u - resolution);					// data from LIS3DH is left justified

									// Sign-extend it
									if ((dataVal & (1u << (resolution - 1))) != 0)
									{
										dataVal |= ~mask;
									}

									// Convert it to a float number of g
									const float fVal = (float)(int16_t)dataVal/(float)(1u << GetBitsAfterPoint(resolution));

									// Append it to the buffer
									temp.catf(",%.*f", decimalPlaces, (double)fVal);
								}
							}

							data += 3;

							temp.cat('\n');
							not_null(f)->Write(temp.c_str());

							--samplesRead;
							--samplesWanted;
							++samplesWritten;
						}
					}
				} while (samplesWanted != 0);

				if (f != nullptr)
				{
					String<StringLength50> temp;
					temp.printf("Rate %u, overflows %u\n", dataRate, numOverflows);
					not_null(f)->Write(temp.c_str());
				}
			}
			else
			{
				recordFailedStart = true;
				if (f != nullptr)
				{
					not_null(f)->Write("Failed to start accelerometer\n");
				}
			}

			if (f != nullptr)
			{
				not_null(f)->Truncate();				// truncate the file in case we didn't write all the preallocated space
				not_null(f)->Close();
				AddLocalAccelerometerRun(samplesWritten);
			}

			not_null(accelerometer)->StopCollecting();

			// Wait for another command
			accelerometerFile = nullptr;
			if (recordFailedStart)
			{
				failedStart = true;
			}
		}
	}
}

// Translate the orientation returning true if successful
static bool TranslateOrientation(uint32_t input) noexcept
{
	if (input >= 70u) { return false; }
	const uint8_t xDigit = input % 10u;
	if (xDigit >= 7u) { return false; }
	const uint8_t zDigit = input / 10u;
	const uint8_t xOrientation = xDigit & 0x03;
	const uint8_t zOrientation = zDigit & 0x03;
	if (xOrientation == 3u || zOrientation == 3u || xOrientation == zOrientation) { return false; }
	const uint8_t xInverted = xDigit & 0x04;
	const uint8_t zInverted = zDigit & 0x04;
	uint8_t yInverted = xInverted ^ zInverted;

	// Calculate the Y orientation. We must have axes 0, 1 and 2 so they must add up to 3.
	const uint8_t yOrientation = 3u - xOrientation - zOrientation;

	// The total number of inversions must be even if the cyclic order of the axes is 012, odd if it is 210 (can we prove this?)
	if ((uint8_t)((xOrientation + 1u) % 3u) != yOrientation)
	{
		yInverted ^= 0x04;									// we need an odd number of axis inversions
	}

	// Now fill in the axis table
	axisLookup[xOrientation] = 0;
	axisInverted[xOrientation] = xInverted;
	axisLookup[yOrientation] = 1;
	axisInverted[yOrientation] = yInverted;
	axisLookup[zOrientation] = 2;
	axisInverted[zOrientation] = zInverted;
	return true;
}

// Deal with M955
GCodeResult Accelerometers::ConfigureAccelerometer(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	// No need for task lock here because this function and the M956 function are called only by the MAIN task
	if (accelerometerFile != nullptr)
	{
		reply.copy("Cannot reconfigure accelerometer while it is collecting data");
		return GCodeResult::error;
	}

	// Get the accelerometer number, default 0
	gb.MustSee('P');
	const size_t accelerometerNumber = gb.GetLimitedUIValue('P', ActualMaxAccelerometers);
	Accelerometer& config = accelerometers[accelerometerNumber];

	// Get the board number and port names. For accelerometers embedded on tool boards the port name should be "i2c.lis".
	if (gb.Seen('C'))
	{
		// Delete the existing accelerometer
		if (config.IsConfigured())
		{
#if SUPPORT_CAN_EXPANSION
			// Currently we don't tear down a remote accelerometer
			if (!config.IsRemote())
#endif
			{
				DeleteObject(accelerometer);	// we can have only one local accelerometer and we don't map multiple logical accelerometers to it
				spiCsPort.Release();
				irqPort.Release();
			}
			config.Clear();
			reprap.SensorsUpdated();
		}
		String<StringLength50> pinNames;
		gb.GetReducedString(pinNames.GetRef());
		if (pinNames.Equals("nil"))
		{
			return GCodeResult::ok;				// just deleting an existing accelerometer
		}
		config.port.Assign(pinNames.c_str());	// before the board prefix is stripped, only reported once the entry is configured

#if SUPPORT_CAN_EXPANSION
		const CanAddress boardAddress = IoPort::RemoveBoardAddress(pinNames.GetRef());

		// Check that we don't already have an accelerometer on the specified board
		// This is to avoid mapping 2 logical accelerometers to the same physical one. We only support a single accelerometer on each board.
		for (size_t i = 0; i < ARRAY_SIZE(accelerometers); i++)
		{
			if (accelerometers[i].boardAddress == boardAddress)
			{
				reply.printf("accelerometer on board %u is already in use as accelerometer %u", boardAddress, i);
				return GCodeResult::error;
			}
		}

		if (boardAddress != CanInterface::GetCanAddress())
		{
			CanMessageGenericConstructor cons(M955Params);
			cons.PopulateFromCommand(gb);
			uint32_t words[CanMessageStandardReply::MaxNumWords];
			const GCodeResult rslt = cons.SendAndGetResponse(CanMessageType::accelerometerConfig, boardAddress, reply, nullptr, words);
			if (rslt <= GCodeResult::warning)
			{
				config.boardAddress = boardAddress;

				// Firmware that predates the data words reports zero, which the object model passes on as unknown
				config.samplingRate = (uint16_t)words[0];
				config.resolution = (uint8_t)words[1];
				if (gb.Seen('I'))
				{
					config.orientation = (uint8_t)gb.GetUIValue();
				}
				reprap.SensorsUpdated();
			}
			return rslt;
		}
#endif

		// Read the parameters that can throw before the ports are assigned
		const uint32_t spiFrequency = (gb.Seen('Q')) ? gb.GetLimitedUIValue('Q', 500000, 10000001) : DefaultAccelerometerSpiFrequency;
		uint8_t resolution = DefaultAccelerometerResolution;
		uint16_t samplingRate = 0;							// 0 means use the default

		uint32_t temp32;
		bool dummy;
		if (gb.TryGetLimitedUIValue('R', temp32, dummy, 17))
		{
			resolution = temp32;
		}

		if (gb.TryGetLimitedUIValue('S', temp32, dummy, 10000))
		{
			samplingRate = temp32;
		}

		// Creating a new local accelerometer. First delete any existing accelerometer.
		DeleteObject(accelerometer);
		spiCsPort.Release();
		irqPort.Release();

		IoPort * const ports[2] = { &spiCsPort, &irqPort };
		const PinAccess access[2] = { PinAccess::write1, PinAccess::read };
		if (IoPort::AssignPorts(pinNames.c_str(), reply, PinUsedBy::sensor, 2, ports, access) != 2)
		{
			spiCsPort.Release();				// in case it was allocated
			return GCodeResult::error;
		}

		auto temp = new LISAccelerometer(Platform::GetSharedSpiDevice(), spiFrequency, spiCsPort.GetPin(), irqPort.GetPin());
		if (!temp->CheckPresent())
		{
			delete temp;
			spiCsPort.Release();
			irqPort.Release();
			reply.copy("Accelerometer not found on specified port");
			return GCodeResult::error;
		}

		if (!not_null(temp)->Configure(samplingRate, resolution))
		{
			delete temp;
			spiCsPort.Release();
			irqPort.Release();
			reply.copy("Failed to configure accelerometer");
			return GCodeResult::error;
		}

		uint8_t orientation = DefaultAccelerometerOrientation;
		if (gb.Seen('I'))
		{
			const uint32_t localOrientation = gb.GetUIValue();
			if (TranslateOrientation(localOrientation))
			{
				orientation = localOrientation;
			}
			else
			{
				delete temp;
				spiCsPort.Release();
				irqPort.Release();
				reply.copy("Bad orientation parameter");
				return GCodeResult::error;
			}
		}
		else
		{
			(void)TranslateOrientation(orientation);			// need this to set up the axis translation table
		}

		accelerometer = temp;
		localAccelerometerNumber = accelerometerNumber;
#if SUPPORT_CAN_EXPANSION
		config.boardAddress = CanInterface::GetCanAddress();
#endif
		config.samplingRate = samplingRate;
		config.resolution = resolution;
		config.orientation = orientation;
		reprap.SensorsUpdated();
		if (accelerometerTask == nullptr)
		{
			accelerometerTask = new Task<AccelerometerTaskStackWords>;
			not_null(accelerometerTask)->Create(AccelerometerTaskCode, "ACCEL", nullptr, TaskPriority::Accelerometer);
		}
	}
	else if (!config.IsConfigured())
	{
		reply.printf("Accelerometer %u is not configured", accelerometerNumber);
	}
#if SUPPORT_CAN_EXPANSION
	else if (config.IsRemote())
	{
		CanMessageGenericConstructor cons(M955Params);
		cons.PopulateFromCommand(gb);
		uint32_t words[CanMessageStandardReply::MaxNumWords];
		const GCodeResult rslt = cons.SendAndGetResponse(CanMessageType::accelerometerConfig, config.boardAddress, reply, nullptr, words);
		if (rslt <= GCodeResult::warning)
		{
			config.samplingRate = (uint16_t)words[0];
			config.resolution = (uint8_t)words[1];
			reprap.SensorsUpdated();
		}
		return rslt;
	}
#endif
	else
	{
# if SUPPORT_CAN_EXPANSION
		reply.printf("Accelerometer %u is on board %u type %s with orientation %u samples at %uHz with %u-bit resolution, SPI frequency %" PRIu32,
						accelerometerNumber, CanInterface::GetCanAddress(), not_null(accelerometer)->GetTypeName(), config.orientation, config.samplingRate, config.resolution, not_null(accelerometer)->GetFrequency());
# else
		reply.printf("Accelerometer %u type %s with orientation %u samples at %uHz with %u-bit resolution, SPI frequency %" PRIu32,
						accelerometerNumber, not_null(accelerometer)->GetTypeName(), config.orientation, config.samplingRate, config.resolution, not_null(accelerometer)->GetFrequency());
# endif
	}
	return GCodeResult::ok;
}

// Deal with M956
GCodeResult Accelerometers::StartAccelerometer(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	gb.MustSee('P');
	const size_t accelerometerNumber = gb.GetLimitedUIValue('P', ActualMaxAccelerometers);
	Accelerometer& config = accelerometers[accelerometerNumber];

	gb.MustSee('S');
	const uint32_t numSamples = gb.GetUIValue();
	gb.MustSee('A');
	const uint8_t mode = gb.GetUIValue();

	uint8_t axes = 0;
	if (gb.Seen('X')) { axes |= 1u << 0; }
	if (gb.Seen('Y')) { axes |= 1u << 1; }
	if (gb.Seen('Z')) { axes |= 1u << 2; }

	if (axes == 0)
	{
		axes = 0x07;						// default to all three axes
	}

	if (!config.IsConfigured())
	{
		reply.printf("accelerometer %u not configured", accelerometerNumber);
		return GCodeResult::error;
	}

	// No need for task lock here because this function and the M955 function are called only by the MAIN task
	if (accelerometerFile != nullptr)
	{
		reply.copy("an accelerometer is already collecting data");
		return GCodeResult::error;
	}

	// Set up the collection parameters in case the accelerometer task wakes up early
	axesRequested = axes;
	numSamplesRequested = numSamples;
	(void)mode;									// TODO implement mode

	// Create the file for saving the data. First calculate the approximate file size so that we can preallocate storage to reduce the risk of overflow.
	const unsigned int numAxes = (axesRequested & 1u) + ((axesRequested >> 1) & 1u) + ((axesRequested >> 2) & 1u);
	const uint8_t resolution = (config.resolution != 0) ? config.resolution : DefaultAccelerometerResolution;
	const uint32_t preallocSize = numSamplesRequested * ((numAxes * (3 + GetDecimalPlaces(resolution))) + 4);

	String<MaxFilenameLength> accelerometerFileName;
	if (gb.Seen('F'))
	{
		String<StringLength50> temp;
		gb.GetQuotedString(temp.GetRef(), false);
		MassStorage::CombineName(accelerometerFileName.GetRef(), "0:/sys/accelerometer/", temp.c_str());
	}
	else
	{
		const time_t currentTime = reprap.GetPlatform().GetDateTime();
		tm timeInfo;
		gmtime_r(&currentTime, &timeInfo);
		accelerometerFileName.printf("0:/sys/accelerometer/%u_%04u-%02u-%02u_%02u.%02u.%02u.csv",
# if SUPPORT_CAN_EXPANSION
										(unsigned int)config.boardAddress,
# else
										0,
# endif
										timeInfo.tm_year + 1900, timeInfo.tm_mon + 1, timeInfo.tm_mday, timeInfo.tm_hour, timeInfo.tm_min, timeInfo.tm_sec);
	}
	FileStore *_ecv_null const f = MassStorage::OpenFile(accelerometerFileName.c_str(), OpenMode::write, preallocSize);
	if (f == nullptr)
	{
		reply.copy("failed to create accelerometer data file");
# if SUPPORT_CAN_EXPANSION
		if (config.IsRemote())
		{
			AddRemoteAccelerometerRun(config.boardAddress, 0);
		}
		else
# endif
		{
			AddLocalAccelerometerRun(0);
		}
		return GCodeResult::error;
	}

	// Write the header line to the file
	{
		String<StringLength50> temp;
		temp.printf("Sample");
		if ((axes & 1u) != 0) { temp.cat(",X"); }
		if ((axes & 2u) != 0) { temp.cat(",Y"); }
		if ((axes & 4u) != 0) { temp.cat(",Z"); }
		temp.cat('\n');
		not_null(f)->Write(temp.c_str());
	}

# if SUPPORT_CAN_EXPANSION
	if (config.IsRemote())
	{
		expectedRemoteSampleNumber = 0;
		expectedRemoteBoardAddress = config.boardAddress;
		expectedRemoteAxes = axes;
		numRemoteOverflows = 0;

		accelerometerFile = f;
		const GCodeResult rslt = CanInterface::StartAccelerometer(config.boardAddress, accelerometerNumber, axes, numSamples, mode, gb, reply);
		if (rslt > GCodeResult::warning)
		{
			accelerometerFile->Close();
			accelerometerFile = nullptr;
			(void)MassStorage::Delete(accelerometerFileName.GetRef(), ErrorMessageMode::messageAlways);
			AddRemoteAccelerometerRun(config.boardAddress, 0);
		}
		return rslt;
	}

	expectedRemoteBoardAddress = CanId::NoAddress;
# endif

	successfulStart = false;
	failedStart = false;
	accelerometerFile = f;
	not_null(accelerometerTask)->Give(NotifyIndices::AccelerometerDataCollector);
	const uint32_t startTime = millis();
	do
	{
		delay(5);
		if (successfulStart)
		{
			return GCodeResult::ok;
		}
	} while (!failedStart && millis() - startTime < 1000);

	reply.copy("Failed to start accelerometer data collection");
	if (not_null(accelerometer)->HasInterruptError())
	{
		reply.cat(": INT1 error");
	}
	if (accelerometerFile != nullptr)
	{
		not_null(accelerometerFile)->Close();
		accelerometerFile = nullptr;
		(void)MassStorage::Delete(accelerometerFileName.GetRef(), ErrorMessageMode::messageAlways);
	}
	return GCodeResult::error;
}

void Accelerometers::Exit() noexcept
{
	if (accelerometerTask != nullptr)
	{
		not_null(accelerometerTask)->TerminateAndUnlink();
		accelerometerTask = nullptr;
	}
}

#if SUPPORT_CAN_EXPANSION

// Process accelerometer data received over CAN
void Accelerometers::ProcessReceivedData(CanAddress src, const CanMessageAccelerometerData& msg, size_t msgLen) noexcept
{
# ifdef DUET3_ATE
	if (Duet3Ate::ProcessAccelerometerData(src, msg, msgLen))
	{
		return;								// ATE has processed the data
	}
# endif

	FileStore * const f = accelerometerFile;
	if (f != nullptr)
	{
		if (msgLen < msg.GetActualDataLength())
		{
			f->Write("Received bad data\n");
			f->Truncate();				// truncate the file in case we didn't write all the preallocated space
			f->Close();
			accelerometerFile = nullptr;
			AddRemoteAccelerometerRun(src, 0);
		}
		else if (msg.axes != expectedRemoteAxes || msg.firstSampleNumber != (uint16_t)expectedRemoteSampleNumber || src != expectedRemoteBoardAddress)		// firstSampleNumber is only 16 bits wide in the message
		{
			f->Write("Received mismatched data\n");
			f->Truncate();				// truncate the file in case we didn't write all the preallocated space
			f->Close();
			accelerometerFile = nullptr;
			AddRemoteAccelerometerRun(src, 0);
		}
		else
		{
			unsigned int numSamples = msg.numSamples;
			const unsigned int numAxes = (expectedRemoteAxes & 1u) + ((expectedRemoteAxes >> 1) & 1u) + ((expectedRemoteAxes >> 2) & 1u);
			size_t dataIndex = 0;
			uint16_t currentBits = 0;
			unsigned int bitsLeft = 0;
			const unsigned int receivedResolution = msg.bitsPerSampleMinusOne + 1;
			const uint16_t mask = (1u << receivedResolution) - 1;
			const int decimalPlaces = GetDecimalPlaces(receivedResolution);
			if (msg.overflowed)
			{
				++numRemoteOverflows;
			}

			while (numSamples != 0)
			{
				String<StringLength50> temp;
				temp.printf("%u", expectedRemoteSampleNumber);
				++expectedRemoteSampleNumber;

				for (unsigned int axis = 0; axis < numAxes; ++axis)
				{
					// Extract one value from the message. A value spans at most two words in the buffer.
					uint16_t val = currentBits;
					if (bitsLeft >= receivedResolution)
					{
						bitsLeft -= receivedResolution;
						currentBits >>= receivedResolution;
					}
					else
					{
						currentBits = msg.data[dataIndex++];
						val |= currentBits << bitsLeft;
						currentBits >>= receivedResolution - bitsLeft;
						bitsLeft += 16 - receivedResolution;
					}
					val &= mask;

					// Sign-extend it
					if (val & (1u << (receivedResolution - 1)))
					{
						val |= ~mask;
					}

					// Convert it to a float number of g
					const float fVal = (float)(int16_t)val/(float)(1u << GetBitsAfterPoint(receivedResolution));

					// Append it to the buffer
					temp.catf(",%.*f", decimalPlaces, (double)fVal);
				}

				temp.cat('\n');
				f->Write(temp.c_str());
				--numSamples;
			}

			if (msg.lastPacket)
			{
				String<StringLength50> temp;
				temp.printf("Rate %u, overflows %u\n", (unsigned int)msg.actualSampleRate, numRemoteOverflows);
				f->Write(temp.c_str());
				f->Truncate();				// truncate the file in case we didn't write all the preallocated space
				f->Close();
				accelerometerFile = nullptr;
				Accelerometer *_ecv_null const acc = FindRemoteAccelerometer(src);
				if (acc != nullptr)
				{
					acc->samplingRate = (uint16_t)msg.actualSampleRate;
					acc->resolution = (uint8_t)receivedResolution;
				}
				AddRemoteAccelerometerRun(src, expectedRemoteSampleNumber);
			}
		}
	}
}

// Called when an expansion board announces itself after restarting. A collection that was running on it is lost, so finish the file instead of reporting busy forever
void Accelerometers::RemoteBoardRestarted(CanAddress src) noexcept
{
	FileStore * const f = accelerometerFile;
	if (f != nullptr && src == expectedRemoteBoardAddress)
	{
		f->Write("Board restarted before the collection was complete\n");
		f->Truncate();
		f->Close();
		accelerometerFile = nullptr;
		AddRemoteAccelerometerRun(src, 0);
	}
}

#endif

#endif

// End

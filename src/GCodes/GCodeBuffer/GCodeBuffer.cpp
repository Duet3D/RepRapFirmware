/*
 * GCodeBuffer.cpp
 *
 *  Created on: 6 Feb 2015
 *      Author: David
 */

//*************************************************************************************

#include "GCodeBuffer.h"
#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES
# include <GCodes/GCodeInput.h>
#endif
#if HAS_SBC_INTERFACE
# include <SBC/SbcInterface.h>
#endif
#include "BinaryParser.h"
#include "StringParser.h"
#include <GCodes/GCodeException.h>
#include <Platform/RepRap.h>
#include <Platform/Platform.h>
#include <Platform/Tasks.h>
#include <Movement/StepTimer.h>

// Macros to reduce the amount of explicit conditional compilation in this file
#if HAS_SBC_INTERFACE

# define PARSER_OPERATION(_x)	((isBinaryBuffer) ? (binaryParser._x) : (stringParser._x))
# define IS_BINARY_OR(_x)		((isBinaryBuffer) || (_x))
# define NOT_BINARY_AND(_x)		((!isBinaryBuffer) && (_x))
# define IF_NOT_BINARY(_x)		{ if (!isBinaryBuffer) { _x; } }

#else

# define PARSER_OPERATION(_x)	(stringParser._x)
# define IS_BINARY_OR(_x)		(_x)
# define NOT_BINARY_AND(_x)		(_x)
# define IF_NOT_BINARY(_x)		{ _x; }

#endif

// Object model table and functions
// Note: if using GCC version 7.3.1 20180622 and lambda functions are used in this table, you must compile this file with option -std=gnu++17.
// Otherwise the table will be allocate in RAM instead of flash, which wastes too much RAM.

// Macro to build a standard lambda function that includes the necessary type conversions
#define OBJECT_MODEL_FUNC(...) OBJECT_MODEL_FUNC_BODY(GCodeBuffer, __VA_ARGS__)

constexpr ObjectModelTableEntry GCodeBuffer::objectModelTable[] =
{
	// Within each group, these entries must be in alphabetical order
	// 0. inputs[] root
	{ "active",
#if SUPPORT_ASYNC_MOVES
							OBJECT_MODEL_FUNC(self->Executing()),												ObjectModelEntryFlags::liveNotPanelDue },
#else
							OBJECT_MODEL_FUNC_NOSELF(true),														ObjectModelEntryFlags::none },
#endif
	{ "axesRelative",		OBJECT_MODEL_FUNC((bool)self->machineState->axesRelative),							ObjectModelEntryFlags::none },
	{ "compatibility",		OBJECT_MODEL_FUNC(self->machineState->compatibility.ToString()),					ObjectModelEntryFlags::none },
	{ "currentFile",		OBJECT_MODEL_FUNC(self->machineState->fname),										ObjectModelEntryFlags::liveNotPanelDue },
	{ "distanceUnit",		OBJECT_MODEL_FUNC(self->GetDistanceUnits()),										ObjectModelEntryFlags::none },
	{ "drivesRelative",		OBJECT_MODEL_FUNC((bool)self->machineState->drivesRelative),						ObjectModelEntryFlags::none },
	{ "feedRate",			OBJECT_MODEL_FUNC(self->machineState->feedRate, 1),									ObjectModelEntryFlags::liveNotPanelDue },
	{ "inMacro",			OBJECT_MODEL_FUNC((bool)self->machineState->doingFileMacro),						ObjectModelEntryFlags::liveNotPanelDue },
	{ "inverseTimeMode",	OBJECT_MODEL_FUNC((bool)self->machineState->inverseTimeMode),						ObjectModelEntryFlags::none },
	{ "lineNumber",			OBJECT_MODEL_FUNC((int32_t)self->GetLineNumber()),									ObjectModelEntryFlags::liveNotPanelDue },
	{ "macroRestartable",	OBJECT_MODEL_FUNC((bool)self->machineState->macroRestartable),						ObjectModelEntryFlags::none },
	{ "motionSystem",
#if SUPPORT_ASYNC_MOVES
							OBJECT_MODEL_FUNC((int32_t)self->GetActiveQueueNumber()),							ObjectModelEntryFlags::liveNotPanelDue },
#else
							OBJECT_MODEL_FUNC_NOSELF((int32_t)0),												ObjectModelEntryFlags::none },
#endif
	{ "name",				OBJECT_MODEL_FUNC(self->codeChannel.ToString()),									ObjectModelEntryFlags::none },
	{ "selectedPlane",		OBJECT_MODEL_FUNC((int32_t)self->machineState->selectedPlane),						ObjectModelEntryFlags::none },
	{ "stackDepth",			OBJECT_MODEL_FUNC((int32_t)self->GetStackDepth()),									ObjectModelEntryFlags::none },
	{ "state",				OBJECT_MODEL_FUNC(self->GetStateText()),											ObjectModelEntryFlags::liveNotPanelDue },
	{ "volumetric",			OBJECT_MODEL_FUNC((bool)self->machineState->volumetricExtrusion),					ObjectModelEntryFlags::none },
};

constexpr uint8_t GCodeBuffer::objectModelTableDescriptor[] = { 1, 17 };

DEFINE_GET_OBJECT_MODEL_TABLE(GCodeBuffer)

const char *_ecv_array GCodeBuffer::GetStateText() const noexcept
{
	if (machineState->waitingForAcknowledgement)
	{
		return "awaitingAcknowledgement";
	}

	switch (bufferState)
	{
	case GCodeBufferState::parseNotStarted:		return IsUnused() ? "unused" : "idle";
	case GCodeBufferState::ready:				return "executing";
	case GCodeBufferState::executing:			return "waiting";
	default:									return "reading";
	}
}

bool GCodeBuffer::IsUnused() const noexcept
{
	return buffer == nullptr && bufferState == GCodeBufferState::parseNotStarted && !machineState->waitingForAcknowledgement;
}

void GCodeBuffer::ReportAsJson(OutputBuffer *buf, ObjectExplorationContext& context, const ObjectModelClassDescriptor *_ecv_null classDescriptor, uint8_t tableNumber, const char *_ecv_array filter) const THROWS(GCodeException)
{
	if (*filter == 0 && !context.ShouldIncludeNonLive() && IsUnused())
	{
		buf->cat("{}");
	}
	else
	{
		ObjectModel::ReportAsJson(buf, context, classDescriptor, tableNumber, filter);
	}
}

// Create a default GCodeBuffer
GCodeBuffer::GCodeBuffer(GCodeChannel::RawType channel, GCodeInput *_ecv_from normalIn, FileGCodeInput *_ecv_null fileIn, MessageType mt, Compatibility::RawType c) noexcept
	:
	  printFilePositionAtMacroStart(0),
	  normalInput(normalIn),
#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES
	  fileInput(fileIn),
#endif
	  responseMessageType(mt),
#if HAS_SBC_INTERFACE
	  binaryParser(*this),
#endif
	  stringParser(*this),
	  machineState(new GCodeMachineState()), whenReportDueTimerStarted(millis()), lastStatusReportType(StatusReportType::none),
	  codeChannel(channel), lastResult(GCodeResult::ok),
	  disabled(false), timerRunning(false), motionCommanded(false), hadExplicitLineNumber(false), buffer(nullptr), bufferLength(0)

#if HAS_SBC_INTERFACE
	  , isWaitingForMacro(false), isBinaryBuffer(false), invalidated(false)
#endif
{
	mutex.Create(((GCodeChannel)channel).ToString());
	machineState->compatibility = c;
	Reset();
}

// Reset it to its state after start-up
void GCodeBuffer::Reset() noexcept
{
#if HAS_SBC_INTERFACE
	if (isWaitingForMacro)
	{
		ResolveMacroRequest(true, false);
	}
#endif

	while (PopState(false)) { }

#if HAS_SBC_INTERFACE
	isBinaryBuffer = false;
	requestedMacroFile.Clear();
	macroFileClosed = false;
	isWaitingForMacro = false;
	macroFileError = macroFileEmpty = false;
	macroJustStarted = sendToSbc = messagePromptPending = messageAcknowledged = failedMacroPending = replyVoid = false;
	abortFile = false;
	abortAllFiles = false;
	machineState->lastCodeFromSbc = machineState->macroStartedByCode = false;
#endif
	cancelWait = false;
	Init();
}

// Set it up to parse another G-code
void GCodeBuffer::Init() noexcept
{
#if HAS_SBC_INTERFACE
	sendToSbc = false;
	binaryParser.Init();
#endif
	stringParser.Init();
	overflowed = timerRunning = false;
#if SUPPORT_ASYNC_MOVES
	syncState = SyncState::running;
#endif
}

// Throw away any line that we have only partly received. Binary codes are always received in one piece, so only the string parser can hold one
void GCodeBuffer::DiscardPartialLine() noexcept
{
	stringParser.DiscardPartialLine();
}

void GCodeBuffer::StartTimer() noexcept
{
	whenTimerStarted = millis();
	timerRunning = true;
}

// Delay executing this GCodeBuffer for the specified time. Return true when the timer has expired.
bool GCodeBuffer::DoDwellTime(uint32_t dwellMillis) noexcept
{
	const uint32_t now = millis();

	// Are we already in the dwell?
	if (timerRunning)
	{
		if (now - whenTimerStarted >= dwellMillis)
		{
			timerRunning = false;
			return true;
		}
		return false;
	}

	// New dwell - set it up
	StartTimer();
	return false;
}

// Return true if we should send an unsolicited status report
bool GCodeBuffer::IsReportDue() noexcept
{
	const uint32_t now = millis();

	// Are we due?
	if (now - whenReportDueTimerStarted >= UnsolicitedStatusReportInterval)
	{
		ResetReportDueTimer();
		return true;
	}
	return false;
}

// Check if this GB is waiting for temperatures to be reached
bool GCodeBuffer::IsWaitingForTemperatures() const noexcept
{
	int num;
	return GetState() == GCodeState::m109WaitForTemperature
		|| (   IsExecuting()
			&& GetCommandLetter() == 'M'
			&& ((num = GetCommandNumber()) == 109 || num == 116 || num == 190 || num == 191)
		   );
}

// Write some debug info
void GCodeBuffer::Diagnostics(const StringRef& reply) noexcept
{
	reply.lcat(codeChannel.ToString());
#if HAS_SBC_INTERFACE
	reply.cat(IsBinary() ? "* " : " ");
#else
	reply.cat(" ");
#endif
	switch (bufferState)
	{
	case GCodeBufferState::parseNotStarted:
		reply.cat("is idle");
		break;

	case GCodeBufferState::ready:
		reply.cat("is ready with \"");
		AppendFullCommand(reply);
		reply.cat('"');
		break;

	case GCodeBufferState::executing:
		reply.cat("is doing \"");
		AppendFullCommand(reply);
		reply.cat('"');
		break;

#if HAS_SBC_INTERFACE
	case GCodeBufferState::executingOnSbc:
		reply.cat("is doing \"");
		AppendFullCommand(reply);
		reply.cat("\" on the SBC");
		break;
#endif

	default:
		reply.cat("is assembling a command");
		break;
	}

	if (machineState->GetPrevious() != nullptr || machineState->GetState() != GCodeState::normal || IsDoingFileMacro()
#if SUPPORT_ASYNC_MOVES
		|| syncState != SyncState::running
#endif
	)
	{
		reply.cat(" in state(s)");
		const GCodeMachineState *_ecv_null ms = machineState;
		do
		{
			reply.catf(" %d", (int)ms->GetState());
			ms = ms->GetPrevious();
		} while (ms != nullptr);
		if (IsDoingFileMacro())
		{
			reply.cat(", running macro");
		}
#if SUPPORT_ASYNC_MOVES
		if (syncState != SyncState::running)
		{
			reply.catf(", sync state %u", (unsigned int)syncState);
		}
#endif
	}
}

// Add a character to the end
bool GCodeBuffer::Put(char c) noexcept
{
#if HAS_SBC_INTERFACE
	machineState->lastCodeFromSbc = false;
	isBinaryBuffer = false;
#endif
	return stringParser.Put(c);
}

// Decode the command in the buffer when it is complete
void GCodeBuffer::DecodeCommand() noexcept
{
	restoredCommandValid = false;
	PARSER_OPERATION(DecodeCommand());
}

// Check whether the current command is a meta command, or we are skipping a block. Return true if we are and the current line no longer needs to be processed.
bool GCodeBuffer::CheckMetaCommand(const StringRef& reply) THROWS(GCodeException)
{
	return NOT_BINARY_AND(stringParser.CheckMetaCommand(reply));
}

#if HAS_SBC_INTERFACE

// Add an entire binary G-Code, overwriting any existing content
// CAUTION! This may be called with the task scheduler suspended, so don't do anything that might block or take more than a few microseconds to execute
void GCodeBuffer::PutBinary(const uint32_t *data, size_t len) noexcept
{
	restoredCommandValid = false;
	machineState->lastCodeFromSbc = true;
	isBinaryBuffer = true;
	macroJustStarted = replyVoid = false;
	binaryParser.Put(data, len);
}

void GCodeBuffer::AllocateBinaryBuffer() noexcept
{
	buffer = static_cast<char *>(Tasks::AllocPermanent(MaxGCodeBinaryLength, std::align_val_t(4)));
	bufferLength = MaxGCodeBinaryLength;
}

#endif

// Add an entire G-Code, overwriting any existing content
void GCodeBuffer::PutAndDecode(const char *_ecv_array str, size_t len) noexcept
{
	restoredCommandValid = false;
#if HAS_SBC_INTERFACE
	machineState->lastCodeFromSbc = false;
	isBinaryBuffer = false;
#endif
	stringParser.PutAndDecode(str, len);
}

// Add a null-terminated string, overwriting any existing content
void GCodeBuffer::PutAndDecode(const char *_ecv_array str) noexcept
{
	restoredCommandValid = false;
#if HAS_SBC_INTERFACE
	machineState->lastCodeFromSbc = false;
	isBinaryBuffer = false;
#endif
	stringParser.PutAndDecode(str);
}

void GCodeBuffer::StartNewFile(const char *_ecv_array filename) noexcept
{
	machineState->fname.Assign(filename);
#if HAS_SBC_INTERFACE
	machineState->SetFileExecuting();
#endif
	machineState->lineNumber = 0;						// reset line numbering when M32 is run
	IF_NOT_BINARY(stringParser.StartNewFile());
}

// Called when we reach the end of the file we are reading from. Return true if there is a line waiting to be processed.
bool GCodeBuffer::FileEnded() noexcept
{
	return NOT_BINARY_AND(stringParser.FileEnded());
}

char GCodeBuffer::GetCommandLetter() const noexcept
{
	return (restoredCommandValid) ? restoredCommandLetter : PARSER_OPERATION(GetCommandLetter());
}

bool GCodeBuffer::HasCommandNumber() const noexcept
{
	return (restoredCommandValid) ? restoredHasCommandNumber : PARSER_OPERATION(HasCommandNumber());
}

int GCodeBuffer::GetCommandNumber() const noexcept
{
	return (restoredCommandValid) ? restoredCommandNumber : PARSER_OPERATION(GetCommandNumber());
}

void GCodeBuffer::GetCompleteParameters(const StringRef& str) THROWS(GCodeException)
{
	PARSER_OPERATION(GetCompleteParameters(str));
}

int8_t GCodeBuffer::GetCommandFraction() const noexcept
{
	return (restoredCommandValid) ? restoredCommandFraction : PARSER_OPERATION(GetCommandFraction());
}

#if SUPPORT_ASYNC_MOVES

// Copy the entire file state from the other GCode buffer to ourselves. Called to copy the state of the File stream to File2.
void GCodeBuffer::ForkFrom(const GCodeBuffer& other) noexcept
{
	GCodeMachineState *ms = other.machineState->ForkChain();
	std::swap(ms, machineState);

	// We should have a single old MachineState object, but to avoid memory leaks allow for the possibility of having a chain
	while (ms != nullptr)
	{
		GCodeMachineState *const msToDelete = ms;
		ms = ms->GetPrevious();
		delete msToDelete;
	}

	printFilePositionAtMacroStart = other.printFilePositionAtMacroStart;
	GetVariables().AssignFrom(other.GetVariables());

# if HAS_SBC_INTERFACE
	if (!isBinaryBuffer && !reprap.UsingSbcInterface())
# endif
	{
		machineState->fileState.Seek(other.GetJobFilePosition());
		GetFileInput()->Reset(machineState->fileState);
		stringParser.StartNewFile();
	}
# if HAS_SBC_INTERFACE
	SetSbcJobFilePosition(noFilePosition);			// we have no position in this job until the SBC sends our first command
# endif
}

// Determine whether this input channel is at a strictly later point than the other one
bool GCodeBuffer::IsLaterThan(const GCodeBuffer& other) const noexcept
{
	unsigned int ourDepth = GetStackDepth();
	if (ourDepth == 0 && !machineState->DoingFile())
	{
		// This input is not executing from file, so treat it as having advanced past any sync points already
		return true;
	}

	unsigned int otherDepth = other.GetStackDepth();
	const GCodeMachineState *ourState = machineState;
	const GCodeMachineState *otherState = other.machineState;
	while (ourDepth > otherDepth)
	{
		ourState = ourState->GetPrevious();
		--ourDepth;
	}
	while (otherDepth > ourDepth)
	{
		otherState = otherState->GetPrevious();
		--otherDepth;
	}

	bool oursIsLater = false;
	while (ourState != nullptr)
	{
		// A state has no file position until its first command has been read, so a macro that has just been started counts as being at its beginning
		const FilePosition ourPos = (ourState->fpos == noFilePosition) ? 0 : ourState->fpos;
		const FilePosition otherPos = (otherState->fpos == noFilePosition) ? 0 : otherState->fpos;
		if (ourPos > otherPos)
		{
			oursIsLater = true;
		}
		else if (ourPos < otherPos)
		{
			oursIsLater = false;
		}
		otherState = otherState->GetPrevious();
		ourState = ourState->GetPrevious();
	}

	return oursIsLater;
}

#endif

// Set the line number, if we are at the top level of the stack excluding any local pushes
void GCodeBuffer::SetExplicitLineNumber(uint32_t ln) noexcept
{
	if (CurrentFileMachineState().GetPrevious() == nullptr)
	{
		receivedLineNumber = ln; hadExplicitLineNumber = true;
	}
}

// Clear the line number, if we are at the top level of the stack excluding any local pushes
void GCodeBuffer::ClearExplicitLineNumber() noexcept
{
	if (CurrentFileMachineState().GetPrevious() == nullptr)
	{
		hadExplicitLineNumber = false;
	}
}

// Return true if the command we have just completed was the last command in the line of GCode.
// If the command was or called a macro then there will be no command in the buffer, so we must return true for this case also.
bool GCodeBuffer::IsLastCommand() const noexcept
{
	return IS_BINARY_OR((bufferState != GCodeBufferState::ready && bufferState != GCodeBufferState::executing) || stringParser.IsLastCommand());
}

bool GCodeBuffer::ContainsExpression() const noexcept
{
	return PARSER_OPERATION(ContainsExpression());
}

// Is a character present?
bool GCodeBuffer::Seen(char c) noexcept
{
	return PARSER_OPERATION(Seen(c));
}

ParameterLettersBitmap GCodeBuffer::AllParameters() const noexcept
{
	return PARSER_OPERATION(AllParameters());
}

// Test for character present, throw error if not
void GCodeBuffer::MustSee(char c) THROWS(GCodeException)
{
	if (!Seen(c))
	{
		throw GCodeException(this, -1, "missing parameter '%c'", (uint32_t)c);
	}
}

// Test for one of two characters present, throw error if not saying that the first one is missing
char GCodeBuffer::MustSee(char c1, char c2) THROWS(GCodeException)
{
	if (Seen(c1)) { return c1; }
	if (Seen(c2)) { return c2; }
	throw GCodeException(this, -1, "missing parameter '%c'", (uint32_t)c1);
}

// Get a float after a key letter
float GCodeBuffer::GetFValue() THROWS(GCodeException)
{
	return PARSER_OPERATION(GetFValue());
}

// Get a float after a key letter and check that it is greater then zero
float GCodeBuffer::GetPositiveFValue() THROWS(GCodeException)
{
	const int column =
#if HAS_SBC_INTERFACE
						(isBinaryBuffer) ? -1 :
#endif
							stringParser.GetColumn();
	const float val = GetFValue();
	if (val > 0.0) { return val; }
	throw GCodeException(this, column, "value must be greater than zero");
}

// Get a float after a key letter and check that it is greater than or equal to zero
float GCodeBuffer::GetNonNegativeFValue() THROWS(GCodeException)
{
	const int column =
#if HAS_SBC_INTERFACE
						(isBinaryBuffer) ? -1 :
#endif
							stringParser.GetColumn();
	const float val = GetFValue();
	if (val >= 0.0) { return val; }
	throw GCodeException(this, column, "value must be not less than zero");
}

float GCodeBuffer::GetLimitedFValue(char c, float minValue, float maxValue) THROWS(GCodeException)
{
	MustSee(c);
	const int column =
#if HAS_SBC_INTERFACE
						(isBinaryBuffer) ? -1 :
#endif
							stringParser.GetColumn();
	const float ret = GetFValue();
	if (ret < minValue) { throw GCodeException(this, column, "parameter '%c' too low", (uint32_t)c); }
	if (ret > maxValue) { throw GCodeException(this, column, "parameter '%c' too high", (uint32_t)c); }
	return ret;
}

// Get a distance or coordinate and convert it from inches to mm if necessary
float GCodeBuffer::GetDistance() THROWS(GCodeException)
{
	return ConvertDistance(GetFValue());
}

// Get a speed in mm/min mm/sec and convert it to mm/step_clock
float GCodeBuffer::GetSpeedFromMm(bool useSeconds) THROWS(GCodeException)
{
	return ConvertSpeedFromMm(GetFValue(), useSeconds);
}

// Get an acceleration in mm/sec^2 and convert it to mm/step_clock^2
float GCodeBuffer::GetAcceleration() THROWS(GCodeException)
{
	return ConvertAcceleration(GetFValue());
}

// Get an integer after a key letter
int32_t GCodeBuffer::GetIValue() THROWS(GCodeException)
{
	return PARSER_OPERATION(GetIValue());
}

// Get an integer with limit checking
int32_t GCodeBuffer::GetLimitedIValue(char c, int32_t minValue, int32_t maxValue) THROWS(GCodeException)
{
	MustSee(c);
	const int32_t ret = GetIValue();
	if (ret < minValue)
	{
		throw GCodeException(this, -1, "parameter '%c' too low", (uint32_t)c);
	}
	if (ret > maxValue)
	{
		throw GCodeException(this, -1, "parameter '%c' too high", (uint32_t)c);
	}
	return ret;
}

// Get an unsigned integer value
uint32_t GCodeBuffer::GetUIValue() THROWS(GCodeException)
{
	return PARSER_OPERATION(GetUIValue());
}

// Get an unsigned integer value, throw if >= limit or the parameter letter is not seen
uint32_t GCodeBuffer::GetLimitedUIValue(char c, uint32_t minValue, uint32_t maxValuePlusOne) THROWS(GCodeException)
{
	MustSee(c);
	const uint32_t ret = GetUIValue();
	if (ret < minValue)
	{
		throw GCodeException(this, -1, "parameter '%c' too low", (uint32_t)c);
	}
	if (ret >= maxValuePlusOne)
	{
		throw GCodeException(this, -1, "parameter '%c' too high", (uint32_t)c);
	}
	return ret;
}

// Get an IP address quad after a key letter
void GCodeBuffer::GetIPAddress(IPAddress& returnedIp) THROWS(GCodeException)
{
	PARSER_OPERATION(GetIPAddress(returnedIp));
}

// Get a MAC address sextet after a key letter
void GCodeBuffer::GetMacAddress(MacAddress& mac) THROWS(GCodeException)
{
	PARSER_OPERATION(GetMacAddress(mac));
}

// Get a string with no preceding key letter
void GCodeBuffer::GetUnprecedentedString(const StringRef& str, bool allowEmpty) THROWS(GCodeException)
{
	PARSER_OPERATION(GetUnprecedentedString(str, allowEmpty));
}

// Get and copy a quoted string
void GCodeBuffer::GetQuotedString(const StringRef& str, bool allowEmpty) THROWS(GCodeException)
{
	PARSER_OPERATION(GetQuotedString(str, allowEmpty));
}

// Get and copy a string which may or may not be quoted
void GCodeBuffer::GetPossiblyQuotedString(const StringRef& str, bool allowEmpty) THROWS(GCodeException)
{
	PARSER_OPERATION(GetPossiblyQuotedString(str, allowEmpty));
}

void GCodeBuffer::GetReducedString(const StringRef& str) THROWS(GCodeException)
{
	// In order to handle string expressions here we first get a quoted string, then we reduce it
	PARSER_OPERATION(GetQuotedString(str, false));
	char *_ecv_array q = str.Pointer();
	const char *_ecv_array p = q;
	while (*p != 0)
	{
		const char c = *p++;
		if (c != '-' && c != '_' && c != ' ')
		{
			*q++ = (char)tolower(c);
		}
	}
	*q = 0;
}

// Get a colon-separated list of floats after a key letter
void GCodeBuffer::GetFloatArray(float arr[], size_t& length, bool doPad) THROWS(GCodeException)
{
	const size_t maxLength = length;
	PARSER_OPERATION(GetFloatArray(arr, length));
	// If there is one entry and doPad is true, fill the rest of the array with the first entry.
	if (doPad && length == 1)
	{
		while (length < maxLength)
		{
			arr[length++] = arr[0];
		}
	}
}

// Get a :-separated list of ints after a key letter
void GCodeBuffer::GetIntArray(int32_t arr[], size_t& length, bool doPad) THROWS(GCodeException)
{
	const size_t maxLength = length;
	PARSER_OPERATION(GetIntArray(arr, length));
	// If there is one entry and doPad is true, fill the rest of the array with the first entry.
	if (doPad && length == 1)
	{
		while (length < maxLength)
		{
			arr[length++] = arr[0];
		}
	}
}

// Get a :-separated list of unsigned ints after a key letter
void GCodeBuffer::GetUnsignedArray(uint32_t arr[], size_t& length, bool doPad) THROWS(GCodeException)
{
	const size_t maxLength = length;
	PARSER_OPERATION(GetUnsignedArray(arr, length));
	// If there is one entry and doPad is true, fill the rest of the array with the first entry.
	if (doPad && length == 1)
	{
		while (length < maxLength)
		{
			arr[length++] = arr[0];
		}
	}
}

// Get a :-separated list of unsigned ints after a key letter, throw if any is outside limits
void GCodeBuffer::GetLimitedUnsignedArray(char c, uint32_t arr[], size_t& length, uint32_t maxValuePlusOne, bool doPad) THROWS(GCodeException)
{
	MustSee(c);
	GetUnsignedArray(arr, length, doPad);
	for (size_t i = 0; i < length; i++)
	{
		if (arr[i] >= maxValuePlusOne)
		{
			throw GCodeException(this, -1, "parameter '%c' too high", (uint32_t)c);
		}
	}
}

// Get a :-separated list of floats after a key letter, throw if any is outside limits
void GCodeBuffer::GetLimitedFloatArray(char c, float arr[], size_t& length, float minValue, float maxValue, bool doPad) THROWS(GCodeException)
{
	MustSee(c);
	GetFloatArray(arr, length, doPad);
	for (size_t i = 0; i < length; i++)
	{
		if (arr[i] < minValue)
		{
			throw GCodeException(this, -1, "parameter '%c' too low", (uint32_t)c);
		}
		if (arr[i] > maxValue)
		{
			throw GCodeException(this, -1, "parameter '%c' too high", (uint32_t)c);
		}
	}
}

// Get a string array after a key letter
ExpressionValue GCodeBuffer::GetExpression() THROWS(GCodeException)
{
	return PARSER_OPERATION(GetExpression());
}

// Get an unsigned integer or a string after a key letter returning true if a string was found, false if an unsigned integer was found
bool GCodeBuffer::GetStringOrUIValue(uint32_t& ival, const StringRef& str) THROWS(GCodeException)
{
	return PARSER_OPERATION(GetStringOrUIValue(ival, str));
}

// Get a :-separated list of drivers after a key letter
void GCodeBuffer::GetDriverIdArray(DriverId arr[], size_t& length) THROWS(GCodeException)
{
	PARSER_OPERATION(GetDriverIdArray(arr, length));
}

#if SUPPORT_CAN_EXPANSION

// Get a CAN address.
CanAddress GCodeBuffer::GetCanAddress(char c, bool allowOwnAddress, bool allowFirmareUpdateAdress) THROWS(GCodeException)
{
	const uint32_t addr = GetLimitedUIValue(c, (allowFirmareUpdateAdress) ? CanId::MaxCanAddress + 1 : CanId::Exp3HCFirmwareUpdateAddress);
	if (!allowOwnAddress && addr == CanInterface::GetCanAddress())
	{
		throw GCodeException(this, -1, "parameter '%c' may not be own CAN address", (uint32_t)c);
	}
	return (CanAddress)addr;;
}

#endif

	// If the specified parameter character is found, fetch 'value' and set 'seen'. Otherwise leave val and seen alone.
bool GCodeBuffer::TryGetFValue(char c, float& val, bool& seen) THROWS(GCodeException)
{
	const bool ret = Seen(c);
	if (ret)
	{
		val = GetFValue();
		seen = true;
	}
	return ret;
}

// If the specified parameter character is found, fetch 'value' and set 'seen'. Otherwise leave val and seen alone.
bool GCodeBuffer::TryGetIValue(char c, int32_t& val, bool& seen) THROWS(GCodeException)
{
	const bool ret = Seen(c);
	if (ret)
	{
		val = GetIValue();
		seen = true;
	}
	return ret;
}

// Try to get a signed integer value, throw if outside limits
bool GCodeBuffer::TryGetLimitedIValue(char c, int32_t& val, bool& seen, int32_t minValue, int32_t maxValue) THROWS(GCodeException)
{
	if (Seen(c))
	{
		val = GetLimitedIValue(c, minValue, maxValue);
		seen = true;
		return true;
	}
	return false;
}

bool GCodeBuffer::TryGetNonNegativeFValue(char c, float& val, bool& seen) THROWS(GCodeException)
{
	if (Seen(c))
	{
		val = GetNonNegativeFValue();
		seen = true;
		return true;
	}
	return false;
}

bool GCodeBuffer::TryGetPositiveFValue(char c, float& val, bool& seen) THROWS(GCodeException)
{
	if (Seen(c))
	{
		val = GetPositiveFValue();
		seen = true;
		return true;
	}
	return false;
}


bool GCodeBuffer::TryGetLimitedFValue(char c, float& val, bool& seen, float minValue, float maxValue) THROWS(GCodeException)
{
	if (Seen(c))
	{
		val = GetLimitedFValue(c, minValue, maxValue);
		seen = true;
		return true;
	}
	return false;
}

// If the specified parameter character is found, fetch 'value' and set 'seen'. Otherwise leave val and seen alone.
bool GCodeBuffer::TryGetUIValue(char c, uint32_t& val, bool& seen) THROWS(GCodeException)
{
	const bool ret = Seen(c);
	if (ret)
	{
		val = GetUIValue();
		seen = true;
	}
	return ret;
}

// Try to get an unsigned integer value, throw if >= limit
bool GCodeBuffer::TryGetLimitedUIValue(char c, uint32_t& val, bool& seen, uint32_t maxValuePlusOne) THROWS(GCodeException)
{
	if (Seen(c))
	{
		val = GetLimitedUIValue(c, maxValuePlusOne);
		seen = true;
		return true;
	}
	return false;
}

// Try to get an unsigned integer value, throw if outside limits
bool GCodeBuffer::TryGetLimitedUIValue(char c, uint32_t& val, bool& seen, uint32_t minValue, uint32_t maxValuePlusOne) THROWS(GCodeException)
{
	if (Seen(c))
	{
		val = GetLimitedUIValue(c, minValue, maxValuePlusOne);
		seen = true;
		return true;
	}
	return false;
}

// If the specified parameter character is found, fetch 'value' as a Boolean and set 'seen'. Otherwise leave val and seen alone.
bool GCodeBuffer::TryGetBValue(char c, bool& val, bool& seen) THROWS(GCodeException)
{
	const bool ret = Seen(c);
	if (ret)
	{
		val = GetIValue() > 0;
		seen = true;
	}
	return ret;
}

// Try to get an int array exactly 'numVals' long after parameter letter 'c'.
// If the wrong number of values is provided, generate an error message and return true.
// Else set 'seen' if we saw the letter and value, and return false.
bool GCodeBuffer::TryGetUIArray(char c, size_t numVals, uint32_t vals[], bool& seen, bool doPad) THROWS(GCodeException)
{
	if (Seen(c))
	{
		size_t count = numVals;
		GetUnsignedArray(vals, count, doPad);
		if (count == numVals)
		{
			seen = true;
			return true;
		}

		ThrowGCodeException("Wrong number of values in array, expected %u", (uint32_t)numVals);
	}
	return false;
}

// Try to get a float array exactly 'numVals' long after parameter letter 'c'.
// If the wrong number of values is provided, generate an error message and return true.
// Else set 'seen' if we saw the letter and value, and return false.
bool GCodeBuffer::TryGetFloatArray(char c, size_t numVals, float vals[], bool& seen, bool doPad) THROWS(GCodeException)
{
	if (Seen(c))
	{
		size_t count = numVals;
		GetFloatArray(vals, count, doPad);
		if (count == numVals)
		{
			seen = true;
			return true;
		}
		ThrowGCodeException("Wrong number of values in array, expected %u", (uint32_t)numVals);
	}
	return false;
}

// Try to get a quoted string after parameter letter.
// If we found it then set 'seen' true and return true, else leave 'seen' alone and return false
bool GCodeBuffer::TryGetQuotedString(char c, const StringRef& str, bool& seen, bool allowEmpty) THROWS(GCodeException)
{
	if (Seen(c))
	{
		seen = true;
		GetQuotedString(str, allowEmpty);
		return true;
	}
	return false;
}

// Try to get a non-empty string, which may be quoted, after parameter letter.
// If we found it then set 'seen' true and return true, else leave 'seen' alone and return false
bool GCodeBuffer::TryGetPossiblyQuotedString(char c, const StringRef& str, bool& seen) THROWS(GCodeException)
{
	if (Seen(c))
	{
		seen = true;
		GetPossiblyQuotedString(str);
		return true;
	}
	return false;
}

// Get a PWM frequency
PwmFrequency GCodeBuffer::GetPwmFrequency() THROWS(GCodeException)
{
	return (PwmFrequency)constrain<uint32_t>(GetUIValue(), 1, 65535);
}

// Get a PWM value. If may be in the old style 0..255 in which case convert it to be in the range 0.0..1.0
float GCodeBuffer::GetPwmValue() THROWS(GCodeException)
{
	float v = GetFValue();
	if (v > 1.0)
	{
		v = v/255.0;
	}
	return constrain<float>(v, 0.0, 1.0);
}

// Get a driver ID
DriverId GCodeBuffer::GetDriverId() THROWS(GCodeException)
{
	return PARSER_OPERATION(GetDriverId());
}

bool GCodeBuffer::IsIdle() const noexcept
{
	return bufferState != GCodeBufferState::ready && bufferState != GCodeBufferState::executing;
}

bool GCodeBuffer::IsCompletelyIdle() const noexcept
{
	return GetState() == GCodeState::normal && IsIdle();
}

void GCodeBuffer::SetFinished(bool f) noexcept
{
	if (f)
	{
#if HAS_SBC_INTERFACE
		sendToSbc = false;
#endif
		LatestMachineState().firstCommandAfterRestart = false;
		PARSER_OPERATION(SetFinished());
	}
	else
	{
		bufferState = GCodeBufferState::executing;
	}
}

void GCodeBuffer::Disable() noexcept
{
	disabled = true;
}

void GCodeBuffer::Enable(uint32_t arg) noexcept
{
	IF_NOT_BINARY(stringParser.SetCommsProperties(arg));
	disabled = false;
}

// Get the original machine state before we pushed anything
GCodeMachineState& GCodeBuffer::OriginalMachineState() const noexcept
{
	GCodeMachineState *ms = machineState;
	while (ms->GetPrevious() != nullptr)
	{
		ms = _ecv_not_null(ms->GetPrevious());
	}
	return *ms;
}

GCodeMachineState& GCodeBuffer::CurrentFileMachineState() const noexcept
{
	GCodeMachineState *ms = machineState;
	while (ms->localPush && ms->GetPrevious() != nullptr)
	{
		ms = _ecv_not_null(ms->GetPrevious());
	}
	return *ms;
}

// Return true if all GCodes machine states on the stack are 'normal'
bool GCodeBuffer::AllStatesNormal() const noexcept
{
	for (const GCodeMachineState *_ecv_null ms = machineState; ms != nullptr; ms = ms->GetPrevious())
	{
		if (ms->GetState() != GCodeState::normal)
		{
			return false;
		}
	}
	return true;
}

// Convert from inches to mm if necessary
float GCodeBuffer::ConvertDistance(float distance) const noexcept
{
	return (UsingInches()) ? distance * InchToMm : distance;
}

// Convert from mm to inches if necessary
float GCodeBuffer::InverseConvertDistance(float distance) const noexcept
{
	return (UsingInches()) ? distance/InchToMm : distance;
}

// Convert speed from mm/min or inches/min to mm per step clock
float GCodeBuffer::ConvertSpeed(float speed, bool convertInches) const noexcept
{
	return speed * ((convertInches && UsingInches()) ? InchToMm/(StepClockRate * iMinutesToSeconds) : 1.0/(StepClockRate * iMinutesToSeconds));
}

const char *_ecv_array GCodeBuffer::GetDistanceUnits() const noexcept
{
	return (UsingInches()) ? "in" : "mm";
}

// Return the  current stack depth
unsigned int GCodeBuffer::GetStackDepth() const noexcept
{
	unsigned int depth = 0;
	for (const GCodeMachineState *_ecv_null m1 = machineState; m1->GetPrevious() != nullptr; m1 = m1->GetPrevious())
	{
		++depth;
	}
	return depth;
}

// Push state returning true if successful (i.e. stack not overflowed)
bool GCodeBuffer::PushState(bool withinSameFile) noexcept
{
	// Check the current stack depth
	if (GetStackDepth() >= MaxStackDepth)
	{
		return false;
	}

	machineState = new GCodeMachineState(*machineState, withinSameFile);
	if (!withinSameFile)
	{
		SaveInvokingCommand();
	}
	reprap.InputsUpdated();
	return true;
}

// Remember in the newly-pushed macro frame which command invoked it, so that RestoreInvokingCommand can reinstate it when the frame is popped.
// Use our own getters so that a still-active restored command (from an enclosing macro) is carried through nested macros
void GCodeBuffer::SaveInvokingCommand() noexcept
{
	machineState->savedCommandLetter = GetCommandLetter();
	machineState->savedCommandNumber = GetCommandNumber();
	machineState->savedCommandFraction = GetCommandFraction();
	machineState->savedHasCommandNumber = HasCommandNumber();
}

// Reinstate the command that invoked a macro frame after that frame has been popped. The command getters return these values until the next
// command is parsed, which covers both parsers since the binary parser otherwise reports the macro's last command from the code header
void GCodeBuffer::RestoreInvokingCommand(const GCodeMachineState& ms) noexcept
{
	restoredCommandLetter = ms.savedCommandLetter;
	restoredCommandNumber = ms.savedCommandNumber;
	restoredCommandFraction = ms.savedCommandFraction;
	restoredHasCommandNumber = ms.savedHasCommandNumber;
	restoredCommandValid = true;
}

// Pop state returning true if successful (i.e. no stack underrun)
bool GCodeBuffer::PopState(bool withinSameFile) noexcept
{
	bool poppedFileState;
	do
	{
		GCodeMachineState * const ms = machineState;
		if (ms->GetPrevious() == nullptr)
		{
			ms->messageAcknowledged = false;			// avoid getting stuck in a loop trying to pop
			ms->waitingForAcknowledgement = false;
			return false;
		}

		poppedFileState = !ms->localPush;
		if (poppedFileState)
		{
			RestoreInvokingCommand(*ms);
		}
		machineState = ms->Pop();						// get the previous state and copy down any error message
		delete ms;
	} while (!withinSameFile && !poppedFileState);
	IF_NOT_BINARY(stringParser.ResetIndentationAfterPop());

	reprap.InputsUpdated();
	return true;
}

// Abort execution of any files or macros being executed
// We now avoid popping the state if we were not executing from a file, so that if DWC or PanelDue is used to jog the axes before they are homed, we don't report stack underflow.
void GCodeBuffer::AbortFile(bool abortAll) noexcept
{
	if (machineState->DoingFile())
	{
		do
		{
			if (machineState->DoingFile())
			{
#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES
# if HAS_SBC_INTERFACE
				if (!reprap.UsingSbcInterface())
# endif
				{
					fileInput->Reset(machineState->fileState);
				}
#endif
				machineState->CloseFile();
			}
		} while (PopState(false) && abortAll);

#if HAS_SBC_INTERFACE
		// Notify the SBC about the file(s) being closed
		if (reprap.UsingSbcInterface())
		{
			abortAllFiles = abortAll;		// set this one first, because the SBC task acts on abortFile as soon as it is set
			abortFile = true;
			macroJustStarted = false;		// a macro that has just been started is closed too, so the next reply of the code below it is not a push message
		}
#endif
	}
}

// This is called on a fileGCode when we stop a print. It closes the file and re-initialises the buffer.
void GCodeBuffer::ClosePrintFile() noexcept
{
#if HAS_SBC_INTERFACE
	if (reprap.UsingSbcInterface())
	{
		FileId printFileId = OriginalMachineState().fileId;
		if (printFileId != NoFileId)
		{
			for (GCodeMachineState *ms = machineState; ms != nullptr; ms = ms->GetPrevious())
			{
				if (ms->fileId == printFileId)
				{
					ms->fileId = NoFileId;
					ms->fname.Assign(nullptr);
				}
			}
		}
	}
	else
#endif
	{
#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES
		FileData& fileBeingPrinted = OriginalMachineState().fileState;
		if (fileBeingPrinted.IsLive())
		{
			GetFileInput()->Reset(fileBeingPrinted);
			for (GCodeMachineState *ms = machineState; ms != nullptr; ms = ms->GetPrevious())
			{
				if (ms->fileState == fileBeingPrinted)
				{
					ms->fileState.Close();
					ms->fname.Assign(nullptr);
				}
			}
		}
#endif
	}
}

#if HAS_SBC_INTERFACE

void GCodeBuffer::SetFileFinished() noexcept
{
	FileId macroFileId = NoFileId, printFileId = OriginalMachineState().fileId;
	for (GCodeMachineState *ms = machineState; ms != nullptr; ms = ms->GetPrevious())
	{
		if (macroFileId == NoFileId && ms->fileId != NoFileId && ms->fileId != printFileId && !ms->fileFinished)
		{
			// Get the next macro file being executed
			macroFileId = ms->fileId;
		}

		if (macroFileId != NoFileId)
		{
			if (ms->fileId == macroFileId)
			{
				// Flag it (and following machine states) as finished
				ms->fileFinished = true;
			}
			else
			{
				break;
			}
		}
	}

	if (macroFileId != NoFileId)
	{
		reprap.GetSbcInterface().EventOccurred();
	}
}

void GCodeBuffer::SetPrintFinished() noexcept
{
	FileId printFileId = OriginalMachineState().fileId;
	if (printFileId != NoFileId)
	{
		for (GCodeMachineState *ms = machineState; ms != nullptr; ms = ms->GetPrevious())
		{
			if (ms->fileId == printFileId)
			{
				// Mark machine states executing the print file as finished
				ms->fileFinished = true;
			}
		}
		reprap.GetSbcInterface().EventOccurred();
	}
	printFilePositionAtMacroStart = noFilePosition;
}

// This is only called when using the SBC interface and returns if the macro file could be opened
bool GCodeBuffer::RequestMacroFile(const char *filename, bool fromCode) noexcept
{
	if (!reprap.GetSbcInterface().IsConnected())
	{
		// Don't wait for a macro file if no SBC is connected
		return false;
	}

	// Request the macro file from the SBC
	MutexLocker lock(mutex);								// the SBC task reads the request while holding this mutex
	macroJustStarted = false;
	macroFileError = macroFileEmpty = false;
	machineState->macroStartedByCode = fromCode;
	requestedMacroFile.copy(filename);

	// There is no need to block the main task if daemon.g is requested.
	// If it doesn't exist, DSF will simply close the virtual file again
	if (GetChannel() != GCodeChannel::Daemon || machineState->doingFileMacro)
	{
		// Wait for a response (but not forever)
		isWaitingForMacro = true;
		lock.Release();										// don't keep a lock of our own while waiting for the SBC
		reprap.GetSbcInterface().EventOccurred(true);
		if (!macroSemaphore.Take(SbcMaxRequestTime))
		{
			isWaitingForMacro = false;
			if (!macroSemaphore.Take(0))		// a reply that came in before the flag was cleared still answers this request
			{
				reprap.GetPlatform().MessageF(ErrorMessage, "Timeout while waiting for macro file %s (channel %s)\n", filename, GetChannel().ToString());
				return false;
			}
		}
	}

	// When we get here we expect the SBC interface to have set the variables above for us
	if (!macroFileError)
	{
		macroJustStarted = true;
		return true;
	}
	return false;
}

void GCodeBuffer::ResolveMacroRequest(bool hadError, bool isEmpty) noexcept
{
	macroFileError = hadError;
	macroFileEmpty = !hadError && isEmpty;
	isWaitingForMacro = false;
	macroSemaphore.Give();
}

void GCodeBuffer::MacroFileClosed() noexcept
{
	machineState->CloseFile();
	macroJustStarted = false;
	macroFileClosed = true;
#if HAS_SBC_INTERFACE
	if (IsBinary())
	{
		// File position of the last code is no longer valid when we get here, reset it
		binaryParser.SetFilePosition(IsFileChannel() && OriginalMachineState().DoingFile() ? printFilePositionAtMacroStart : noFilePosition);
	}
	reprap.GetSbcInterface().EventOccurred();
#endif
}

#endif

// Tell this input source that any message it sent and is waiting on has been acknowledged
// Allow for the possibility that the source may have started running a macro since it started waiting
void GCodeBuffer::MessageAcknowledged(bool cancelled, bool shouldAbort, uint32_t seq, ExpressionValue rslt) noexcept
{
	for (GCodeMachineState *_ecv_null ms = machineState; ms != nullptr; ms = ms->GetPrevious())
	{
		if (ms->waitingForAcknowledgement && (seq == ms->msgBoxSeq || seq == 0 || ms->msgBoxSeq == 0))
		{
			ms->waitingForAcknowledgement = false;
			ms->messageAcknowledged = true;
			ms->messageShouldAbort = cancelled && shouldAbort;
			m291Result = rslt;
			if (cancelled)
			{
				lastResult = GCodeResult::m291Cancelled;
			}
#if HAS_SBC_INTERFACE
			messageAcknowledged = !(cancelled && shouldAbort) || !ms->DoingFile();
			reprap.GetSbcInterface().EventOccurred();
#endif
		}
	}
}

MessageType GCodeBuffer::GetResponseMessageType() const noexcept
{
#if HAS_SBC_INTERFACE
	if (machineState->lastCodeFromSbc)
	{
		return (MessageType)((1u << codeChannel.ToBaseType()) | BinaryCodeReplyFlag);
	}
#endif
	return responseMessageType;
}

FilePosition GCodeBuffer::GetJobFilePosition() const noexcept
{
	return (IsFileChannel() && !IsDoingFileMacro()) ? PARSER_OPERATION(GetFilePosition()) : noFilePosition;
}

// Return the current position of the file being printed in bytes.
// May return noFilePosition if allowNoFilePos is true
FilePosition GCodeBuffer::GetPrintingFilePosition(bool allowNoFilePos) const noexcept
{
#if HAS_SBC_INTERFACE
	if (!reprap.UsingSbcInterface())
#endif
	{
#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES
		const FileData& fileBeingPrinted = OriginalMachineState().fileState;
		if (!fileBeingPrinted.IsLive())
		{
			return allowNoFilePos ? noFilePosition : 0;
		}
#endif
	}

#if HAS_SBC_INTERFACE
	if (allowNoFilePos && IsBinary() && !IsDoingFileMacro() && IsCompletelyIdle())
	{
		// The binary parser still holds the position of the last command, which has been executed, and only the SBC knows where the next one starts.
		// A pause that resumed from here would execute that command again. The position is not cleared when the command finishes because job.filePosition, M27 and the print progress still report it
		return noFilePosition;
	}
#endif

#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES || HAS_SBC_INTERFACE
	const FilePosition pos = IsDoingFileMacro()
			  ? printFilePositionAtMacroStart					// the position before we started executing the macro
				: GetJobFilePosition();							// the actual position
	return (pos != noFilePosition || allowNoFilePos) ? pos : 0;
#else
	return allowNoFilePos ? noFilePosition : 0;
#endif
}

void GCodeBuffer::SavePrintingFilePosition() noexcept
{
	printFilePositionAtMacroStart = PARSER_OPERATION(GetFilePosition());
}

void GCodeBuffer::WaitForAcknowledgement(uint32_t seq) noexcept
{
	machineState->WaitForAcknowledgement(seq);
#if HAS_SBC_INTERFACE
	if (reprap.UsingSbcInterface())
	{
		messagePromptPending = true;
	}
#endif
}

#if HAS_MASS_STORAGE

bool GCodeBuffer::OpenFileToWrite(const char *_ecv_array directory, const char *_ecv_array fileName, const FilePosition size, const bool binaryWrite, const uint32_t fileCRC32) noexcept
{
	if (NOT_BINARY_AND(stringParser.OpenFileToWrite(directory, fileName, size, binaryWrite, fileCRC32)))
	{
		normalInput->SetWritingFile(true);
		normalInput->NoteFileUpload(directory, fileName);
		return true;
	}
	return false;
}

bool GCodeBuffer::IsWritingFile() const noexcept
{
	return NOT_BINARY_AND(stringParser.IsWritingFile());
}

void GCodeBuffer::WriteToFile() noexcept
{
	IF_NOT_BINARY(stringParser.WriteToFile());
	if (!IsWritingFile())
	{
		normalInput->SetWritingFile(false);
	}
}

bool GCodeBuffer::IsWritingBinary() const noexcept
{
	return NOT_BINARY_AND(stringParser.IsWritingBinary());
}

bool GCodeBuffer::WriteBinaryToFile(char b) noexcept
{
	const bool finished = IS_BINARY_OR(stringParser.WriteBinaryToFile(b));
	if (finished)
	{
		normalInput->SetWritingFile(false);						// re-enable urgent command scanning on this input
	}
	return finished;
}

size_t GCodeBuffer::WriteBinaryBlock(const char *_ecv_array buf, size_t len) noexcept
{
	if (!NOT_BINARY_AND(true))
	{
		return len;
	}
	const size_t used = stringParser.WriteBinaryBlock(buf, len);
	if (!stringParser.IsWritingBinary())
	{
		normalInput->SetWritingFile(false);						// re-enable urgent command scanning on this input
	}
	return used;
}

FilePosition GCodeBuffer::GetBinaryBytesRemaining() const noexcept
{
	return NOT_BINARY_AND(true) ? stringParser.GetBinaryBytesRemaining() : 0;
}

void GCodeBuffer::FinishWritingBinary() noexcept
{
	IF_NOT_BINARY(stringParser.FinishWritingBinary());
	normalInput->SetWritingFile(false);
}

void GCodeBuffer::AbortFileWrite() noexcept
{
	IF_NOT_BINARY(stringParser.AbortFileWrite());
	normalInput->SetWritingFile(false);
}

#endif

void GCodeBuffer::RestartFrom(FilePosition pos) noexcept
{
#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES
	if (machineState->fileState.IsLive())
	{
		fileInput->Reset(machineState->fileState);		// clear the buffered data
		machineState->fileState.Seek(pos);				// replay the abandoned instructions when we resume
	}
#endif
#if HAS_SBC_INTERFACE
	SetSbcJobFilePosition(pos);						// the SBC replays the abandoned instructions, so a pause before the first of them arrives must report this position again
#endif
	Init();											// clear the next move
}

#if HAS_SBC_INTERFACE

// The binary parser keeps the file position of the last command it received, which is wrong once the SBC is going to send commands from somewhere else
void GCodeBuffer::SetSbcJobFilePosition(FilePosition pos) noexcept
{
	if (IsBinary())
	{
		binaryParser.SetFilePosition(pos);
	}
}

#endif

// Binary (SBC) commands arrive already fully resolved, so there is no modal state to restore for them
void GCodeBuffer::SetModalGCommand(int num) noexcept
{
#if HAS_SBC_INTERFACE
	if (!isBinaryBuffer)
#endif
	{
		stringParser.SetModalGCommand(num);
	}
}

const char *_ecv_array GCodeBuffer::DataStart() const noexcept
{
	return PARSER_OPERATION(DataStart());
}

// Return the length of the command.
// WARNING! This may return the wrong value if the command has an unquoted string parameter and GetUnprecedentedString or GetPossiblyQuotedString hasn't been called yet.
size_t GCodeBuffer::DataLength() const noexcept
{
	return PARSER_OPERATION(DataLength());
}

void GCodeBuffer::PrintCommand(const StringRef& s) const noexcept
{
	PARSER_OPERATION(PrintCommand(s));
}

void GCodeBuffer::AppendFullCommand(const StringRef &s) const noexcept
{
	PARSER_OPERATION(AppendFullCommand(s));
}

void GCodeBuffer::AddParameters(VariableSet& vars, int codeRunning) THROWS(GCodeException)
{
	PARSER_OPERATION(AddParameters(vars, codeRunning));
}

VariableSet& GCodeBuffer::GetVariables() const noexcept
{
	GCodeMachineState *mc = machineState;
	while (mc->localPush && mc->GetPrevious() != nullptr)
	{
		mc = _ecv_not_null(mc->GetPrevious());
	}
	return mc->variables;
}

void GCodeBuffer::ThrowGCodeException(const char *_ecv_array msg) const THROWS(GCodeException)
{
	const int column =
#if HAS_SBC_INTERFACE
						(isBinaryBuffer) ? -1 :
#endif
							stringParser.GetColumn();
	throw GCodeException(this, column, msg);
}

void GCodeBuffer::ThrowGCodeException(const char *_ecv_array msg, uint32_t param) const THROWS(GCodeException)
{
	const int column =
#if HAS_SBC_INTERFACE
						(isBinaryBuffer) ? -1 :
#endif
							stringParser.GetColumn();
	throw GCodeException(this, column, msg, param);
}

[[noreturn]] void GCodeBuffer::ThrowGCodeException(const char *_ecv_array msg, const char *_ecv_array param) const THROWS(GCodeException)
{
	const int column =
#if HAS_SBC_INTERFACE
						(isBinaryBuffer) ? -1 :
#endif
							stringParser.GetColumn();
	throw GCodeException(this, column, msg, param);
}

#if SUPPORT_COORDINATE_ROTATION

bool GCodeBuffer::DoingCoordinateRotation() const noexcept
{
	return !LatestMachineState().g53Active && !LatestMachineState().runningSystemMacro && LatestMachineState().selectedPlane == 0;
}

#endif

// End

/*
 * SbcInterface.h
 *
 *  Created on: 29 Mar 2019
 *      Authors: Christian
 */

#ifndef SRC_SBC_SBCINTERFACE_H_
#define SRC_SBC_SBCINTERFACE_H_

#include <RepRapFirmware.h>

#if HAS_SBC_INTERFACE

#include "RTOSIface/RTOSIface.h"

#include "GCodes/GCodes.h"
#include "GCodes/GCodeChannel.h"
#include "GCodes/GCodeFileInfo.h"
#include "SbcMessageFormats.h"
#include "DataTransfer.h"

class Platform;
class SerialCDC;

class GCodeBuffer;

class OutputBuffer;
class OutputStack;
class FileWriteBuffer;

//#define TRACK_FILE_CODES			// Uncomment this to enable code <-> code reply tracking for the file G-code channel

// G-Code input class for an SPI channel
class SbcInterface INHERIT_OBJECT_MODEL
{
public:
	SbcInterface() noexcept;

	// The Init method must be called prior to calling any of the other methods. Use reprap.UsingSbcInterface() to guard calls to other members.
	// OTOH, calling Init when we don't have a SBC connected may cause problems due to noise pickup on the SPI CS and clock inputs
	void Init() noexcept;
	[[noreturn]] void TaskLoop() noexcept;
	void Diagnostics(const StringRef& reply) noexcept;
	bool IsConnected() const noexcept { return isConnected; }

	void EventOccurred(bool timeCritical = false) noexcept;						// Called when a new event has happened. It can optionally start off a new transfer immediately
	GCodeResult HandleM576(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);	// Set the SBC communication parameters or the disconnect script

#if SUPPORTS_SBC_OVER_USB
	void RequestUsbSwitch(SerialCDC *dev, unsigned int usbDevIndex) noexcept;	// Request a switch to USB transport (called from main task)
	void Suspend() noexcept;													// Freeze the SBC task so it can't re-attach USB during a teardown
#endif

	DataTransfer& GetDataTransfer() noexcept { return transfer; }

	bool IsPrintAborted() noexcept;												// Check if the current print has been aborted
	bool FillBuffer(GCodeBuffer &gb) noexcept;									// Try to fill up the G-code buffer with the next available G-code

	void SetPauseReason(FilePosition position, FilePosition position2, PrintPausedReason reason) noexcept;	// Set parameters for the next pause request
	void SetEmergencyPauseReason(FilePosition position, FilePosition position2, PrintPausedReason reason) noexcept;	// Set parameters for the next emergency pause request
	void ReportPause() noexcept;												// Report that the print has been paused

	void HandleGCodeReply(MessageType type, const char *reply) noexcept;		// accessed by Platform
	void HandleGCodeReply(MessageType type, OutputBuffer *buffer) noexcept;		// accessed by Platform

	bool FileExists(const char *filename) noexcept;
	bool DeleteFileOrDirectory(const char *fileOrDirectory, bool recursive = false) noexcept;
	bool SecureDeleteFile(const char *filename) noexcept;	// zero-overwrite + fsync + unlink on the SBC; files only
	size_t GetFileList(const char *directory, uint32_t startIndex, char *buffer, size_t bufferLength, bool& endOfList) noexcept;	// Read packed FileListEntry records starting at the given entry index

	FileHandle OpenFile(const char *filename, OpenMode mode, FilePosition& fileLength, uint32_t preAllocSize = 0) noexcept;
	int ReadFile(FileHandle handle, char *buffer, size_t bufferLength) noexcept;
	bool WriteFile(FileHandle handle, const char *buffer, size_t bufferLength) noexcept;
	bool WriteFileAsync(FileHandle handle, FileWriteBuffer *buffer, std::atomic<bool>& errorFlag) noexcept;	// Write the buffer in the background; it is released when done and errorFlag is set if the write failed
	void WaitForAsyncWrite() noexcept;											// Wait until no background write is in progress any more
	bool SeekFile(FileHandle handle, FilePosition offset) noexcept;
	bool TruncateFile(FileHandle handle) noexcept;
	void CloseFile(FileHandle handle) noexcept;

protected:
	DECLARE_OBJECT_MODEL

private:
	DataTransfer transfer;
	volatile bool isConnected;
	TransferState state;
	uint32_t numDisconnects, numTimeouts, numSbcTimeouts, lastTransferTime;

	uint32_t maxDelayBetweenTransfers, numMaxEvents;
	uint32_t burstModeWindow, burstModeDelay;					// configurable burst mode timing
	uint32_t burstModeStartTime;								// millis() when burst mode was last (re)activated, 0 = inactive
	std::atomic<bool> delaying;
	std::atomic<uint32_t> numEvents;

	char *_ecv_array null disconnectScript;						// the commands run when the connection to the SBC is lost, only accessed by the main task
	std::atomic<bool> disconnectScriptPending;					// set by the SBC task when the connection is lost

	GCodeFileInfo fileInfo;
	FilePosition pauseFilePosition, pauseFilePosition2;
	PrintPausedReason pauseReason;
	bool reportPause, reportPauseWritten, printAborted;

	char *codeBuffer;
	volatile uint16_t rxPointer, txPointer, txEnd;
	volatile bool sendBufferUpdate;

#if SUPPORTS_SBC_OVER_USB
	SerialCDC *pendingUsbDevice;										// set from main task, read from SBC task
	unsigned int usbDeviceIndex;										// index of the USB device used for SBC mode (for reinit on disconnect)
#endif

	// File I/O
	Mutex fileMutex;													// locked while a file operation is set up and, for synchronous ones, performed
	unsigned int numOpenFiles;
	BinarySemaphore fileSemaphore;										// resolved when the requested synchronous file operation has finished
	BinarySemaphore asyncWriteSemaphore;								// resolved when a background write has finished, so that the next operation can be posted

	// File operation variables, accessed by more than one task
	enum class FileOperation {
		none,
		checkFileExists,
		deleteFileOrDirectory,
		deleteFileOrDirectoryRecursively,
		openRead,
		openWrite,
		openAppend,
		read,
		write,
		writeAsync,
		seek,
		truncate,
		close,
		secureDeleteFile,
		getFileList
	} fileOperation;
	std::atomic<bool> fileOperationPending;

	const char * filePath;
	FileHandle fileHandle;
	std::atomic<bool> fileSuccess;

	uint32_t filePreAllocSize;
	char * fileReadBuffer;
	const char * fileWriteBuffer;
	size_t fileBufferLength;
	FilePosition fileOffset;
	bool fileListEndOfList;

	// Background write variables, separate from the above because synchronous operations set up their variables while a background write may still be in progress
	FileWriteBuffer *asyncWriteBuffer;									// buffer being written, released by the SBC task when done
	FileHandle asyncWriteHandle;
	const char *asyncWriteData;											// next data to send
	size_t asyncWriteLength;											// number of bytes still to send
	std::atomic<bool> *asyncWriteErrorFlag;								// set if the write fails
	// End of file operation variables

	volatile OutputStack gcodeReply;
	Mutex gcodeReplyMutex;

#ifdef TRACK_FILE_CODES
	volatile size_t fileCodesRead, fileCodesHandled, fileMacrosRunning, fileMacrosClosing;
#endif

	void ExchangeData() noexcept;											// Exchange data between RRF and the SBC
	void WriteQueuedCodeReplies() noexcept;									// Write as many queued code replies and generic messages as the current transfer can hold
	[[noreturn]] void ReceiveAndStartIap(const char *iapChunk, size_t length) noexcept;	// Receive and start the IAP binary
	void InvalidateResources() noexcept;									// Invalidate local resources on connection errors
	void DefragmentBufferedCodes() noexcept;								// Attempt to defragment the code buffer ring to avoid stalls
	bool DefragmentCodeBlock(uint16_t start, volatile uint16_t &end) noexcept;	// Defragment a specific code buffer region returning true if anything was defragmented
	void InvalidateBufferedCodes(GCodeChannel channel) noexcept;           	// Invalidate every buffered G-code of the corresponding channel from the buffer ring
	bool WaitForFileSlot() noexcept;										// Wait until no background write occupies the file operation slot
	void PostFileOperation(FileOperation f) noexcept;						// Hand a file operation to the SBC task
	bool DoFileOperation(FileOperation f) noexcept;							// Ask the SBC task to do a file operation and wait for it to finish
	void FinishAsyncWrite(bool success) noexcept;							// Release the buffer of the background write and free the file operation slot
};

inline void SbcInterface::SetPauseReason(FilePosition position, FilePosition position2, PrintPausedReason reason) noexcept
{
	TaskCriticalSectionLocker locker;
	pauseFilePosition = position;
	pauseFilePosition2 = position2;
	pauseReason = reason;
	reportPauseWritten = false;
}

inline void SbcInterface::SetEmergencyPauseReason(FilePosition position, FilePosition position2, PrintPausedReason reason) noexcept
{
	TaskCriticalSectionLocker locker;
	pauseFilePosition = position;
	pauseFilePosition2 = position2;
	pauseReason = reason;
	reportPauseWritten = false;
	reportPause = true;
}

inline void SbcInterface::ReportPause() noexcept
{
	reportPause = true;
}

inline bool SbcInterface::IsPrintAborted() noexcept
{
	TaskCriticalSectionLocker locker;
	if (printAborted)
	{
		printAborted = false;
		return true;
	}
	return false;
}

#endif

#endif

#include "MassStorage.h"
#include <Platform/Platform.h>
#include <Platform/RepRap.h>
#include <ObjectModel/ObjectModel.h>

#if HAS_MASS_STORAGE
# include <Libraries/Fatfs/diskio.h>
# include <Libraries/sd_mmc/sd_mmc.h>
# include <Libraries/sd_mmc/conf_sd_mmc.h>

# if FF_LRU
#  include <Platform/Tasks.h>			// for AllocPermanent
# endif

// Check that the LFN configuration in FatFS is sufficient
static_assert(FF_MAX_LFN >= MaxFilenameLength, "FF_MAX_LFN too small");

// Check that the correct number of SD cards is configured in the library
static_assert(SD_MMC_MEM_CNT == NumSdCards);
#endif

#if HAS_SBC_INTERFACE
# include <SBC/SbcInterface.h>
#endif

#ifdef DUET3_MB6HC
# include <GCodes/GCodeBuffer/GCodeBuffer.h>
#endif

// A note on the use of mutexes within the module and FatFs:
// - There is  a mutex for the file table (fsMutex) and another for the find first/find next buffer (dirMutex).
// When FF_LRU in ff_conf.h is not set:
// - Each SD card volume also has its own mutex
// - The FatFs subsystem locks and releases the appropriate volume mutex when any of its functions is called
// - Any function that needs to acquire both the file table mutex and a volume mutex MUST take the file table mutex first to avoid deadlocks.
// - Any function that needs to acquire both the find first/next mutex and a volume mutex MUST take the find first/next mutex first, to avoid deadlocks
// When FF_LRU in ff_conf.h is set:
// - There is a shared volume mutex because the LRU buffers are shared between volumes
// - The FatFs subsystem locks and releases this shared volume mutex when any of its functions is called
//   This means that we can't concurrently access different volumes from different tasks; however we don't expect this to be requested often, so the performance drop should be unimportant
// In both cases:
// - No function should need to take both the file table mutex and the find first/next buffer mutex.
// - No function in here should be called when the caller already owns the shared SPI mutex.

#if HAS_MASS_STORAGE

// Private data and methods

# if FF_LRU
static DiskBuffer sdCardBuffers[NumLruBuffers];
# endif

# if SAME70

#  if FF_LRU
alignas(4) static __nocache uint8_t sectorBuffers[NumLruBuffers][FF_MAX_SS];
#  else
alignas(4) static __nocache uint8_t sectorBuffers[NumSdCards][FF_MAX_SS];
#  endif

# elif FF_LRU

alignas(4) static uint8_t sectorBuffers[NumLruBuffers][FF_MAX_SS];

# endif

enum class CardDetectState : uint8_t
{
	notPresent = 0,
	inserting,
	present,
	removing
};

struct SdCardInfo INHERIT_OBJECT_MODEL
{
	FATFS fileSystem;
	uint32_t cdChangedTime;
	uint32_t mountStartTime;
#if !FF_LRU
	Mutex volMutex;
#endif
	uint16_t seq;
	Pin cdPin;
	bool mounting;
	bool isMounted;
	CardDetectState cardState;

	void Clear(unsigned int card) noexcept;

protected:
	DECLARE_OBJECT_MODEL
};

void SdCardInfo::Clear(unsigned int card) noexcept
{
	memset(&fileSystem, 0, sizeof(fileSystem));
# if SAME70 && !FF_LRU
	ff_set_win(&fileSystem, sectorBuffers[card]);
# endif
}

// Object model table and functions
// Note: if using GCC version 7.3.1 20180622 and lambda functions are used in this table, you must compile this file with option -std=gnu++17.
// Otherwise the table will be allocate in RAM instead of flash, which wastes too much RAM.

// Macro to build a standard lambda function that includes the necessary type conversions
#define OBJECT_MODEL_FUNC(...) OBJECT_MODEL_FUNC_BODY(SdCardInfo, __VA_ARGS__)
#define OBJECT_MODEL_FUNC_IF(_condition,...) OBJECT_MODEL_FUNC_IF_BODY(SdCardInfo, _condition,__VA_ARGS__)

// These two functions are only called from one place each in the OM table, hence inlined
static inline uint64_t GetFreeSpace(size_t slot) noexcept
{
	MassStorage::SdCardReturnedInfo returnedInfo;
	(void)MassStorage::GetCardInfo(slot, returnedInfo);
	return returnedInfo.freeSpace;
}

static inline uint64_t GetPartitionSize(size_t slot) noexcept
{
	MassStorage::SdCardReturnedInfo returnedInfo;
	(void)MassStorage::GetCardInfo(slot, returnedInfo);
	return returnedInfo.partitionSize;
}

static const char *_ecv_array const VolPathNames[] = { "0:/", "1:/" };
static_assert(ARRAY_SIZE(VolPathNames) >= NumSdCards, "Incorrect VolPathNames array");

# ifdef DUET3_MB6HC
static IoPort sd1Ports[2];		// first element is CS port, second is CD port
# endif

constexpr ObjectModelTableEntry SdCardInfo::objectModelTable[] =
{
	// Within each group, these entries must be in alphabetical order
	// 0. volumes[] root
	{ "capacity",			OBJECT_MODEL_FUNC_IF(self->isMounted, (uint64_t)sd_mmc_get_capacity(context.GetLastIndex()) * 1024u),	ObjectModelEntryFlags::none },
	{ "freeSpace",			OBJECT_MODEL_FUNC_IF(self->isMounted, GetFreeSpace(context.GetLastIndex())),							ObjectModelEntryFlags::none },
	{ "mounted",			OBJECT_MODEL_FUNC(self->isMounted),																		ObjectModelEntryFlags::none },
	{ "openFiles",			OBJECT_MODEL_FUNC_IF(self->isMounted, MassStorage::AnyFileOpen(&(self->fileSystem))),					ObjectModelEntryFlags::none },
	{ "partitionSize",		OBJECT_MODEL_FUNC_IF(self->isMounted, GetPartitionSize(context.GetLastIndex())),						ObjectModelEntryFlags::none },
	{ "path",				OBJECT_MODEL_FUNC_NOSELF(VolPathNames[context.GetLastIndex()]),											ObjectModelEntryFlags::verbose },
	{ "speed",				OBJECT_MODEL_FUNC_IF(self->isMounted, (int32_t)sd_mmc_get_interface_speed(context.GetLastIndex(), nullptr)),	ObjectModelEntryFlags::none },
};

// TODO Add storages here in the format
/*
	openFiles = null
	path = null
*/

constexpr uint8_t SdCardInfo::objectModelTableDescriptor[] = { 1, 7 };

DEFINE_GET_OBJECT_MODEL_TABLE(SdCardInfo)

static SdCardInfo info[NumSdCards];
static DIR findDir;

#endif	// HAS_MASS_STORAGE

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE || HAS_EMBEDDED_FILES
static Mutex dirMutex;
#endif

#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES
static FileInfoParser infoParser;
#endif

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
# if SAME70
alignas(4) static __nocache char writeBufferStorage[NumFileWriteBuffers * FileWriteBufLen];
# else
alignas(4) static char writeBufferStorage[NumFileWriteBuffers * FileWriteBufLen];	// 32-bit aligned for better HSMCI performance
# endif
# if HAS_SBC_INTERFACE
static FileWriteBuffer writeBuffers[NumSbcFileWriteBuffers];
# else
static FileWriteBuffer writeBuffers[NumFileWriteBuffers];
# endif
static FileWriteBuffer *_ecv_null freeWriteBuffers;

// Carve the write buffer storage into numBuffers buffers of bufLen bytes and put them all on the free list
static void InitWriteBuffers(size_t numBuffers, size_t bufLen) noexcept
{
	TaskCriticalSectionLocker lock;
	freeWriteBuffers = nullptr;
	for (size_t i = 0; i < numBuffers; i++)
	{
		writeBuffers[i].Init(freeWriteBuffers, writeBufferStorage + i * bufLen);
		freeWriteBuffers = &writeBuffers[i];
	}
}
#endif

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE || HAS_EMBEDDED_FILES
static Mutex fsMutex;
static FileStore files[MAX_FILES];
#endif

#if HAS_MASS_STORAGE && FF_LRU
static Mutex sharedVolMutex;
#endif

// Construct a full path name from a path and a filename. Returns false if error i.e. filename too long
/*static*/ bool MassStorage::CombineName(const StringRef& outbuf, const char *_ecv_array _ecv_null directory, const char *_ecv_array fileName) noexcept
{
	bool hadError = false;
	if (directory != nullptr && directory[0] != 0 && fileName[0] != '/' && (strlen(fileName) < 2 || !isDigit(fileName[0]) || fileName[1] != ':'))
	{
		hadError = outbuf.copy(directory);
		if (!hadError)
		{
			const size_t len = outbuf.strlen();
			if (len != 0 && outbuf[len - 1] != '/')
			{
				hadError = outbuf.cat('/');
			}
		}
	}
	else
	{
		outbuf.Clear();
	}
	if (!hadError)
	{
		hadError = outbuf.cat(fileName);
	}
	if (hadError)
	{
		reprap.GetPlatform().MessageF(ErrorMessage, "Filename too long: cap=%u, dir=%.12s%s name=%.12s%s\n",
										outbuf.Capacity(),
										directory, (strlen(directory) > 12 ? "..." : ""),
										fileName, (strlen(fileName) > 12 ? "..." : "")
									 );
		outbuf.copy("?????");
	}
	return !hadError;
}

#if HAS_EMBEDDED_FILES && defined(DUET3_MB6HC)
size_t MassStorage::GetNumVolumes() noexcept { return 1; }
#endif

#if HAS_MASS_STORAGE

# ifdef DUET3_MB6HC

// Return the number of volumes, which on the 6HC is normally 1 but can be increased to 2
size_t MassStorage::GetNumVolumes() noexcept
{
	return (reprap.GetPlatform().GetBoardType() >= BoardType::Duet3_6HC_v102 || sd1Ports[0].IsValid()) ? 2 : 1;		// we have 2 slots if the second one has a valid CS pin, else 1
}

// Configure additional SD card slots
// The card detect pin may be NoPin if the SD card slot doesn't support card detect
GCodeResult MassStorage::ConfigureSdCard(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	(void)gb.GetLimitedUIValue('D', 1, 2);		// only slot 1 may be configured
	IoPort * const portAddresses[2] = { &sd1Ports[0], &sd1Ports[1] };
	if (gb.Seen('C'))
	{
		const PinAccess accessNeeded[2] = { PinAccess::write1, PinAccess::read };
		const bool hadPorts = sd1Ports[0].IsValid();
		const bool ok = IoPort::AssignPorts(gb, reply, PinUsedBy::sdCard, 2, portAddresses, accessNeeded) != 0;

		// A refusal released the ports that M950 D1 assigned before, so the slot must not keep using them. The built-in slot of v1.02 and later boards has no ports here
		if (ok || hadPorts)
		{
			sd_mmc_change_cs_pin(1, sd1Ports[0].GetPin());
			info[1].cdPin = sd1Ports[1].GetPin();
			if (info[1].cdPin == NoPin)
			{
				info[1].cardState = CardDetectState::present;
			}
			reprap.VolumesUpdated();
		}
		if (!ok)
		{
			return GCodeResult::error;
		}
	}
	else
	{
		reply.copy("SD card 1 uses pins ");
		IoPort::AppendPinNames(reply, 2, portAddresses);
	}
	return GCodeResult::ok;
}

# endif

// Sequence number management
uint16_t MassStorage::GetVolumeSeq(unsigned int volume) noexcept
{
	return info[volume].seq;
}

// If 'path' is not the name of a temporary file, update the sequence number of its volume
// Return true if we did update the sequence number
static bool VolumeUpdated(const char *_ecv_array path) noexcept
{
	if (!StringEndsWithIgnoreCase(path, ".part")
#if HAS_SBC_INTERFACE
		&& !reprap.UsingSbcInterface()
#endif
	   )
	{
		const unsigned int volume = (isDigit(path[0]) && path[1] == ':') ? path[0] - '0' : 0;
		if (volume < ARRAY_SIZE(info))
		{
			++info[volume].seq;
			return true;
		}
	}
	return false;
}

// Unmount a file system returning the number of open files were invalidated
static unsigned int InternalUnmount(size_t card) noexcept
{
	SdCardInfo& inf = info[card];
	MutexLocker lock1(fsMutex);
#if FF_LRU
	MutexLocker lock2(sharedVolMutex);
#else
	MutexLocker lock2(inf.volMutex);
#endif
	const unsigned int invalidated = MassStorage::InvalidateFiles(&inf.fileSystem);
	const char path[3] = { (char)('0' + card), ':', 0 };
	f_mount(nullptr, path, 0);
	inf.Clear(card);
	sd_mmc_unmount(card);
	inf.isMounted = false;
	reprap.VolumesUpdated();
	return invalidated;
}

static time_t ConvertTimeStamp(uint16_t fdate, uint16_t ftime) noexcept
{
	struct tm timeInfo;
	memset(&timeInfo, 0, sizeof(timeInfo));
	timeInfo.tm_year = (fdate >> 9) + 80;
	const uint16_t month = (fdate >> 5) & 0x0F;
	timeInfo.tm_mon = (month == 0) ? (int)month : month - 1;		// month is 1..12 in FAT but 0..11 in struct tm
	timeInfo.tm_mday = max<int>(fdate & 0x1F, 1);
	timeInfo.tm_hour = (ftime >> 11) & 0x1F;
	timeInfo.tm_min = (ftime >> 5) & 0x3F;
	timeInfo.tm_sec = (ftime & 0x1F) * 2;
	timeInfo.tm_isdst = 0;
	return mktime(&timeInfo);
}

static const char *_ecv_array TranslateCardType(card_type_t ct) noexcept
{
	switch (ct)
	{
		case CARD_TYPE_SD | CARD_TYPE_HC:
			return "SDHC";
		case CARD_TYPE_SD:
			return "SD";
		case CARD_TYPE_MMC | CARD_TYPE_HC:
			return "MMC High Capacity";
		case CARD_TYPE_MMC:
			return "MMC";
		case CARD_TYPE_SDIO:
			return "SDIO";
		case CARD_TYPE_SD_COMBO:
			return "SD COMBO";
		case CARD_TYPE_UNKNOWN:
		default:
			return "Unknown type";
	}
}

static const char *_ecv_array TranslateCardError(sd_mmc_err_t err) noexcept
{
	switch (err)
	{
		case SD_MMC_ERR_NO_CARD:
			return "Card not found";
		case SD_MMC_ERR_UNUSABLE:
			return "Card is unusable";
		case SD_MMC_ERR_SLOT:
			return "Slot unknown";
		case SD_MMC_ERR_COMM:
			return "Communication error";
		case SD_MMC_ERR_PARAM:
			return "Illegal input parameter";
		case SD_MMC_ERR_WP:
			return "Card write protected";
		default:
			return "Unknown error";
	}
}

#endif

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE || HAS_EMBEDDED_FILES

void MassStorage::Init() noexcept
{
	fsMutex.Create("FileSystem");

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE || HAS_EMBEDDED_FILES
	dirMutex.Create("DirSearch");
#endif

#if HAS_MASS_STORAGE && FF_LRU
	sharedVolMutex.Create("SDall");
#endif

# if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
	InitWriteBuffers(NumFileWriteBuffers, FileWriteBufLen);
# endif

# if HAS_MASS_STORAGE
	static const char *_ecv_array const VolMutexNames[] = { "SD0", "SD1" };
	static_assert(ARRAY_SIZE(VolMutexNames) >= NumSdCards, "Incorrect VolMutexNames array");

	// Initialise the SD card structs
	for (size_t card = 0; card < NumSdCards; ++card)
	{
		SdCardInfo& inf = info[card];
		inf.Clear(card);
		inf.mounting = inf.isMounted = false;
		inf.seq = 0;
		inf.cdPin = SdCardDetectPins[card];
		inf.cardState = (inf.cdPin == NoPin) ? CardDetectState::present : CardDetectState::notPresent;
#if !FF_LRU
		inf.volMutex.Create(VolMutexNames[card]);
#endif
	}

#  if FF_LRU
	// Allocate the SD card buffers
	for (unsigned int i = 0; i < NumLruBuffers; ++i)
	{
		DiskBuffer *const buf = &sdCardBuffers[i];
		buf->data = sectorBuffers[i];
		ff_add_buffer_to_freelist(buf);
	}
#  endif

	sd_mmc_init(SdWriteProtectPins, SdSpiCSPins);		// initialize SD MMC stack

	// We no longer mount the SD card here because it may take a long time if it fails
# endif
}


void MassStorage::Spin() noexcept
{
# if HAS_MASS_STORAGE
	for (size_t card = 0; card < NumSdCards; ++card)
	{
		SdCardInfo& inf = info[card];
		if (inf.cdPin != NoPin)
		{
			if (IoPort::ReadPin(inf.cdPin))
			{
				// Pin state says no card present
				switch (inf.cardState)
				{
				case CardDetectState::inserting:
				case CardDetectState::present:
					inf.cardState = CardDetectState::removing;
					inf.cdChangedTime = millis();
					break;

				case CardDetectState::removing:
					if (millis() - inf.cdChangedTime > SdCardDetectDebounceMillis)
					{
						inf.cardState = CardDetectState::notPresent;
						if (inf.isMounted)
						{
							const unsigned int numFiles = InternalUnmount(card);
							if (numFiles != 0)
							{
								reprap.GetPlatform().MessageF(ErrorMessage, "SD card %u removed with %u file(s) open on it\n", card, numFiles);
							}
						}
					}
					break;

				default:
					break;
				}
			}
			else
			{
				// Pin state says card is present
				switch (inf.cardState)
				{
				case CardDetectState::removing:
				case CardDetectState::notPresent:
					inf.cardState = CardDetectState::inserting;
					inf.cdChangedTime = millis();
					break;

				case CardDetectState::inserting:
					inf.cardState = CardDetectState::present;
					break;

				default:
					break;
				}
			}
		}
	}
# endif

	// Check if any files are supposed to be closed
	{
		MutexLocker lock(fsMutex);
		for (FileStore & fil : files)
		{
			if (fil.IsCloseRequested())
			{
				// We could not close this file in an ISR, so do it here
				fil.Close();
			}
		}
	}
}

FileStore *null MassStorage::OpenFile(const char *_ecv_array filePath, OpenMode mode, uint32_t preAllocSize) noexcept
{
	{
		MutexLocker lock(fsMutex);
		for (FileStore& fs : files)
		{
			if (fs.IsFree())
			{
				FileStore *_ecv_null const ret = (fs.Open(filePath, mode, preAllocSize)) ? &fs: nullptr;
# if HAS_MASS_STORAGE
				if (ret != nullptr && (mode == OpenMode::write || mode == OpenMode::writeWithCrc))
				{
					(void)VolumeUpdated(filePath);
				}
# endif
				return ret;
			}
		}
	}
	reprap.GetPlatform().Message(ErrorMessage, "Max open file count exceeded.\n");
	return nullptr;
}

# if (HAS_MASS_STORAGE || HAS_EMBEDDED_FILES) && SUPPORT_ASYNC_MOVES

// Duplicate a file handle, with the duplicate having its own position in the file. Use only with files opened in read-only mode.
FileStore *_ecv_null MassStorage::DuplicateOpenHandle(const FileStore *f) noexcept
{
	if (f == nullptr || !f->IsOpen())
	{
		return nullptr;
	}

	MutexLocker lock(fsMutex);
	for (FileStore& fs : files)
	{
		if (fs.IsFree())
		{
			fs.CopyFrom(f);
			return &fs;
		}
	}
	reprap.GetPlatform().Message(ErrorMessage, "Max open file count exceeded.\n");
	return nullptr;
}

# endif

// Close all files. Called only from Platform::Exit.
void MassStorage::CloseAllFiles() noexcept
{
	MutexLocker lock(fsMutex);
	for (FileStore& f : files)
	{
		while (!f.IsFree())			// a file may have a use count greater then one, so need to loop here
		{
			f.Close();
		}
	}
}

#endif	// HAS_MASS_STORAGE || HAS_SBC_INTERFACE || HAS_EMBEDDED_FILES

#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES

// Check if the specified directory exists
bool MassStorage::DirectoryExists(const char *_ecv_array path) noexcept
{
	// Remove any trailing '/' from the directory name, it sometimes (but not always) confuses f_opendir
	String<MaxFilenameLength> loc;
	loc.copy(path);
	return DirectoryExists(loc.GetRef());
}

// Check if the specified directory exists
// Warning: if 'path' has a trailing '/' or '\\' character, it will be removed!
bool MassStorage::DirectoryExists(const StringRef& path) noexcept
{
	// Remove any trailing '/' from the directory name, it sometimes (but not always) confuses f_opendir
	const size_t len = path.strlen();
	if (len != 0 && (path[len - 1] == '/' || path[len - 1] == '\\'))
	{
		path.Truncate(len - 1);
	}

# if HAS_MASS_STORAGE
	DIR dir;
	const bool ok = (f_opendir(&dir, path.c_str()) == FR_OK);
	if (ok)
	{
		f_closedir(&dir);
	}
	return ok;
# elif HAS_EMBEDDED_FILES
	return EmbeddedFiles::DirectoryExists(path);
# endif
}

#endif

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE

// Static helper functions
size_t FileWriteBuffer::fileWriteBufLen = FileWriteBufLen;

// The free list is guarded by a critical section rather than fsMutex because in SBC mode the SBC task releases buffers
// while a task holding fsMutex may be waiting for it
FileWriteBuffer *_ecv_null MassStorage::AllocateWriteBuffer() noexcept
{
	TaskCriticalSectionLocker lock;

	FileWriteBuffer *_ecv_null const buffer = freeWriteBuffers;
	if (buffer != nullptr)
	{
		freeWriteBuffers = buffer->Next();
		buffer->SetNext(nullptr);
		buffer->DataTaken();				// make sure that the write pointer is clear
	}
	return buffer;
}

void MassStorage::ReleaseWriteBuffer(FileWriteBuffer *buffer) noexcept
{
	TaskCriticalSectionLocker lock;
	buffer->SetNext(freeWriteBuffers);
	freeWriteBuffers = buffer;
}

# if HAS_SBC_INTERFACE

// Called once at startup when SBC mode is detected, before any file has been opened
void MassStorage::ConfigureSbcBuffering() noexcept
{
	FileWriteBuffer::ConfigureSbcBuffering();
	InitWriteBuffers(NumSbcFileWriteBuffers, SbcFileWriteBufLen);
}

// Return true if any files are open on the file system
bool MassStorage::AnyFileOpen() noexcept
{
	MutexLocker lock(fsMutex);
	for (const FileStore & fil : files)
	{
		if (fil.IsOpen())
		{
			return true;
		}
	}
	return false;
}

// Invalidate all files
void MassStorage::InvalidateAllFiles() noexcept
{
	MutexLocker lock(fsMutex);
	for (FileStore& f : files)
	{
		if (f.IsOpen())
		{
			f.Invalidate();
		}
	}
}

# endif

# if HAS_MASS_STORAGE

// Delete a file or directory
static bool InternalDelete(const char *_ecv_array filePath, ErrorMessageMode errorMessageMode) noexcept
{
	FRESULT unlinkReturn = FR_OK;
	bool isOpen = false;

	// Start new scope to lock the filesystem for the minimum time
	{
		MutexLocker lock(fsMutex);

		// First check whether the file is open - don't allow it to be deleted if it is, because that may corrupt the file system
		FIL file;
		const FRESULT openReturn = f_open(&file, filePath, FA_OPEN_EXISTING | FA_READ);
		if (openReturn == FR_OK)
		{
			for (const FileStore& fil : files)
			{
				if (fil.IsSameFile(file))
				{
					isOpen = true;
					break;
				}
			}
			f_close(&file);
		}

		if (!isOpen)
		{
			unlinkReturn = f_unlink(filePath);
		}
	}

	if (isOpen)
	{
		reprap.GetPlatform().MessageF(ErrorMessage, "Cannot delete file %s because it is open\n", filePath);
		return false;
	}

	if (unlinkReturn != FR_OK)
	{
		// If the error was that the file or path doesn't exist, don't generate a global error message, but still return false
		if (   errorMessageMode == ErrorMessageMode::messageAlways
			|| (errorMessageMode == ErrorMessageMode::messageUnlessMissing && unlinkReturn != FR_NO_FILE && unlinkReturn != FR_NO_PATH)
		   )
		{
			reprap.GetPlatform().MessageF(ErrorMessage, "Failed to delete %s%s\n",
											filePath,
											(unlinkReturn == FR_NOT_EMPTY) ? " because it is a folder and not empty" : ""
										 );
		}
		return false;
	}
	return true;
}

// Delete the contents of a directory returning true if successful
// File system must be locked before calling this
// This is iterative so that the stack usage does not grow with the directory depth, which matters on the network task.
// It uses the string referred to by filePath to hold the path of the directory being emptied, descends into the first subdirectory it finds,
// and deletes each directory once it is empty before rescanning its parent.
static bool DeleteContents(const StringRef& filePath, ErrorMessageMode errorMessageMode) noexcept
{
	const size_t rootLength = filePath.strlen();
	bool ok = true;
	while (ok)
	{
		DIR dir;
		if (f_opendir(&dir, filePath.c_str()) != FR_OK)
		{
			ok = (filePath.strlen() == rootLength);			// the root may be a plain file, which the caller deletes
			break;
		}

		const size_t dirLength = filePath.strlen();
		bool foundSubdirectory = false;
		while (ok)
		{
			FILINFO entry;
			const FRESULT res = f_readdir(&dir, &entry);
			if (res != FR_OK)
			{
				ok = false;
			}
			else if (entry.fname[0] == 0)
			{
				break;
			}
			else if (!StringEqualsIgnoreCase(entry.fname, ".") && !StringEqualsIgnoreCase(entry.fname, ".."))
			{
				if (dirLength == 0 || filePath[dirLength - 1] != '/')
				{
					filePath.cat('/');
				}
				filePath.cat(entry.fname);
				if ((entry.fattrib & AM_DIR) != 0)
				{
					foundSubdirectory = true;
					break;
				}
				if (!InternalDelete(filePath.c_str(), errorMessageMode))
				{
					ok = false;
				}
				filePath.Truncate(dirLength);
			}
		}
		f_closedir(&dir);

		if (ok && !foundSubdirectory)
		{
			if (dirLength <= rootLength)
			{
				break;
			}

			// This subdirectory is empty now, so delete it and go back up to its parent
			if (!InternalDelete(filePath.c_str(), errorMessageMode))
			{
				ok = false;
			}
			const char *_ecv_array const lastSlash = strrchr(filePath.c_str(), '/');
			filePath.Truncate(max<size_t>((size_t)(lastSlash - filePath.c_str()), rootLength));
		}
	}

	filePath.Truncate(rootLength);
	return ok;
}

# endif

// Delete a file or directory and update the volume sequence number returning true if successful
// Note, we use the filePath string to build up nested directories if we are doing a recursive delete
bool MassStorage::Delete(const StringRef& filePath, ErrorMessageMode errorMessageMode, bool recursive) noexcept
{
# if HAS_SBC_INTERFACE
	if (reprap.UsingSbcInterface())
	{
		if (reprap.GetSbcInterface().DeleteFileOrDirectory(filePath.c_str(), recursive))
		{
			return true;
		}

		if (errorMessageMode != ErrorMessageMode::noMessage)
		{
			reprap.GetPlatform().MessageF(ErrorMessage, "Failed to delete file %s\n", filePath.c_str());
		}
		return false;
	}
# endif

# if HAS_MASS_STORAGE
	if (recursive)
	{
		// Check for trying to delete root
		const char *_ecv_array fp = filePath.c_str();
		if (isDigit(*fp) && fp[1] == ':')
		{
			fp += 2;
		}
		while (*fp == '/')
		{
			++fp;
		}
		if (*fp == 0)
		{
			if (errorMessageMode != ErrorMessageMode::noMessage)
			{
				reprap.GetPlatform().Message(ErrorMessage, "Delete root folder is not allowed");
			}
			return false;
		}

		MutexLocker locker(fsMutex);
		if (!DeleteContents(filePath, errorMessageMode))
		{
			(void)VolumeUpdated(filePath.c_str());			// in case we deleted any contained files
			return false;
		}
	}

	const bool ok2 = InternalDelete(filePath.c_str(), errorMessageMode);
	if (ok2)
	{
		(void)VolumeUpdated(filePath.c_str());
	}
	return ok2;
# else
	return false;
# endif
}

// Overwrite the file contents with zeros, flush to media, then delete
// One zero-write pass is sufficient for SD/eMMC - wear-leveling makes multi-pass wipes meaningless on flash
// Returns true if the delete succeeded; a failed overwrite is logged but does not block the delete
bool MassStorage::SecureDelete(const StringRef& filePath, ErrorMessageMode errorMessageMode) noexcept
{
# if HAS_SBC_INTERFACE
	if (reprap.UsingSbcInterface())
	{
		// Uses the new SecureDeleteFile request opcode (DSF performs zero-overwrite + fsync + unlink)
		// Older DSF that doesn't know this opcode will not respond, and SbcInterface::SecureDeleteFile
		// will time out and return false - that's the right signal for a security-sensitive operation
		if (reprap.GetSbcInterface().SecureDeleteFile(filePath.c_str()))
		{
			return true;
		}
		if (errorMessageMode != ErrorMessageMode::noMessage)
		{
			reprap.GetPlatform().MessageF(ErrorMessage, "Failed to securely delete %s\n", filePath.c_str());
		}
		return false;
	}
# endif

# if HAS_MASS_STORAGE
	if (!FileExists(filePath.c_str()))
	{
		// Nothing to wipe; let Delete handle the missing-file case per errorMessageMode
		return Delete(filePath, errorMessageMode, false);
	}

	// OpenMode::append is intentional here. Despite the name, it is the only FileStore mode that opens
	// an existing file read-write WITHOUT truncating it - and that is exactly what makes the wipe real:
	// we seek to 0 and overwrite the file's own clusters in place. OpenMode::write would truncate first,
	// so the zeros would land on freshly-allocated clusters and leave the original data on the old ones
	// The FileExists() guard above means append's create-if-missing behaviour never triggers
	FileStore * const f = OpenFile(filePath.c_str(), OpenMode::append, 0);
	if (f != nullptr)
	{
		const FilePosition len = f->Length();
		if (len != 0)
		{
			bool wipeOk = f->Seek(0);
			if (wipeOk)
			{
				constexpr size_t ZeroChunk = 256;
				static const uint8_t zeros[ZeroChunk] = { 0 };
				FilePosition remaining = len;
				while (wipeOk && remaining != 0)
				{
					const size_t toWrite = (remaining > ZeroChunk) ? ZeroChunk : (size_t)remaining;
					wipeOk = f->Write(zeros, toWrite);
					remaining -= toWrite;
				}
				if (wipeOk)
				{
					wipeOk = f->Flush();
				}
			}
			if (!wipeOk && errorMessageMode != ErrorMessageMode::noMessage)
			{
				reprap.GetPlatform().MessageF(ErrorMessage, "SecureDelete failed to overwrite %s\n", filePath.c_str());
			}
		}
		f->Close();
	}
	return Delete(filePath, errorMessageMode, false);
# else
	return false;
# endif
}

#endif

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE || HAS_EMBEDDED_FILES

#if HAS_SBC_INTERFACE

// In SBC mode directory listings are fetched from DSF in chunks, because sending one request per entry would mean
// one SPI round trip per entry. Only one search can be active at a time, which dirMutex already guarantees
constexpr size_t SbcFileListBufferSize = 1024;

alignas(4) static char sbcListBuffer[SbcFileListBufferSize];
static String<MaxFilenameLength> sbcListDirectory;
static size_t sbcListBytes, sbcListPos;
static uint32_t sbcListNextIndex;
static bool sbcListEnd;

// Return the next entry of the listing being read, fetching another chunk if the current one is exhausted. Call with dirMutex owned
static bool GetNextSbcListEntry(FileInfo& file_info) noexcept
{
	if (sbcListPos == sbcListBytes)
	{
		if (sbcListEnd)
		{
			return false;
		}
		sbcListBytes = reprap.GetSbcInterface().GetFileList(sbcListDirectory.c_str(), sbcListNextIndex, sbcListBuffer, SbcFileListBufferSize, sbcListEnd);
		sbcListPos = 0;
		if (sbcListBytes == 0)
		{
			return false;
		}
	}

	// Give up if the remaining data is too short to hold another entry, which means DSF sent us something we don't understand
	const size_t nameOffset = sbcListPos + sizeof(FileListEntry);
	if (nameOffset > sbcListBytes)
	{
		return false;
	}

	const FileListEntry *const entry = reinterpret_cast<const FileListEntry*>(sbcListBuffer + sbcListPos);
	if (nameOffset + entry->nameLength > sbcListBytes)
	{
		return false;
	}

	file_info.isDirectory = entry->isDirectory;
	file_info.size = entry->size;
	file_info.lastModified = (time_t)entry->lastModified;
	file_info.fileName.copy(sbcListBuffer + nameOffset, entry->nameLength);
	sbcListPos = nameOffset + ((entry->nameLength + 3) & ~3);
	sbcListNextIndex++;
	return true;
}

#endif

// Open a directory to read a file list. Returns true if it contains any files, false otherwise.
// If this returns true then the file system mutex is owned. The caller must subsequently release the mutex either
// by calling FindNext until it returns false, or by calling AbandonFindNext.
bool MassStorage::FindFirst(const char *_ecv_array directory, FileInfo &file_info) noexcept
{
	// Remove any trailing '/' from the directory name, it sometimes (but not always) confuses f_opendir
	String<MaxFilenameLength> loc;
	loc.copy(directory);
	const size_t len = loc.strlen();
	if (len != 0 && (loc[len - 1] == '/' || loc[len - 1] == '\\'))
	{
		loc.Truncate(len - 1);
	}

	if (!dirMutex.Take(10000))
	{
		return false;
	}

#if HAS_SBC_INTERFACE
	if (reprap.UsingSbcInterface())
	{
		sbcListDirectory.copy(loc.c_str());
		sbcListNextIndex = 0;
		sbcListBytes = sbcListPos = 0;
		sbcListEnd = false;
		if (GetNextSbcListEntry(file_info))
		{
			return true;
		}

		dirMutex.Release();
		return false;
	}
#endif

#if HAS_MASS_STORAGE
	if (f_opendir(&findDir, loc.c_str()) == FR_OK)
	{
		FILINFO entry;
		for (;;)
		{
			const FRESULT res = f_readdir(&findDir, &entry);
			if (res != FR_OK || entry.fname[0] == 0) break;
			if (!StringEqualsIgnoreCase(entry.fname, ".") && !StringEqualsIgnoreCase(entry.fname, ".."))
			{
				file_info.isDirectory = (entry.fattrib & AM_DIR);
				file_info.fileName.copy(entry.fname);
				file_info.size = entry.fsize;
				file_info.lastModified = ConvertTimeStamp(entry.fdate, entry.ftime);
				return true;
			}
		}
		f_closedir(&findDir);
	}
#elif HAS_EMBEDDED_FILES
	if (EmbeddedFiles::FindFirst(directory, file_info))
	{
		return true;
	}
#endif

	dirMutex.Release();
	return false;
}

// Find the next file in a directory. Returns true if another file has been read.
// If it returns false then it also releases the mutex.
bool MassStorage::FindNext(FileInfo &file_info) noexcept
{
	if (dirMutex.GetHolder() != RTOSIface::GetCurrentTask())
	{
		return false;		// error, we don't hold the mutex
	}

#if HAS_SBC_INTERFACE
	if (reprap.UsingSbcInterface())
	{
		if (GetNextSbcListEntry(file_info))
		{
			return true;
		}

		dirMutex.Release();
		return false;
	}
#endif

#if HAS_MASS_STORAGE
	FILINFO entry;

	if (f_readdir(&findDir, &entry) == FR_OK && entry.fname[0] != 0)
	{
		file_info.isDirectory = (entry.fattrib & AM_DIR);
		file_info.size = entry.fsize;
		file_info.fileName.copy(entry.fname);
		file_info.lastModified = ConvertTimeStamp(entry.fdate, entry.ftime);
		return true;
	}

	f_closedir(&findDir);
#elif HAS_EMBEDDED_FILES
	if (EmbeddedFiles::FindNext(file_info))
	{
		return true;
	}
#endif

	dirMutex.Release();
	return false;
}

// Quit searching for files. Needed to avoid hanging on to the mutex. Safe to call even if the caller doesn't hold the mutex.
void MassStorage::AbandonFindNext() noexcept
{
	if (dirMutex.GetHolder() == RTOSIface::GetCurrentTask())
	{
		dirMutex.Release();
	}
}

#endif

#if HAS_MASS_STORAGE

// Month names. The first entry is used for invalid month numbers.
static const char *_ecv_array monthNames[13] = { "???", "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec" };

// Returns the name of the specified month or "???" if the specified value is invalid.
const char *_ecv_array MassStorage::GetMonthName(const uint8_t month) noexcept
{
	return (month <= 12) ? monthNames[month] : monthNames[0];
}

// Ensure that the path up to the last '/' (excluding trailing '/' characters) in filePath exists, returning true if successful
bool MassStorage::EnsurePath(const char *_ecv_array filePath, bool messageIfFailed) noexcept
{
#if HAS_SBC_INTERFACE
	if (reprap.UsingSbcInterface())
	{
		// This isn't needed in SBC mode because DSF does it automatically
		return true;
	}
#endif

	// Try to create the path of this file if we want to write to it
	String<MaxFilenameLength> filePathCopy;
	filePathCopy.copy(filePath);

	size_t i = (isDigit(filePathCopy[0]) && filePathCopy[1] == ':') ? 2 : 0;
	if (filePathCopy[i] == '/')
	{
		++i;
	}

	size_t limit = filePathCopy.strlen();
	while (limit != 0 && filePath[limit - 1] == '/')
	{
		--limit;
	}
	while (i < limit)
	{
		if (filePathCopy[i] == '/')
		{
			filePathCopy[i] = 0;
			if (!MassStorage::DirectoryExists(filePathCopy.GetRef()) && f_mkdir(filePathCopy.c_str()) != FR_OK)
			{
				if (messageIfFailed)
				{
					reprap.GetPlatform().MessageF(ErrorMessage, "Failed to create folder %s in path %s\n", filePathCopy.c_str(), filePath);
				}
				return false;
			}
			filePathCopy[i] = '/';
		}
		++i;
	}
	return true;
}

// Create a new directory
bool MassStorage::MakeDirectory(const char *_ecv_array directory, bool messageIfFailed) noexcept
{
	if (!EnsurePath(directory, messageIfFailed))
	{
		return false;
	}
	if (f_mkdir(directory) != FR_OK)
	{
		if (messageIfFailed)
		{
			reprap.GetPlatform().MessageF(ErrorMessage, "Failed to create folder %s\n", directory);
		}
		return false;
	}
	(void)VolumeUpdated(directory);
	return true;
}

// Rename a file or directory, optionally deleting the existing one if it exists
bool MassStorage::Rename(const char *_ecv_array oldFilename, const char *_ecv_array newFilename, bool deleteExisting, bool messageIfFailed) noexcept
{
	// Check the the old file exists before we possibly delete any existing file with the new name
	if (!FileExists(oldFilename) && !DirectoryExists(oldFilename))
	{
		if (messageIfFailed)
		{
			reprap.GetPlatform().MessageF(ErrorMessage, "Failed to rename file %s: file not found\n", oldFilename);
		}
		return false;
	}
	if (newFilename[0] >= '0' && newFilename[0] <= '9' && newFilename[1] == ':')
	{
		// Workaround for DWC 1.13 which sends a volume specification at the start of the new path.
		// f_rename can't handle this, so skip past the volume specification.
		// We are assuming that the user isn't really trying to rename across volumes. This is a safe assumption when the client is DWC.
		newFilename += 2;
	}
	if (!EnsurePath(newFilename, messageIfFailed))
	{
		return false;
	}
	if (deleteExisting && (FileExists(newFilename) || DirectoryExists(newFilename)))
	{
		if (!InternalDelete(newFilename, ErrorMessageMode::messageAlways))
		{
			return false;
		}
	}
	if (f_rename(oldFilename, newFilename) != FR_OK)
	{
		if (messageIfFailed)
		{
			reprap.GetPlatform().MessageF(ErrorMessage, "Failed to rename file or directory %s to %s\n", oldFilename, newFilename);
		}
		return false;
	}

	if (!VolumeUpdated(oldFilename))				// only update the sequence number once
	{
		(void)VolumeUpdated(newFilename);
	}
	return true;
}
#endif

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE

// Check if the specified file exists
bool MassStorage::FileExists(const char *_ecv_array filePath) noexcept
{
#if HAS_SBC_INTERFACE
	if (reprap.UsingSbcInterface())
	{
		return reprap.GetSbcInterface().FileExists(filePath);
	}
#endif

#if HAS_MASS_STORAGE
	FILINFO fil;
	return (f_stat(filePath, &fil) == FR_OK);
#else
	return false;
#endif
}

#endif

#if HAS_MASS_STORAGE

// Return the last modified time of a file, or zero if failure
time_t MassStorage::GetLastModifiedTime(const char *_ecv_array filePath) noexcept
{
	FILINFO fil;
	if (f_stat(filePath, &fil) == FR_OK)
	{
		return ConvertTimeStamp(fil.fdate, fil.ftime);
	}
	return 0;
}

bool MassStorage::SetLastModifiedTime(const char *_ecv_array filePath, time_t p_time) noexcept
{
	tm timeInfo;
	gmtime_r(&p_time, &timeInfo);
	FILINFO fno;
    fno.fdate = (WORD)(((unsigned int)(timeInfo.tm_year - 80) * 512U) | (unsigned int)(timeInfo.tm_mon + 1) * 32U | (unsigned int)timeInfo.tm_mday);
    fno.ftime = (WORD)((unsigned int)timeInfo.tm_hour * 2048U | (unsigned int)timeInfo.tm_min * 32U | (unsigned int)timeInfo.tm_sec / 2U);
    const bool ok = (f_utime(filePath, &fno) == FR_OK);
    if (!ok)
	{
		reprap.GetPlatform().MessageF(ErrorMessage, "Failed to set last modified time for file '%s'\n", filePath);
	}
    return ok;
}

// Check if the drive referenced in the specified path is mounted. Return true if it is.
// Ideally we would try to mount it if it is not, however mounting a drive can take a long time, and the functions that call this are expected to execute quickly.
bool MassStorage::CheckDriveMounted(const char *_ecv_array path) noexcept
{
	const size_t card = (strlen(path) >= 2 && path[1] == ':' && isDigit(path[0]))
						? path[0] - '0'
						: 0;
	return card < GetNumVolumes() && info[card].isMounted;
}

// Return the mutex that FatFs holds while it accesses the volume
Mutex& MassStorage::GetVolumeMutex(size_t vol) noexcept
{
#if FF_LRU
	return sharedVolMutex;
#else
	return info[vol].volMutex;
#endif
}

// Return true if any files are open on the file system
bool MassStorage::AnyFileOpen(const FATFS *fs) noexcept
{
	MutexLocker lock(fsMutex);
	for (const FileStore & fil : files)
	{
		if (fil.IsOpenOn(fs))
		{
			return true;
		}
	}
	return false;
}

// Invalidate all open files on the specified file system, returning the number of files that were invalidated
unsigned int MassStorage::InvalidateFiles(const FATFS *fs) noexcept
{
	unsigned int invalidated = 0;
	MutexLocker lock(fsMutex);
	for (FileStore & fil : files)
	{
		if (fil.Invalidate(fs))
		{
			++invalidated;
		}
	}
	return invalidated;
}

bool MassStorage::IsCardDetected(size_t card) noexcept
{
	return info[card].cardState == CardDetectState::present;
}

#endif

#if HAS_MASS_STORAGE || HAS_EMBEDDED_FILES

// Mount the specified SD card, returning true if done, false if needs to be called again.
// If an error occurs, return true with the error message in 'reply'.
// This may only be called to mount one card at a time.
GCodeResult MassStorage::Mount(size_t card, const StringRef& reply, bool reportSuccess) noexcept
{
	if (card >= GetNumVolumes())
	{
		reply.copy("SD card number out of range");
		return GCodeResult::error;
	}

# if HAS_MASS_STORAGE
	SdCardInfo& inf = info[card];
	MutexLocker lock1(fsMutex);
# if FF_LRU
	MutexLocker lock2(sharedVolMutex);
# else
	MutexLocker lock2(inf.volMutex);
# endif
	if (!inf.mounting)
	{
		if (inf.isMounted)
		{
			if (AnyFileOpen(&inf.fileSystem))
			{
				// Don't re-mount the card if any files are open on it
				reply.copy("SD card has open file(s)");
				return GCodeResult::error;
			}
			(void)InternalUnmount(card);
		}

		inf.mountStartTime = millis();
		inf.mounting = true;
		delay(2);
	}

	if (inf.cardState == CardDetectState::notPresent)
	{
		reply.copy("No SD card present");
		inf.mounting = false;
		return GCodeResult::error;
	}

	if (inf.cardState != CardDetectState::present)
	{
		return GCodeResult::notFinished;						// wait for debounce to finish
	}

	const sd_mmc_err_t err = sd_mmc_check(card);
	if (err != SD_MMC_OK && millis() - inf.mountStartTime < 5000)
	{
		delay(2);
		return GCodeResult::notFinished;
	}

	inf.mounting = false;
	if (err != SD_MMC_OK)
	{
		reply.printf("Cannot initialise SD card %u: %s", card, TranslateCardError(err));
		return GCodeResult::error;
	}

	// Mount the file systems
	const char path[3] = { (char)('0' + card), ':', 0 };
	const FRESULT mounted = f_mount(&inf.fileSystem, path, 1);
	if (mounted == FR_NO_FILESYSTEM)
	{
		reply.printf("Cannot mount SD card %u: no FAT filesystem found on card (EXFAT is not supported)", card);
		return GCodeResult::error;
	}
	if (mounted != FR_OK)
	{
		reply.printf("Cannot mount SD card %u: code %d", card, mounted);
		return GCodeResult::error;
	}

	inf.isMounted = true;
	reprap.VolumesUpdated();
	if (reportSuccess)
	{
		float capacity = ((float)sd_mmc_get_capacity(card) * 1024) / 1000000.0;		// get capacity and convert from Kib to Mbytes
		const char *_ecv_array capUnits;
		if (capacity >= 1000.0)
		{
			capacity /= 1000.0;
			capUnits = "Gb";
		}
		else
		{
			capUnits = "Mb";
		}
		reply.printf("%s card mounted in slot %u, capacity %.2f%s", TranslateCardType(sd_mmc_get_type(card)), card, (double)capacity, capUnits);
	}

	++inf.seq;
# endif

	return GCodeResult::ok;
}

// Unmount the specified SD card, returning true if done, false if needs to be called again.
// If an error occurs, return true with the error message in 'reply'.
GCodeResult MassStorage::Unmount(size_t card, const StringRef& reply) noexcept
{
	if (card >= GetNumVolumes())
	{
		reply.copy("SD card number out of range");
		return GCodeResult::error;
	}

# if HAS_MASS_STORAGE
	SdCardInfo& inf = info[card];
	MutexLocker lock(fsMutex);				// no file may be opened between the check and the unmount
	if (AnyFileOpen(&inf.fileSystem))
	{
		// Don't unmount the card if any files are open on it
		reply.copy("SD card has open file(s)");
		return GCodeResult::error;
	}

	(void)InternalUnmount(card);
	reply.printf("SD card %u may now be removed", card);
	++inf.seq;
# endif

	return GCodeResult::ok;
}

bool MassStorage::IsDriveMounted(size_t drive) noexcept
{
	return drive < GetNumVolumes()
#if HAS_MASS_STORAGE
		&& info[drive].isMounted
#endif
		;
}

unsigned int MassStorage::GetNumFreeFiles() noexcept
{
	unsigned int numFreeFiles = 0;
	MutexLocker lock(fsMutex);
	for (const FileStore & fil : files)
	{
		if (fil.IsFree())
		{
			++numFreeFiles;
		}
	}
	return numFreeFiles;
}

GCodeResult MassStorage::GetFileInfo(const char *_ecv_array filePath, GCodeFileInfo& p_info, bool quitEarly, GlobalVariables *_ecv_null customVars) noexcept
{
	return infoParser.GetFileInfo(filePath, p_info, quitEarly, customVars);
}

void MassStorage::Diagnostics(const StringRef& reply) noexcept
{
	// Show the number of free entries in the file table
	reply.printf("=== Storage ===\nFree file entries: %u", MassStorage::GetNumFreeFiles());

# if HAS_MASS_STORAGE
#  if HAS_HIGH_SPEED_SD
	// Show the HSMCI CD pin and speed
	uint32_t requestedSpeed;
	const uint32_t actualSpeed = sd_mmc_get_interface_speed(0, &requestedSpeed);
	reply.lcatf("SD card 0 %s, requested/actual speed: %.1f/%.1fMBytes/sec",
								(IsCardDetected(0) ? "detected" : "not detected"), (double)((float)requestedSpeed * 0.000001), (double)((float)actualSpeed * 0.000001));
#  else
	reply.lcatf("SD card 0 %s", (MassStorage::IsCardDetected(0) ? "detected" : "not detected"));
#  endif

	DiskioAppendStats(reply);				// show SD card stats
# endif
}

#endif

#if HAS_MASS_STORAGE

// Append the simulated printing time to the end of the file
void MassStorage::RecordSimulationTime(const char *_ecv_array printingFilePath, uint32_t simSeconds) noexcept
{
	FileStore *_ecv_null const file = OpenFile(printingFilePath, OpenMode::append, 0);
	bool ok = (file != nullptr);
	if (ok)
	{
		// Check whether there is already simulation info at the end of the file, in which case we should replace it
		constexpr size_t BufferSize = 100;
		String<BufferSize> buffer;
		const size_t bytesToRead = (size_t)min<FilePosition>(file->Length(), BufferSize);
		const FilePosition seekPos = file->Length() - bytesToRead;
		ok = file->Seek(seekPos);
		time_t lastModtime = 0;
		if (ok)
		{
			ok = (file->Read(buffer.GetRef().Pointer(), bytesToRead) == (int)bytesToRead);
			if (ok)
			{
				lastModtime = GetLastModifiedTime(printingFilePath);			// save the last modified time to that we can restore it later
				buffer[bytesToRead] = 0;										// this is OK because String<N> has N+1 bytes of storage
				const char *_ecv_array _ecv_null const pos = strstr(buffer.c_str(), FileInfoParser::SimulatedTimeString);
				if (pos != nullptr)
				{
					ok = file->Seek(seekPos + (size_t)(pos - buffer.c_str()));			// overwrite previous simulation time
				}
				if (ok)
				{
					buffer.printf("%s: %" PRIu32 "\n", FileInfoParser::SimulatedTimeString, simSeconds);
					ok = file->Write(buffer.c_str());
					if (ok)
					{
						ok = file->Truncate();									// truncate file in case we overwrote a previous longer simulation time
					}
				}
			}
		}
		if (!file->Close())
		{
			ok = false;
		}
		if (ok && lastModtime != 0)
		{
			ok = SetLastModifiedTime(printingFilePath, lastModtime);
		}
	}

	if (!ok)
	{
		reprap.GetPlatform().MessageF(ErrorMessage, "Failed to append simulated print time to file %s\n", printingFilePath);
	}
}

// Get information about the SD card and interface speed
MassStorage::InfoResult MassStorage::GetCardInfo(size_t slot, SdCardReturnedInfo& returnedInfo) noexcept
{
	if (slot >= GetNumVolumes())
	{
		return InfoResult::badSlot;
	}

	SdCardInfo& inf = info[slot];
	if (!inf.isMounted)
	{
		return InfoResult::noCard;
	}

	returnedInfo.cardCapacity = (uint64_t)sd_mmc_get_capacity(slot) * 1024;
	returnedInfo.speed = sd_mmc_get_interface_speed(slot, nullptr);
	String<StringLength50> path;
	path.printf("%u:/", slot);
	uint32_t freeClusters;
	FATFS *fs;
	const FRESULT fr = f_getfree(path.c_str(), &freeClusters, &fs);
	if (fr == FR_OK)
	{
		returnedInfo.clSize = fs->csize * FF_MAX_SS;
		returnedInfo.partitionSize = (uint64_t)(fs->n_fatent - 2) * returnedInfo.clSize;
		returnedInfo.freeSpace = (uint64_t)freeClusters * returnedInfo.clSize;
	}
	else
	{
		returnedInfo.clSize = 0;
		returnedInfo.cardCapacity = returnedInfo.partitionSize = returnedInfo.freeSpace = 0;
	}
	return InfoResult::ok;
}

const ObjectModel *_ecv_from MassStorage::GetVolume(size_t vol) noexcept
{
	return &info[vol];
}

// Functions called by FatFS to acquire/release mutual exclusion
extern "C"
{
	// Create a sync object. We already created it so just need to return success.
	int ff_mutex_create (int vol) noexcept
	{
		return 1;
	}

	// Lock sync object
	int ff_mutex_take (int vol) noexcept
	{
#if FF_LRU
		sharedVolMutex.Take();
#else
		info[vol].volMutex.Take();
#endif
		return 1;
	}

	// Unlock sync object
	void ff_mutex_give (int vol) noexcept
	{
#if FF_LRU
		sharedVolMutex.Release();
#else
		info[vol].volMutex.Release();
#endif
	}

	// Delete a sync object
	void ff_mutex_delete (int vol) noexcept
	{
		// nothing to do, we never delete the mutex
	}
}

#endif

// End

#pragma once

#include <Arduino.h>
#include <stdint.h>
#include "iec_bus.h"

enum class CbmFileType : uint8_t {
    DEL = 0x80,
    SEQ = 0x81,
    PRG = 0x82,
    USR = 0x83,
    REL = 0x84
};

struct CbmParsedFilename {
    char name[17];
    uint8_t nameLen;
    CbmFileType type;
    bool replace;
    bool isDirectory;
    bool hasWildcard;
};

struct CbmDirEntry {
    uint8_t fileType;
    uint8_t startTrack;
    uint8_t startSector;
    char name[17];
    uint16_t blockSize;
    uint8_t dirTrack;
    uint8_t dirSector;
    uint8_t slotOffset;
};

class ISectorStorage {
public:
    virtual ~ISectorStorage() = default;
    virtual bool requestSectorRead(uint8_t track, uint8_t sector) = 0;
    virtual bool requestSectorWrite(uint8_t track, uint8_t sector, const uint8_t* data) = 0;
};

enum class DosOpState : uint8_t {
    IDLE = 0,
    MOUNT_READ_HEADER,
    MOUNT_READ_BAM1,
    MOUNT_READ_BAM2,
    DIR_READ_SECTOR,
    LOAD_FIND_DIR,
    LOAD_READ_DATA,
    SAVE_CHECK_DIR,
    SAVE_FIND_FREE_SLOT,
    SAVE_WRITE_DATA,
    SAVE_READ_DIR,
    SAVE_WRITE_DIR,
    SAVE_FLUSH_BAM1,
    SAVE_FLUSH_BAM2,
    SCRATCH_SCAN_DIR,
    SCRATCH_FREE_CHAIN,
    SCRATCH_WRITE_DIR,
    SCRATCH_VERIFY_DIR,
    RENAME_SCAN_DIR,
    RENAME_WRITE_DIR,
    NEW_WRITE_HEADER,
    NEW_WRITE_BAM1,
    NEW_WRITE_BAM2,
    NEW_WRITE_DIR,
    VALIDATE_SCAN_DIR,
    VALIDATE_WALK_CHAIN,
    ERROR_STATE
};

class CbmDos1581 {
public:
    CbmDos1581();

    void attachStorage(ISectorStorage* storage);

    bool beginMountSystemTrack();
    bool isSystemMounted() const { return _sysMounted; }

    bool openChannel(uint8_t channel, const char* rawFilename, bool isWrite);
    void closeChannel(uint8_t channel);

    IecReadResult readNextByte(uint8_t channel, uint8_t& outByte, bool& outEoi);
    bool writeNextByte(uint8_t channel, uint8_t inByte);

    bool executeDosCommand(const char* cmd);

    void onSectorReadComplete(uint8_t track, uint8_t sector, const uint8_t* data);
    void onSectorWriteComplete(uint8_t track, uint8_t sector);
    void onStorageError(bool writeOperation);

    uint8_t getLastErrorCode() const { return _errCode; }
    const char* getStatusString();
    bool isReadActiveOnChannel(uint8_t channel) const {
        return _activeChannel == channel &&
               (_state == DosOpState::DIR_READ_SECTOR ||
                _state == DosOpState::LOAD_FIND_DIR ||
                _state == DosOpState::LOAD_READ_DATA);
    }

    bool isBusy() const {
        return _state == DosOpState::MOUNT_READ_HEADER ||
               _state == DosOpState::MOUNT_READ_BAM1 ||
               _state == DosOpState::MOUNT_READ_BAM2 ||
               _state == DosOpState::NEW_WRITE_HEADER ||
               _state == DosOpState::NEW_WRITE_BAM1 ||
               _state == DosOpState::NEW_WRITE_BAM2 ||
               _state == DosOpState::NEW_WRITE_DIR ||
               _state == DosOpState::SAVE_CHECK_DIR ||
               _state == DosOpState::SAVE_FIND_FREE_SLOT ||
               _state == DosOpState::SAVE_WRITE_DIR ||
               _state == DosOpState::SAVE_READ_DIR ||
               _state == DosOpState::SAVE_FLUSH_BAM1 ||
               _state == DosOpState::SAVE_FLUSH_BAM2 ||
               _state == DosOpState::SCRATCH_SCAN_DIR ||
               _state == DosOpState::SCRATCH_FREE_CHAIN ||
               _state == DosOpState::SCRATCH_WRITE_DIR ||
               _state == DosOpState::SCRATCH_VERIFY_DIR ||
               _state == DosOpState::RENAME_SCAN_DIR ||
               _state == DosOpState::RENAME_WRITE_DIR ||
               _state == DosOpState::DIR_READ_SECTOR ||
               _state == DosOpState::LOAD_FIND_DIR ||
               _state == DosOpState::LOAD_READ_DATA
               ;
    }
    DosOpState getState() { return _state; }
    
private:
    ISectorStorage* _storage;
    DosOpState _state;
    bool _sysMounted;

    uint8_t _secHeader[256];
    uint8_t _secBam1[256];
    uint8_t _secBam2[256];
    bool _bam1Dirty;
    bool _bam2Dirty;

    uint8_t _workBuf[384]; // 32 bytes per entry, 32 byte footer + 8 entries + 32 byte footer
    uint16_t _workIdx;
    uint16_t _workLen;
    uint32_t _dirBufferOffset;
    uint8_t _activeChannel;

    CbmParsedFilename _parsedName;
    CbmDirEntry _activeEntry;
    uint8_t _curTrack;
    uint8_t _curSector;
    uint8_t _nextTrack;
    uint8_t _nextSector;
    uint16_t _blocksWritten;
    bool _eofReached;

    // File management command working state
    char _targetPattern[17];
    char _renameNewName[17];
    char _formatDiskName[17];
    char _formatDiskId[3];
    uint16_t _scratchedCount;
    bool _dirModified;
    uint8_t _scratchSlot;
    bool _scratchWriteRetried;

    uint8_t _errCode;
    uint8_t _errTrack;
    uint8_t _errSector;
    char _statusStr[48];

    // Staging buffer for SAVE bytes arriving during async directory lookup
    uint8_t _saveStageBuf[256];
    uint16_t _saveStageLen = 0;
    bool _saveClosePending = false;
    bool _dirSectorInFlight = false;

    void flushSaveStaging();
    void continueScratchScan();
    
    void setError(uint8_t code, uint8_t track = 0, uint8_t sector = 0);
    void parseFilename(const char* raw, CbmParsedFilename& out);
    bool matchWildcard(const char* pattern, const char* candidate);
    void extractPetsciiName(const uint8_t* raw16, char* out17);
    void writePetsciiName(const char* inName, uint8_t* out16);

    bool isBlockFree(uint8_t track, uint8_t sector) const;
    void setBlockAllocated(uint8_t track, uint8_t sector, bool allocated);
    bool allocateNextFreeSector(uint8_t& outTrack, uint8_t& outSector);
    uint16_t countTotalFreeBlocks() const;
    void resetAllBamFree();

    void buildDirectoryHeaderBytes();
    void buildDirectoryEntryLine(const uint8_t* slot32);
    void buildDirectoryFooterBytes();

    bool flushDirtyBamOrIdle();
};

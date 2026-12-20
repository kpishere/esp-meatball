#pragma once

#include <Arduino.h>
#include <stdint.h>
#include "cbm_dos_1581.h"

class CbmDos1541 {
public:
    CbmDos1541();

    void attachStorage(ISectorStorage* storage);
    void setTrackCount(uint8_t trackCount) {
        _trackCount = trackCount == 40 ? 40 : 35;
    }
    bool beginMount();
    bool isSystemMounted() const { return _sysMounted; }
    bool isBusy() const;
    bool isReadActiveOnChannel(uint8_t channel) const;

    bool openChannel(uint8_t channel, const char* rawFilename, bool isWrite);
    void closeChannel(uint8_t channel);
    IecReadResult readNextByte(uint8_t channel, uint8_t& outByte, bool& outEoi);
    bool writeNextByte(uint8_t channel, uint8_t byte);
    bool executeDosCommand(const char* command);

    void onSectorReadComplete(uint8_t track, uint8_t sector, const uint8_t* data);
    void onStorageError(bool writeOperation);

    uint8_t getLastErrorCode() const { return _errCode; }
    const char* getStatusString();

private:
    enum class State : uint8_t {
        IDLE,
        MOUNT_READ_BAM,
        DIR_READ_SECTOR,
        LOAD_FIND_DIR,
        LOAD_READ_DATA,
        ERROR
    };

    ISectorStorage* _storage = nullptr;
    State _state = State::IDLE;
    bool _sysMounted = false;
    uint8_t _trackCount = 35;
    uint8_t _bam[256] = {};
    uint8_t _workBuf[384] = {};
    uint16_t _workIdx = 0;
    uint16_t _workLen = 0;
    uint32_t _dirBufferOffset = 0;
    uint8_t _activeChannel = 0xFF;
    uint8_t _curTrack = 0;
    uint8_t _curSector = 0;
    uint8_t _nextTrack = 0;
    uint8_t _nextSector = 0;
    bool _eofReached = false;
    bool _dirSectorInFlight = false;
    char _filename_[17] = {};
    bool _directoryRequest = false;
    bool _hasWildcard = false;
    uint8_t _errCode = 73;
    uint8_t _errTrack = 0;
    uint8_t _errSector = 0;
    char _statusStr[48] = "73,CBM DOS V2.6 1541,00,00\r";

    void setError(uint8_t code, uint8_t track = 0, uint8_t sector = 0);
    void parseFilename(const char* rawFilename);
    bool matchWildcard(const char* pattern, const char* candidate) const;
    void extractPetsciiName(const uint8_t* raw16, char* out17) const;
    bool requestRead(uint8_t track, uint8_t sector);
    void buildDirectoryHeader();
    void appendDirectoryEntry(const uint8_t* entry);
    void appendDirectoryFooter();
    uint16_t countFreeBlocks() const;
};

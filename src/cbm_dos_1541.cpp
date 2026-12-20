#include "cbm_dos_1541.h"
#include "debug_log.h"
#include <ctype.h>
#include <stdio.h>
#include <string.h>

namespace {
constexpr uint16_t BASIC_DIRECTORY_LOAD_ADDRESS = 0x0401;
constexpr uint8_t DIRECTORY_TRACK = 18;
constexpr uint8_t FIRST_DIRECTORY_SECTOR = 1;
constexpr uint8_t PRG_FILE_TYPE = 2;

uint8_t sectorsOnTrack(uint8_t track) {
    if (track <= 17) return 21;
    if (track <= 24) return 19;
    if (track <= 30) return 18;
    return 17;
}

void writeBasicLineLink(uint8_t* buffer, uint16_t lineOffset, uint32_t nextOffset) {
    uint16_t nextAddress =
        static_cast<uint16_t>(BASIC_DIRECTORY_LOAD_ADDRESS + nextOffset - 2);
    buffer[lineOffset] = static_cast<uint8_t>(nextAddress & 0xFF);
    buffer[lineOffset + 1] = static_cast<uint8_t>(nextAddress >> 8);
}
}

CbmDos1541::CbmDos1541() = default;

void CbmDos1541::attachStorage(ISectorStorage* storage) {
    _storage = storage;
}

bool CbmDos1541::beginMount() {
    if (_storage == nullptr) {
        setError(74);
        return false;
    }
    _sysMounted = false;
    _state = State::MOUNT_READ_BAM;
    _curTrack = DIRECTORY_TRACK;
    _curSector = 0;
    return requestRead(_curTrack, _curSector);
}

bool CbmDos1541::isBusy() const {
    return _state == State::MOUNT_READ_BAM ||
           _state == State::DIR_READ_SECTOR ||
           _state == State::LOAD_FIND_DIR ||
           _state == State::LOAD_READ_DATA;
}

bool CbmDos1541::isReadActiveOnChannel(uint8_t channel) const {
    return channel == _activeChannel &&
           (_state == State::DIR_READ_SECTOR ||
            _state == State::LOAD_FIND_DIR ||
            _state == State::LOAD_READ_DATA);
}

void CbmDos1541::setError(uint8_t code, uint8_t track, uint8_t sector) {
    _errCode = code;
    _errTrack = track;
    _errSector = sector;
    if (code != 0 && code != 73) {
        _state = State::ERROR;
    }
}

const char* CbmDos1541::getStatusString() {
    const char* message = "OK";
    switch (_errCode) {
        case 0: message = "OK"; break;
        case 20: message = "READ ERROR"; break;
        case 30: message = "SYNTAX ERROR"; break;
        case 62: message = "FILE NOT FOUND"; break;
        case 64: message = "FILE TYPE MISMATCH"; break;
        case 73: message = "CBM DOS V2.6 1541"; break;
        case 74: message = "DRIVE NOT READY"; break;
        default: message = "DOS ERROR"; break;
    }
    snprintf(_statusStr, sizeof(_statusStr), "%02u,%s,%02u,%02u\r",
             _errCode, message, _errTrack, _errSector);
    return _statusStr;
}

bool CbmDos1541::requestRead(uint8_t track, uint8_t sector) {
    if (_storage == nullptr || track == 0 || track > _trackCount ||
        sector >= sectorsOnTrack(track)) {
        setError(20, track, sector);
        return false;
    }
    _curTrack = track;
    _curSector = sector;
    if (!_storage->requestSectorRead(track, sector)) {
        setError(20, track, sector);
        return false;
    }
    return true;
}

void CbmDos1541::parseFilename(const char* rawFilename) {
    memset(_filename_, 0, sizeof(_filename_));
    _directoryRequest = false;
    _hasWildcard = false;
    if (rawFilename == nullptr || rawFilename[0] == '\0') {
        setError(30);
        return;
    }

    const char* p = rawFilename;
    if (*p == '@') ++p;
    if (*p == '0' && p[1] == ':') p += 2;
    else if (*p == ':') ++p;

    if (*p == '$') {
        _directoryRequest = true;
        ++p;
        if (*p == '0' && p[1] == ':') p += 2;
        else if (*p == ':') ++p;
    }

    size_t index = 0;
    while (*p != '\0' && *p != ',' && index < sizeof(_filename_) - 1) {
        if (*p == '*' || *p == '?') _hasWildcard = true;
        _filename_[index++] = *p++;
    }
    if (_directoryRequest && index == 0) {
        strcpy(_filename_, "*");
        _hasWildcard = true;
    }
}

bool CbmDos1541::matchWildcard(const char* pattern, const char* candidate) const {
    while (*pattern != '\0' && *candidate != '\0') {
        if (*pattern == '*') return true;
        if (*pattern != '?' &&
            toupper(static_cast<unsigned char>(*pattern)) !=
                toupper(static_cast<unsigned char>(*candidate))) {
            return false;
        }
        ++pattern;
        ++candidate;
    }
    if (*pattern == '*') return true;
    return *pattern == '\0' && *candidate == '\0';
}

void CbmDos1541::extractPetsciiName(const uint8_t* raw16, char* out17) const {
    uint8_t length = 16;
    while (length > 0 && raw16[length - 1] == 0xA0) --length;
    memcpy(out17, raw16, length);
    out17[length] = '\0';
}

bool CbmDos1541::openChannel(uint8_t channel, const char* rawFilename, bool isWrite) {
    if (!_sysMounted || _storage == nullptr) {
        setError(74);
        return false;
    }
    if (isBusy()) {
        setError(74);
        return false;
    }
    if (isWrite) {
        setError(30);
        return false;
    }

    setError(0);
    parseFilename(rawFilename);
    if (_errCode == 30) return false;

    _activeChannel = channel;
    _eofReached = false;
    _dirSectorInFlight = false;
    _workIdx = 0;
    _workLen = 0;
    _nextTrack = 0;
    _nextSector = 0;
    debugLogPrintf("[1541 OPEN] ch=%u name='%s'", channel, rawFilename);

    if (_directoryRequest) {
        _dirBufferOffset = 0;
        buildDirectoryHeader();
        _state = State::DIR_READ_SECTOR;
        _dirSectorInFlight = true;
        return requestRead(DIRECTORY_TRACK, FIRST_DIRECTORY_SECTOR);
    }

    _state = State::LOAD_FIND_DIR;
    return requestRead(DIRECTORY_TRACK, FIRST_DIRECTORY_SECTOR);
}

void CbmDos1541::closeChannel(uint8_t channel) {
    if (channel != _activeChannel) return;
    _state = State::IDLE;
    _activeChannel = 0xFF;
    _workIdx = 0;
    _workLen = 0;
    _eofReached = false;
    _dirSectorInFlight = false;
}

IecReadResult CbmDos1541::readNextByte(uint8_t channel, uint8_t& outByte, bool& outEoi) {
    (void)channel;
    if (_workIdx >= _workLen) {
        if (!_eofReached &&
            (_state == State::DIR_READ_SECTOR ||
             _state == State::LOAD_FIND_DIR ||
             _state == State::LOAD_READ_DATA)) {
            return IecReadResult::WAIT_ASYNC;
        }
        _state = State::IDLE;
        return IecReadResult::END_OR_ERROR;
    }

    outByte = _workBuf[_workIdx++];
    outEoi = _eofReached && _workIdx >= _workLen;
    if (outEoi) {
        _state = State::IDLE;
        _activeChannel = 0xFF;
    }

    if (_workIdx >= _workLen && !_eofReached) {
        if (_state == State::DIR_READ_SECTOR && !_dirSectorInFlight &&
            _nextTrack != 0) {
            _dirSectorInFlight = true;
            if (!requestRead(_nextTrack, _nextSector)) {
                _workIdx = 0;
                _workLen = 0;
                _eofReached = true;
            }
        } else if (_state == State::LOAD_READ_DATA && _nextTrack != 0) {
            if (!requestRead(_nextTrack, _nextSector)) {
                _workIdx = 0;
                _workLen = 0;
                _eofReached = true;
            }
        }
    }
    return IecReadResult::BYTE_READY;
}

bool CbmDos1541::writeNextByte(uint8_t channel, uint8_t byte) {
    (void)channel;
    (void)byte;
    setError(30);
    return false;
}

bool CbmDos1541::executeDosCommand(const char* command) {
    if (command == nullptr || command[0] == '\0') return true;
    char op = static_cast<char>(toupper(static_cast<unsigned char>(command[0])));
    if (op == 'I') return beginMount();
    setError(30);
    return false;
}

void CbmDos1541::onSectorReadComplete(uint8_t track, uint8_t sector,
                                      const uint8_t* data) {
    if (data == nullptr) {
        onStorageError(false);
        return;
    }

    switch (_state) {
        case State::MOUNT_READ_BAM:
            memcpy(_bam, data, sizeof(_bam));
            _sysMounted = true;
            _state = State::IDLE;
            setError(0);
            debugLogPrintln(F("[1541] BAM mounted"));
            break;

        case State::DIR_READ_SECTOR: {
            _dirSectorInFlight = false;
            _nextTrack = data[0];
            _nextSector = data[1];
            if (_workIdx >= _workLen) {
                _dirBufferOffset += _workLen;
                _workIdx = 0;
                _workLen = 0;
            }
            for (uint8_t slot = 0; slot < 8; ++slot) {
                const uint8_t* entry = &data[slot * 32];
                if ((entry[2] & 0x07) != 0) appendDirectoryEntry(entry);
            }
            if (_nextTrack == 0) {
                appendDirectoryFooter();
            } else if (_workIdx >= _workLen) {
                _dirSectorInFlight = true;
                if (!requestRead(_nextTrack, _nextSector)) {
                    _workIdx = 0;
                    _workLen = 0;
                    _eofReached = true;
                }
            }
            debugLogPrintf("[1541 DIR] T=%u S=%u next=%u/%u",
                           static_cast<unsigned>(track),
                           static_cast<unsigned>(sector),
                           static_cast<unsigned>(_nextTrack),
                           static_cast<unsigned>(_nextSector));
            break;
        }

        case State::LOAD_FIND_DIR: {
            uint8_t nextTrack = data[0];
            uint8_t nextSector = data[1];
            for (uint8_t slot = 0; slot < 8; ++slot) {
                const uint8_t* entry = &data[slot * 32];
                if ((entry[2] & 0x07) != PRG_FILE_TYPE) continue;

                char candidate[17];
                extractPetsciiName(&entry[5], candidate);
                if (!matchWildcard(_filename_, candidate)) continue;

                debugLogPrintf("[1541 LOAD] match '%s' start=%u/%u",
                               candidate,
                               static_cast<unsigned>(entry[3]),
                               static_cast<unsigned>(entry[4]));
                _state = State::LOAD_READ_DATA;
                if (!requestRead(entry[3], entry[4])) {
                    _workIdx = 0;
                    _workLen = 0;
                    _eofReached = true;
                }
                return;
            }
            if (nextTrack != 0) {
                if (!requestRead(nextTrack, nextSector)) {
                    setError(20, nextTrack, nextSector);
                }
            } else {
                setError(62);
            }
            break;
        }

        case State::LOAD_READ_DATA: {
            _nextTrack = data[0];
            _nextSector = data[1];
            if (_nextTrack == 0) {
                uint8_t validBytes = (_nextSector >= 1)
                    ? static_cast<uint8_t>(_nextSector - 1)
                    : 0;
                memcpy(_workBuf, &data[2], validBytes);
                _workLen = validBytes;
                _eofReached = true;
            } else {
                memcpy(_workBuf, &data[2], 254);
                _workLen = 254;
                _eofReached = false;
            }
            _workIdx = 0;
            debugLogPrintf("[1541 LOAD] data T=%u S=%u next=%u/%u",
                           static_cast<unsigned>(track),
                           static_cast<unsigned>(sector),
                           static_cast<unsigned>(_nextTrack),
                           static_cast<unsigned>(_nextSector));
            break;
        }

        default:
            break;
    }
}

void CbmDos1541::onStorageError(bool writeOperation) {
    setError(writeOperation ? 30 : 20, _curTrack, _curSector);
    _workIdx = 0;
    _workLen = 0;
    _eofReached = true;
    _dirSectorInFlight = false;
    if (_state == State::MOUNT_READ_BAM) _sysMounted = false;
}

void CbmDos1541::buildDirectoryHeader() {
    uint16_t index = 0;
    _workIdx = 0;
    _workLen = 0;
    _eofReached = false;
    _workBuf[index++] = 0x01;
    _workBuf[index++] = 0x04;
    _workBuf[index++] = 0;
    _workBuf[index++] = 0;
    _workBuf[index++] = 0;
    _workBuf[index++] = 0;
    _workBuf[index++] = 0x12;
    _workBuf[index++] = '"';
    for (uint8_t i = 0; i < 16; ++i) {
        uint8_t value = _bam[0x90 + i];
        _workBuf[index++] = (value == 0xA0 || value == 0) ? ' ' : value;
    }
    _workBuf[index++] = '"';
    _workBuf[index++] = ' ';
    _workBuf[index++] = _bam[0xA2] ? _bam[0xA2] : '0';
    _workBuf[index++] = _bam[0xA3] ? _bam[0xA3] : '0';
    _workBuf[index++] = ' ';
    _workBuf[index++] = _bam[0xA5] ? _bam[0xA5] : '2';
    _workBuf[index++] = _bam[0xA6] ? _bam[0xA6] : 'A';
    _workBuf[index++] = 0;
    writeBasicLineLink(_workBuf, 2, index);
    _workLen = index;
}

void CbmDos1541::appendDirectoryEntry(const uint8_t* entry) {
    if (static_cast<size_t>(_workLen) + 32U > sizeof(_workBuf)) return;
    uint16_t lineOffset = _workLen;
    uint16_t index = lineOffset;
    uint16_t blocks = static_cast<uint16_t>(entry[30]) |
                      (static_cast<uint16_t>(entry[31]) << 8);
    _workBuf[index++] = 0;
    _workBuf[index++] = 0;
    _workBuf[index++] = static_cast<uint8_t>(blocks & 0xFF);
    _workBuf[index++] = static_cast<uint8_t>(blocks >> 8);
    if (blocks < 10) _workBuf[index++] = ' ';
    if (blocks < 100) _workBuf[index++] = ' ';
    if (blocks < 1000) _workBuf[index++] = ' ';
    _workBuf[index++] = '"';
    bool closedQuote = false;
    for (uint8_t i = 0; i < 16; ++i) {
        uint8_t value = entry[5 + i];
        if (value == 0xA0 && !closedQuote) {
            _workBuf[index++] = '"';
            closedQuote = true;
        }
        _workBuf[index++] = value == 0xA0 ? ' ' : value;
    }
    _workBuf[index++] = closedQuote ? ' ' : '"';
    uint8_t rawType = entry[2];
    _workBuf[index++] = (rawType & 0x80) ? ' ' : '*';
    const char* type = "DEL";
    switch (rawType & 0x07) {
        case 1: type = "SEQ"; break;
        case 2: type = "PRG"; break;
        case 3: type = "USR"; break;
        case 4: type = "REL"; break;
    }
    _workBuf[index++] = type[0];
    _workBuf[index++] = type[1];
    _workBuf[index++] = type[2];
    _workBuf[index++] = (rawType & 0x40) ? '<' : ' ';
    _workBuf[index++] = 0;
    writeBasicLineLink(_workBuf, lineOffset, _dirBufferOffset + index);
    _workLen = index;
}

uint16_t CbmDos1541::countFreeBlocks() const {
    uint16_t total = 0;
    for (uint8_t track = 1; track <= _trackCount; ++track) {
        total += _bam[4 + (track - 1) * 4];
    }
    return total;
}

void CbmDos1541::appendDirectoryFooter() {
    if (_workIdx >= _workLen) {
        _dirBufferOffset += _workLen;
        _workIdx = 0;
        _workLen = 0;
    }
    uint16_t lineOffset = _workLen;
    uint16_t freeBlocks = countFreeBlocks();
    _workBuf[_workLen++] = 0;
    _workBuf[_workLen++] = 0;
    _workBuf[_workLen++] = static_cast<uint8_t>(freeBlocks & 0xFF);
    _workBuf[_workLen++] = static_cast<uint8_t>(freeBlocks >> 8);
    constexpr char footer[] = "BLOCKS FREE.             ";
    for (char value : footer) {
        if (value == '\0') break;
        _workBuf[_workLen++] = static_cast<uint8_t>(value);
    }
    _workBuf[_workLen++] = 0;
    writeBasicLineLink(_workBuf, lineOffset, _dirBufferOffset + _workLen);
    _workBuf[_workLen++] = 0;
    _workBuf[_workLen++] = 0;
    _eofReached = true;
}

#include "cbm_dos_1581.h"
#include "debug_log.h"
#include <string.h>
#include <stdio.h>
#include <ctype.h>

static constexpr uint16_t BASIC_DIRECTORY_LOAD_ADDRESS = 0x0401;

static void writeBasicLineLink(uint8_t* buffer, uint16_t lineOffset, uint32_t nextOffset)
{
    uint16_t nextAddress = static_cast<uint16_t>(BASIC_DIRECTORY_LOAD_ADDRESS + nextOffset - 2);
    buffer[lineOffset] = static_cast<uint8_t>(nextAddress & 0xFF);
    buffer[lineOffset + 1] = static_cast<uint8_t>(nextAddress >> 8);
}

CbmDos1581::CbmDos1581()
    : _storage(nullptr),
      _state(DosOpState::IDLE),
      _sysMounted(false),
      _bam1Dirty(false),
      _bam2Dirty(false),
      _workIdx(0),
      _workLen(0),
      _dirBufferOffset(0),
      _activeChannel(0xFF),
      _curTrack(0),
      _curSector(0),
      _nextTrack(0),
      _nextSector(0),
      _blocksWritten(0),
      _eofReached(false),
      _scratchedCount(0),
      _dirModified(false),
      _scratchSlot(0),
      _errCode(73),
      _errTrack(0),
      _errSector(0)
{
    memset(_secHeader, 0, sizeof(_secHeader));
    memset(_secBam1, 0, sizeof(_secBam1));
    memset(_secBam2, 0, sizeof(_secBam2));
    memset(_workBuf, 0, sizeof(_workBuf));
    memset(&_parsedName, 0, sizeof(_parsedName));
    memset(&_activeEntry, 0, sizeof(_activeEntry));
    memset(_targetPattern, 0, sizeof(_targetPattern));
    memset(_renameNewName, 0, sizeof(_renameNewName));
    memset(_formatDiskName, 0, sizeof(_formatDiskName));
    memset(_formatDiskId, 0, sizeof(_formatDiskId));
    snprintf(_statusStr, sizeof(_statusStr), "73,CBM DOS V10 1581 NFS,00,00\r");
}

void CbmDos1581::attachStorage(ISectorStorage *storage)
{
    _storage = storage;
}

void CbmDos1581::setError(uint8_t code, uint8_t track, uint8_t sector)
{
    _errCode = code;
    _errTrack = track;
    _errSector = sector;
    if (code != 0 && code != 1 && code != 73)
    {
        _state = DosOpState::ERROR_STATE;
    }
}

const char *CbmDos1581::getStatusString()
{
    const char *msg = "OK";
    switch (_errCode)
    {
    case 0:
        msg = "OK";
        break;
    case 1:
        msg = "FILES SCRATCHED";
        break;
    case 20:
        msg = "READ ERROR";
        break;
    case 25:
        msg = "WRITE ERROR";
        break;
    case 30:
        msg = "SYNTAX ERROR";
        break;
    case 33:
        msg = "SYNTAX ERROR";
        break;
    case 34:
        msg = "SYNTAX ERROR";
        break;
    case 60:
        msg = "WRITE FILE OPEN";
        break;
    case 61:
        msg = "FILE NOT OPEN";
        break;
    case 62:
        msg = "FILE NOT FOUND";
        break;
    case 63:
        msg = "FILE EXISTS";
        break;
    case 64:
        msg = "FILE TYPE MISMATCH";
        break;
    case 70:
        msg = "NO CHANNEL";
        break;
    case 71:
        msg = "DIR ERROR";
        break;
    case 72:
        msg = "DISK FULL";
        break;
    case 73:
        msg = "CBM DOS V10 1581 NFS";
        break;
    case 74:
        msg = "DRIVE NOT READY";
        break;
    default:
        msg = "DOS ERROR";
        break;
    }
    snprintf(_statusStr, sizeof(_statusStr), "%02u,%s,%02u,%02u\r",
             _errCode, msg, _errTrack, _errSector);
    return _statusStr;
}

bool CbmDos1581::beginMountSystemTrack()
{
    if (!_storage)
        return false;
    _sysMounted = false;
    _bam1Dirty = false;
    _bam2Dirty = false;
    _state = DosOpState::MOUNT_READ_HEADER;
    return _storage->requestSectorRead(40, 0);
}

void CbmDos1581::parseFilename(const char *raw, CbmParsedFilename &out)
{
    memset(&out, 0, sizeof(out));
    out.type = CbmFileType::PRG;

    if (!raw || raw[0] == '\0')
    {
        setError(34);
        return;
    }

    const char *p = raw;
    if (*p == '@')
    {
        out.replace = true;
        p++;
    }
    if (*p == '0' && *(p + 1) == ':')
    {
        p += 2;
    }
    else if (*p == ':')
    {
        p++;
    }

    if (*p == '$')
    {
        out.isDirectory = true;
        p++;
        if (*p == '0' && *(p + 1) == ':')
            p += 2;
        else if (*p == ':')
            p++;
    }

    uint8_t idx = 0;
    while (*p != '\0' && *p != ',' && idx < 16)
    {
        if (*p == '*' || *p == '?')
        {
            out.hasWildcard = true;
        }
        out.name[idx++] = *p++;
    }
    out.name[idx] = '\0';
    out.nameLen = idx;

    if (out.isDirectory && idx == 0)
    {
        strcpy(out.name, "*");
        out.nameLen = 1;
        out.hasWildcard = true;
    }

    if (*p == ',')
    {
        p++;
        char t = toupper((unsigned char)*p);
        if (t == 'P')
            out.type = CbmFileType::PRG;
        else if (t == 'S')
            out.type = CbmFileType::SEQ;
        else if (t == 'U')
            out.type = CbmFileType::USR;
        else if (t == 'D')
            out.type = CbmFileType::DEL;
        else if (t == 'L')
            out.type = CbmFileType::REL;
    }
}

bool CbmDos1581::matchWildcard(const char *pattern, const char *candidate)
{
    while (*pattern && *candidate)
    {
        if (*pattern == '*')
            return true;
        if (*pattern != '?' &&
            toupper(static_cast<unsigned char>(*pattern)) !=
                toupper(static_cast<unsigned char>(*candidate)))
            return false;
        pattern++;
        candidate++;
    }
    if (*pattern == '*')
        return true;
    return (*pattern == '\0' && *candidate == '\0');
}

void CbmDos1581::extractPetsciiName(const uint8_t *raw16, char *out17)
{
    uint8_t len = 16;
    while (len > 0 && raw16[len - 1] == 0xA0)
    {
        len--;
    }
    memcpy(out17, raw16, len);
    out17[len] = '\0';
}

void CbmDos1581::writePetsciiName(const char *inName, uint8_t *out16)
{
    memset(out16, 0xA0, 16);
    size_t len = strlen(inName);
    if (len > 16)
        len = 16;
    memcpy(out16, inName, len);
}

bool CbmDos1581::isBlockFree(uint8_t track, uint8_t sector) const
{
    if (track < 1 || track > 80 || sector >= 40)
        return false;
    const uint8_t *bam = (track <= 40) ? _secBam1 : _secBam2;
    uint8_t relTrack = (track <= 40) ? (track - 1) : (track - 41);
    uint16_t offset = 0x10 + (relTrack * 6);
    uint8_t byteIdx = 1 + (sector / 8);
    uint8_t bitMask = (1U << (sector % 8));
    return (bam[offset + byteIdx] & bitMask) != 0;
}

void CbmDos1581::setBlockAllocated(uint8_t track, uint8_t sector, bool allocated)
{
    if (track < 1 || track > 80 || sector >= 40)
        return;
    uint8_t *bam = (track <= 40) ? _secBam1 : _secBam2;
    uint8_t relTrack = (track <= 40) ? (track - 1) : (track - 41);
    uint16_t offset = 0x10 + (relTrack * 6);
    uint8_t byteIdx = 1 + (sector / 8);
    uint8_t bitMask = (1U << (sector % 8));

    bool currentlyFree = (bam[offset + byteIdx] & bitMask) != 0;
    if (allocated && currentlyFree)
    {
        bam[offset + byteIdx] &= ~bitMask;
        if (bam[offset] > 0)
            bam[offset]--;
        if (track <= 40)
            _bam1Dirty = true;
        else
            _bam2Dirty = true;
    }
    else if (!allocated && !currentlyFree)
    {
        bam[offset + byteIdx] |= bitMask;
        if (bam[offset] < 40)
            bam[offset]++;
        if (track <= 40)
            _bam1Dirty = true;
        else
            _bam2Dirty = true;
    }
}

void CbmDos1581::resetAllBamFree()
{
    for (uint8_t t = 1; t <= 80; ++t)
    {
        uint8_t *bam = (t <= 40) ? _secBam1 : _secBam2;
        uint8_t relTrack = (t <= 40) ? (t - 1) : (t - 41);
        uint16_t offset = 0x10 + (relTrack * 6);
        bam[offset] = 40;
        bam[offset + 1] = 0xFF;
        bam[offset + 2] = 0xFF;
        bam[offset + 3] = 0xFF;
        bam[offset + 4] = 0xFF;
        bam[offset + 5] = 0xFF;
    }
    // Reserve Track 40 system sectors 0 (header), 1 (BAM1), 2 (BAM2), 3 (first dir)
    setBlockAllocated(40, 0, true);
    setBlockAllocated(40, 1, true);
    setBlockAllocated(40, 2, true);
    setBlockAllocated(40, 3, true);
    _bam1Dirty = true;
    _bam2Dirty = true;
}

bool CbmDos1581::allocateNextFreeSector(uint8_t &outTrack, uint8_t &outSector)
{
    for (int delta = 1; delta <= 40; ++delta)
    {
        uint8_t candidates[2] = {
            (uint8_t)(40 - delta),
            (uint8_t)(40 + delta)};
        for (int c = 0; c < 2; ++c)
        {
            uint8_t t = candidates[c];
            if (t < 1 || t > 80 || t == 40)
                continue;
            const uint8_t *bam = (t <= 40) ? _secBam1 : _secBam2;
            uint8_t relTrack = (t <= 40) ? (t - 1) : (t - 41);
            uint16_t offset = 0x10 + (relTrack * 6);
            if (bam[offset] > 0)
            {
                for (uint8_t s = 0; s < 40; ++s)
                {
                    if (isBlockFree(t, s))
                    {
                        setBlockAllocated(t, s, true);
                        outTrack = t;
                        outSector = s;
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

uint16_t CbmDos1581::countTotalFreeBlocks() const
{
    uint16_t total = 0;
    for (uint8_t t = 1; t <= 80; ++t)
    {
        if (t == 40)
            continue;
        const uint8_t *bam = (t <= 40) ? _secBam1 : _secBam2;
        uint8_t relTrack = (t <= 40) ? (t - 1) : (t - 41);
        uint16_t offset = 0x10 + (relTrack * 6);
        total += bam[offset];
    }
    return total;
}

bool CbmDos1581::flushDirtyBamOrIdle()
{
    if (_bam1Dirty)
    {
        _state = DosOpState::SAVE_FLUSH_BAM1;
        return _storage->requestSectorWrite(40, 1, _secBam1);
    }
    if (_bam2Dirty)
    {
        _state = DosOpState::SAVE_FLUSH_BAM2;
        return _storage->requestSectorWrite(40, 2, _secBam2);
    }
    _state = DosOpState::IDLE;
    return true;
}

bool CbmDos1581::executeDosCommand(const char *cmd)
{
    if (!cmd || cmd[0] == '\0')
        return true;
    if (!_storage)
    {
        setError(74);
        return false;
    }

    // Strip trailing CR/LF
    char clean[64];
    size_t len = strlen(cmd);
    if (len >= sizeof(clean))
        len = sizeof(clean) - 1;
    memcpy(clean, cmd, len);
    clean[len] = '\0';
    while (len > 0 && (clean[len - 1] == '\r' || clean[len - 1] == '\n'))
    {
        clean[--len] = '\0';
    }

    char op = toupper((unsigned char)clean[0]);

    // 1. INITIALIZE (I or I0)
    if (op == 'I')
    {
        setError(0);

        // Clear pending work
        _saveClosePending = false;
        _workIdx = 0;
        _workLen = 0;
        _eofReached = false;
        memset(_parsedName.name, 0, sizeof(_parsedName.name));

        return beginMountSystemTrack();
    }

    // 2. NEW / FORMAT (N0:DISKNAME,ID or N:DISKNAME,ID)
    if (op == 'N')
    {
        if (clean[1] != ':' && !(clean[1] == '0' && clean[2] == ':'))
        {
            setError(30);
            return false;
        }
        const char *p = clean + ((clean[1] == ':') ? 2 : 3);
        // Clear pending work
        _saveClosePending = false;
        _workIdx = 0;
        _workLen = 0;
        _eofReached = false;
        memset(_parsedName.name, 0, sizeof(_parsedName.name));

        const char *comma = strchr(p, ',');
        memset(_formatDiskName, 0, sizeof(_formatDiskName));
        if (comma)
        {
            size_t nLen = comma - p;
            if (nLen > 16)
                nLen = 16;
            memcpy(_formatDiskName, p, nLen);
            _formatDiskId[0] = comma[1] ? comma[1] : '0';
            _formatDiskId[1] = (comma[1] && comma[2]) ? comma[2] : '0';
            _formatDiskId[2] = '\0';
        }
        else
        {
            // Short format (re-clear directory & BAM without changing ID)
            strncpy(_formatDiskName, p, 16);
            _formatDiskId[0] = _secHeader[0x16] ? (char)_secHeader[0x16] : '0';
            _formatDiskId[1] = _secHeader[0x17] ? (char)_secHeader[0x17] : '0';
            _formatDiskId[2] = '\0';
        }

        // Build fresh Track 40 Sector 0 Header
        memset(_secHeader, 0, 256);
        _secHeader[0x00] = 40;
        _secHeader[0x01] = 3;
        _secHeader[0x02] = 'D';
        _secHeader[0x03] = 0x00;
        writePetsciiName(_formatDiskName, &_secHeader[0x04]);
        _secHeader[0x14] = 0xA0;
        _secHeader[0x15] = 0xA0;
        _secHeader[0x16] = (uint8_t)_formatDiskId[0];
        _secHeader[0x17] = (uint8_t)_formatDiskId[1];
        _secHeader[0x18] = 0xA0;
        _secHeader[0x19] = '3';
        _secHeader[0x1A] = 'D';
        _secHeader[0x1B] = 0xA0;
        _secHeader[0x1C] = 0xA0;

        // Build fresh BAM Sector 1 (Tracks 1-40)
        memset(_secBam1, 0, 256);
        _secBam1[0x00] = 40;
        _secBam1[0x01] = 2;
        _secBam1[0x02] = 'D';
        _secBam1[0x03] = 0xBB;
        _secBam1[0x04] = (uint8_t)_formatDiskId[0];
        _secBam1[0x05] = (uint8_t)_formatDiskId[1];
        _secBam1[0x06] = 0xC0;

        // Build fresh BAM Sector 2 (Tracks 41-80)
        memset(_secBam2, 0, 256);
        _secBam2[0x00] = 0x00;
        _secBam2[0x01] = 0xFF;
        _secBam2[0x02] = 'D';
        _secBam2[0x03] = 0xBB;
        _secBam2[0x04] = (uint8_t)_formatDiskId[0];
        _secBam2[0x05] = (uint8_t)_formatDiskId[1];
        _secBam2[0x06] = 0xC0;

        resetAllBamFree();
        _sysMounted = true;
        _state = DosOpState::NEW_WRITE_HEADER;
        return _storage->requestSectorWrite(40, 0, _secHeader);
    }

    if (!_sysMounted)
    {
        setError(74);
        return false;
    }

    // 3. SCRATCH (S0:PATTERN or S:PATTERN)
    if (op == 'S')
    {
        const char *p = strchr(clean, ':');
        if (!p || *(p + 1) == '\0')
        {
            setError(34);
            return false;
        }
        strncpy(_targetPattern, p + 1, 16);
        _targetPattern[16] = '\0';
        debugLogPrintf("[DOS SCRATCH] pattern='%s'", _targetPattern);
        _scratchedCount = 0;
        _dirModified = false;
        _scratchSlot = 0;
        _scratchWriteRetried = false;
        _curTrack = 40;
        _curSector = 3;
        _state = DosOpState::SCRATCH_SCAN_DIR;
        return _storage->requestSectorRead(_curTrack, _curSector);
    }

    // 4. RENAME (R0:NEWNAME=OLDNAME or R:NEWNAME=OLDNAME)
    if (op == 'R')
    {
        const char *p = strchr(clean, ':');
        const char *eq = strchr(clean, '=');
        if (!p || !eq || eq <= p + 1 || *(eq + 1) == '\0')
        {
            setError(34);
            return false;
        }
        size_t newLen = eq - (p + 1);
        if (newLen > 16)
            newLen = 16;
        memcpy(_renameNewName, p + 1, newLen);
        _renameNewName[newLen] = '\0';

        strncpy(_targetPattern, eq + 1, 16);
        _targetPattern[16] = '\0';
        debugLogPrintf("[DOS RENAME] new='%s' old='%s'",
                       _renameNewName, _targetPattern);

        _curTrack = 40;
        _curSector = 3;
        _state = DosOpState::RENAME_SCAN_DIR;
        return _storage->requestSectorRead(_curTrack, _curSector);
    }

    // 5. VALIDATE (V or V0)
    if (op == 'V')
    {
        resetAllBamFree();
        _curTrack = 40;
        _curSector = 3;
        _state = DosOpState::VALIDATE_SCAN_DIR;
        return _storage->requestSectorRead(_curTrack, _curSector);
    }

    setError(30);
    return false;
}

bool CbmDos1581::openChannel(uint8_t channel, const char *rawFilename, bool isWrite)
{
    if (!_sysMounted || !_storage)
    {
        setError(74);
        return false;
    }

    // Do not clobber an active background SAVE write-back (data -> dir -> BAM)
    if (_state != DosOpState::IDLE && _state != DosOpState::ERROR_STATE)
    {
        debugLogPrintf("[OPEN REJECT] ch=%u name='%s' state=%d", channel, rawFilename, (int)_state);

        setError(74);
        return false;
    }

    parseFilename(rawFilename, _parsedName);
    if (_errCode == 34)
        return false;

    _activeChannel = channel;
    _eofReached = false;
    _dirSectorInFlight = false;
    _workIdx = 0;
    _workLen = 0;

    debugLogPrintf("[OPEN] ch=%u name='%s' state=%d", channel, rawFilename, (int)_state);

    if (_parsedName.isDirectory && !isWrite)
    {
        _dirBufferOffset = 0;
        buildDirectoryHeaderBytes();
        _curTrack = 40;
        _curSector = 3;
        _state = DosOpState::DIR_READ_SECTOR;
        return _storage->requestSectorRead(_curTrack, _curSector);
    }

    if (!isWrite)
    {
        _curTrack = 40;
        _curSector = 3;
        _state = DosOpState::LOAD_FIND_DIR;
        return _storage->requestSectorRead(_curTrack, _curSector);
    }
    else
    {
        if (_parsedName.hasWildcard)
        {
            setError(33);
            return false;
        }
        _curTrack = 40;
        _curSector = 3;
        _blocksWritten = 0;
        _saveStageLen = 0;
        _saveClosePending = false;
        _state = DosOpState::SAVE_CHECK_DIR;
        return _storage->requestSectorRead(_curTrack, _curSector);
    }
}

void CbmDos1581::closeChannel(uint8_t channel)
{
    (void)channel;
    debugLogPrintf("[DOS CLOSE] ch=%u state=%d stage=%u blocks=%u",
        channel, (int)_state, _saveStageLen, _blocksWritten);

    if (_state == DosOpState::SAVE_CHECK_DIR || _state == DosOpState::SAVE_FIND_FREE_SLOT)
    {
        _saveClosePending = true;
        return;
    }
    if (_state == DosOpState::SAVE_WRITE_DATA)
    {
        _workBuf[0] = 0x00;
        _workBuf[1] = (_workIdx > 0) ? (uint8_t)(_workIdx - 1) : 1;
        while (_workIdx < 256)
        {
            _workBuf[_workIdx++] = 0x00;
        }
        _blocksWritten++;
        _state = DosOpState::SAVE_WRITE_DIR;
        _storage->requestSectorWrite(_curTrack, _curSector, _workBuf);
        return;
    }
    _state = DosOpState::IDLE;
    _activeChannel = 0xFF;
    _workIdx = 0;
    _workLen = 0;
    _eofReached = false;
    _dirSectorInFlight = false;
}

IecReadResult CbmDos1581::readNextByte(uint8_t channel, uint8_t &outByte, bool &outEoi)
{
    (void)channel;

    if (_workIdx >= _workLen) {
        if (!_eofReached && (_state == DosOpState::DIR_READ_SECTOR ||
                             _state == DosOpState::LOAD_FIND_DIR ||
                             _state == DosOpState::LOAD_READ_DATA)) {
            return IecReadResult::WAIT_ASYNC;
        }
        _state = DosOpState::IDLE;
        return IecReadResult::END_OR_ERROR;
    }

    outByte = _workBuf[_workIdx++];
    outEoi = (_eofReached && _workIdx >= _workLen);
    if (outEoi) {
        _state = DosOpState::IDLE;
    }

    if (_workIdx >= _workLen && !_eofReached)
    {
        if (_state == DosOpState::DIR_READ_SECTOR)
        {
            // Only request the next sector if a sector read isn't already in flight AND _nextTrack != 0
            if (!_dirSectorInFlight && _nextTrack != 0)
            {
                _dirSectorInFlight = true;
                _curTrack = _nextTrack;
                _curSector = _nextSector;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
        }
        else if (_state == DosOpState::LOAD_READ_DATA)
        {
            if (_nextTrack != 0)
            {
                _curTrack = _nextTrack;
                _curSector = _nextSector;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
        }
    }
    return IecReadResult::BYTE_READY;
}

bool CbmDos1581::writeNextByte(uint8_t channel, uint8_t inByte)
{
    (void)channel;

    // Buffer incoming bytes while async directory lookup is still in flight
    if (_state == DosOpState::SAVE_CHECK_DIR || _state == DosOpState::SAVE_FIND_FREE_SLOT)
    {
        if (_saveStageLen < sizeof(_saveStageBuf))
        {
            _saveStageBuf[_saveStageLen++] = inByte;
            return true;
        }
        setError(74);
        return false;
    }

    if (_state != DosOpState::SAVE_WRITE_DATA)
        return false;

    if (_workIdx == 0)
    {
        uint8_t nextT = 0, nextS = 0;
        if (!allocateNextFreeSector(nextT, nextS))
        {
            setError(72);
            return false;
        }
        if (_blocksWritten == 0)
        {
            _activeEntry.startTrack = nextT;
            _activeEntry.startSector = nextS;
        }
        _curTrack = nextT;
        _curSector = nextS;
        _workIdx = 2;
    }

    _workBuf[_workIdx++] = inByte;

    if (_workIdx == 256)
    {
        uint8_t nextT = 0, nextS = 0;
        if (!allocateNextFreeSector(nextT, nextS))
        {
            setError(72);
            return false;
        }
        _workBuf[0] = nextT;
        _workBuf[1] = nextS;
        _blocksWritten++;
        _storage->requestSectorWrite(_curTrack, _curSector, _workBuf);

        _curTrack = nextT;
        _curSector = nextS;
        _workIdx = 2;
    }
    return true;
}

void CbmDos1581::onSectorReadComplete(uint8_t track, uint8_t sector, const uint8_t *data)
{
    switch (_state)
    {
        case DosOpState::MOUNT_READ_HEADER:
            memcpy(_secHeader, data, 256);
            _state = DosOpState::MOUNT_READ_BAM1;
            _storage->requestSectorRead(40, 1);
            break;

        case DosOpState::MOUNT_READ_BAM1:
            memcpy(_secBam1, data, 256);
            _state = DosOpState::MOUNT_READ_BAM2;
            _storage->requestSectorRead(40, 2);
            break;

        case DosOpState::MOUNT_READ_BAM2:
            memcpy(_secBam2, data, 256);
            _sysMounted = true;
            _state = DosOpState::IDLE;
            break;

        case DosOpState::DIR_READ_SECTOR: {
            debugLogPrintf("[DIR SEC] T=%u S=%u next=%u/%u", track, sector, data[0], data[1]);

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
                if ((entry[2] & 0x07) != 0) {
                    char candidate[17];
                    extractPetsciiName(&entry[5], candidate);
                    debugLogPrintf("[DIR ENTRY] type=%02X name='%s'",
                                   static_cast<unsigned>(entry[2]), candidate);
                    if (matchWildcard(_parsedName.name, candidate)) {
                        buildDirectoryEntryLine(entry);
                    }
                }
            }
            if (_nextTrack == 0) {
                buildDirectoryFooterBytes();
            } else if (_workIdx >= _workLen) {
                _dirSectorInFlight = true;
                _curTrack = _nextTrack;
                _curSector = _nextSector;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            break;
        }

        case DosOpState::LOAD_FIND_DIR:
        {
            uint8_t nextT = data[0];
            uint8_t nextS = data[1];
            for (uint8_t slot = 0; slot < 8; ++slot)
            {
                const uint8_t *entry = &data[slot * 32];
                if ((entry[2] & 0x07) != 0)
                {
                    char candidate[17];
                    extractPetsciiName(&entry[5], candidate);
                    if (matchWildcard(_parsedName.name, candidate))
                    {
                        debugLogPrintf("[DOS LOAD] match '%s' type=%02X start=%u/%u blocks=%u",
                                       candidate,
                                       static_cast<unsigned>(entry[2]),
                                       static_cast<unsigned>(entry[3]),
                                       static_cast<unsigned>(entry[4]),
                                       static_cast<unsigned>(entry[30] |
                                           (static_cast<uint16_t>(entry[31]) << 8)));
                        _curTrack = entry[3];
                        _curSector = entry[4];
                        _state = DosOpState::LOAD_READ_DATA;
                        _storage->requestSectorRead(_curTrack, _curSector);
                        return;
                    }
                }
            }
            if (nextT != 0)
            {
                _curTrack = nextT;
                _curSector = nextS;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            else
            {
                setError(62);
            }
            break;
        }

        case DosOpState::LOAD_READ_DATA:
        {
            _nextTrack = data[0];
            _nextSector = data[1];
            debugLogPrintf("[DOS LOAD] data T=%u S=%u next=%u/%u first=%02X%02X",
                           static_cast<unsigned>(track),
                           static_cast<unsigned>(sector),
                           static_cast<unsigned>(_nextTrack),
                           static_cast<unsigned>(_nextSector),
                           static_cast<unsigned>(data[2]),
                           static_cast<unsigned>(data[3]));
            if (_nextTrack == 0)
            {
                uint8_t validBytes = (_nextSector >= 1) ? (_nextSector - 1) : 0;
                memcpy(_workBuf, &data[2], validBytes);
                _workIdx = 0;
                _workLen = validBytes;
                _eofReached = true;
            }
            else
            {
                memcpy(_workBuf, &data[2], 254);
                _workIdx = 0;
                _workLen = 254;
                _eofReached = false;
            }
            break;
        }

        case DosOpState::SAVE_READ_DIR:
        {
            // debugLogPrintln(F("[DOS] SAVE reading dir"));
            memcpy(_workBuf, data, 256);
            if (_activeEntry.dirTrack == 40 && _activeEntry.dirSector == 3 && _workBuf[0] == 0 && _workBuf[1] == 0)
            {
                _workBuf[0] = 0x00;
                _workBuf[1] = 0xFF;
            }
            uint8_t *slot = &_workBuf[_activeEntry.slotOffset];
            memset(slot, 0, 32);
            slot[2] = static_cast<uint8_t>(_parsedName.type);
            slot[3] = _activeEntry.startTrack;
            slot[4] = _activeEntry.startSector;
            writePetsciiName(_parsedName.name, &slot[5]);
            slot[30] = static_cast<uint8_t>(_blocksWritten & 0xFF);
            slot[31] = static_cast<uint8_t>((_blocksWritten >> 8) & 0xFF);

            _state = DosOpState::SAVE_FLUSH_BAM1;
            _storage->requestSectorWrite(_activeEntry.dirTrack, _activeEntry.dirSector, _workBuf);
            break;
        }

        case DosOpState::SAVE_CHECK_DIR:
        {
            uint8_t nextT = data[0];
            uint8_t nextS = data[1];
            for (uint8_t slot = 0; slot < 8; ++slot)
            {
                const uint8_t *entry = &data[slot * 32];
                if ((entry[2] & 0x07) != 0)
                {
                    char candidate[17];
                    extractPetsciiName(&entry[5], candidate);
                    if (strcmp(_parsedName.name, candidate) == 0)
                    {
                        if (!_parsedName.replace)
                        {
                            setError(63);
                            return;
                        }
                        // Reuse existing slot for @: overwrite
                        _activeEntry.dirTrack = _curTrack;
                        _activeEntry.dirSector = _curSector;
                        _activeEntry.slotOffset = slot * 32;
                        _workIdx = 0;
                        _state = DosOpState::SAVE_WRITE_DATA;
                        flushSaveStaging();
                        if (_saveClosePending)
                        {
                            _saveClosePending = false;
                            closeChannel(1);
                        }    
                        return;
                    }
                }
            }
            if (nextT != 0)
            {
                _curTrack = nextT;
                _curSector = nextS;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            else
            {
                _curTrack = 40;
                _curSector = 3;
                _state = DosOpState::SAVE_FIND_FREE_SLOT;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            break;
        }

        case DosOpState::SAVE_FIND_FREE_SLOT:
        {
            uint8_t nextT = data[0];
            uint8_t nextS = data[1];
            for (uint8_t slot = 0; slot < 8; ++slot)
            {
                const uint8_t *entry = &data[slot * 32];
                if ((entry[2] & 0x07) == 0)
                {
                    _activeEntry.dirTrack = _curTrack;
                    _activeEntry.dirSector = _curSector;
                    _activeEntry.slotOffset = slot * 32;
                    _workIdx = 0;
                    _state = DosOpState::SAVE_WRITE_DATA;
                    flushSaveStaging();
                    if (_saveClosePending)
                    {
                        _saveClosePending = false;
                        closeChannel(1);
                    }
                    return;
                }
            }
            if (nextT != 0)
            {
                _curTrack = nextT;
                _curSector = nextS;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            else
            {
                setError(72);
            }
            break;
        }

        // --- SCRATCH (S0:) ---
        case DosOpState::SCRATCH_SCAN_DIR:
        {
            memcpy(_workBuf, data, 256);
            _nextTrack = _workBuf[0];
            _nextSector = _workBuf[1];
            _scratchSlot = 0;
            continueScratchScan();
            break;
        }

        case DosOpState::SCRATCH_FREE_CHAIN:
        {
            setBlockAllocated(track, sector, false);
            uint8_t chainNextT = data[0];
            uint8_t chainNextS = data[1];
            if (chainNextT >= 1 && chainNextT <= 80 && chainNextS < 40)
            {
                _storage->requestSectorRead(chainNextT, chainNextS);
            }
            else
            {
                continueScratchScan();
            }
            break;
        }

        case DosOpState::SCRATCH_VERIFY_DIR:
        {
            if (memcmp(data, _workBuf, 256) != 0)
            {
                uint16_t offset = 0;
                while (offset < 256 && data[offset] == _workBuf[offset])
                {
                    offset++;
                }

                debugLogPrintf("[DOS SCRATCH] verify mismatch at offset=%u expected=%02X actual=%02X",
                               static_cast<unsigned>(offset),
                               static_cast<unsigned>(_workBuf[offset]),
                               static_cast<unsigned>(data[offset]));
                if (!_scratchWriteRetried)
                {
                    _scratchWriteRetried = true;
                    _state = DosOpState::SCRATCH_WRITE_DIR;
                    _storage->requestSectorWrite(_curTrack, _curSector, _workBuf);
                }
                else
                {
                    setError(25, _curTrack, _curSector);
                    flushDirtyBamOrIdle();
                }
                break;
            }

            debugLogPrintf("[DOS SCRATCH] directory T=%u S=%u read-back verified",
                           static_cast<unsigned>(_curTrack),
                           static_cast<unsigned>(_curSector));
            _scratchWriteRetried = false;
            if (_nextTrack != 0)
            {
                _curTrack = _nextTrack;
                _curSector = _nextSector;
                _state = DosOpState::SCRATCH_SCAN_DIR;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            else
            {
                setError(1, _scratchedCount, 0);
                flushDirtyBamOrIdle();
            }
            break;
        }

        // --- RENAME (R0:NEW=OLD) ---
        case DosOpState::RENAME_SCAN_DIR:
        {
            memcpy(_workBuf, data, 256);
            uint8_t nextT = _workBuf[0];
            uint8_t nextS = _workBuf[1];

            for (uint8_t slot = 0; slot < 8; ++slot)
            {
                uint8_t *entry = &_workBuf[slot * 32];
                if ((entry[2] & 0x07) != 0)
                {
                    char candidate[17];
                    extractPetsciiName(&entry[5], candidate);
                    if (strcasecmp(_targetPattern, candidate) == 0)
                    {
                        debugLogPrintf("[DOS RENAME] match '%s' -> '%s'",
                                       candidate, _renameNewName);
                        writePetsciiName(_renameNewName, &entry[5]);
                        _state = DosOpState::RENAME_WRITE_DIR;
                        _storage->requestSectorWrite(_curTrack, _curSector, _workBuf);
                        return;
                    }
                }
            }

            if (nextT != 0)
            {
                _curTrack = nextT;
                _curSector = nextS;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            else
            {
                debugLogPrintf("[DOS RENAME] not found '%s'", _targetPattern);
                setError(62);
            }
            break;
        }

        // --- VALIDATE (V0) ---
        case DosOpState::VALIDATE_SCAN_DIR:
        {
            memcpy(_workBuf, data, 256);
            setBlockAllocated(_curTrack, _curSector, true);
            _nextTrack = _workBuf[0];
            _nextSector = _workBuf[1];

            for (uint8_t slot = 0; slot < 8; ++slot)
            {
                uint8_t *entry = &_workBuf[slot * 32];
                uint8_t typeByte = entry[2];
                if ((typeByte & 0x07) != 0)
                {
                    // Remove unclosed ("splat") files
                    if ((typeByte & 0x80) == 0)
                    {
                        entry[2] = 0x00;
                        _dirModified = true;
                    }
                    else if (!_dirModified)
                    {
                        uint8_t chainT = entry[3];
                        uint8_t chainS = entry[4];
                        if (chainT >= 1 && chainT <= 80 && chainS < 40 && isBlockFree(chainT, chainS))
                        {
                            _state = DosOpState::VALIDATE_WALK_CHAIN;
                            _storage->requestSectorRead(chainT, chainS);
                            return;
                        }
                    }
                }
            }

            if (_dirModified)
            {
                _dirModified = false;
                _storage->requestSectorWrite(_curTrack, _curSector, _workBuf);
            }
            else if (_nextTrack != 0)
            {
                _curTrack = _nextTrack;
                _curSector = _nextSector;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            else
            {
                setError(0);
                flushDirtyBamOrIdle();
            }
            break;
        }

        case DosOpState::VALIDATE_WALK_CHAIN:
        {
            setBlockAllocated(track, sector, true);
            uint8_t chainNextT = data[0];
            uint8_t chainNextS = data[1];
            if (chainNextT >= 1 && chainNextT <= 80 && chainNextS < 40 && isBlockFree(chainNextT, chainNextS))
            {
                _storage->requestSectorRead(chainNextT, chainNextS);
            }
            else
            {
                _state = DosOpState::VALIDATE_SCAN_DIR;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            break;
        }

        default:
            break;
    }
}

void CbmDos1581::flushSaveStaging()
{
    for (uint16_t i = 0; i < _saveStageLen; ++i)
    {
        writeNextByte(1, _saveStageBuf[i]);
    }
    _saveStageLen = 0;
    if (_saveClosePending)
    {
        _saveClosePending = false;
        closeChannel(1);
    }
}

void CbmDos1581::continueScratchScan()
{
    while (_scratchSlot < 8)
    {
        uint8_t *entry = &_workBuf[_scratchSlot++ * 32];
        if ((entry[2] & 0x07) == 0)
        {
            continue;
        }

        char candidate[17];
        extractPetsciiName(&entry[5], candidate);
        bool matches = matchWildcard(_targetPattern, candidate);
        if (!matches && (entry[2] & 0x07) == 2)
        {
            char candidateWithType[21];
            size_t candidateLen = strlen(candidate);
            memcpy(candidateWithType, candidate, candidateLen);
            memcpy(candidateWithType + candidateLen, ".PRG", 5);
            matches = matchWildcard(_targetPattern, candidateWithType);
        }
        if (!matches)
        {
            continue;
        }

        uint8_t chainT = entry[3];
        uint8_t chainS = entry[4];
        debugLogPrintf("[DOS SCRATCH] match '%s' chain=%u/%u",
                       candidate, static_cast<unsigned>(chainT),
                       static_cast<unsigned>(chainS));
        entry[2] = 0x00;
        _scratchedCount++;
        _dirModified = true;

        if (chainT >= 1 && chainT <= 80 && chainS < 40)
        {
            _state = DosOpState::SCRATCH_FREE_CHAIN;
            _storage->requestSectorRead(chainT, chainS);
            return;
        }
    }

    if (_dirModified)
    {
        _dirModified = false;
        _state = DosOpState::SCRATCH_WRITE_DIR;
        _storage->requestSectorWrite(_curTrack, _curSector, _workBuf);
    }
    else if (_nextTrack != 0)
    {
        _curTrack = _nextTrack;
        _curSector = _nextSector;
        _state = DosOpState::SCRATCH_SCAN_DIR;
        _storage->requestSectorRead(_curTrack, _curSector);
    }
    else
    {
        setError(1, _scratchedCount, 0);
        debugLogPrintf("[DOS SCRATCH] complete, files scratched=%u",
                       static_cast<unsigned>(_scratchedCount));
        flushDirtyBamOrIdle();
    }
}

void CbmDos1581::onSectorWriteComplete(uint8_t track, uint8_t sector)
{
    switch (_state)
    {
        case DosOpState::SAVE_WRITE_DIR:
            debugLogPrintln(F("[DOS] SAVE writing dir"));
            _state = DosOpState::SAVE_READ_DIR;
            _storage->requestSectorRead(_activeEntry.dirTrack, _activeEntry.dirSector);
            break;

        case DosOpState::SAVE_FLUSH_BAM1:
            if (_bam1Dirty)
            {
                _bam1Dirty = false;
                _state = DosOpState::SAVE_FLUSH_BAM2;
                _storage->requestSectorWrite(40, 1, _secBam1);
            }
            else if (_bam2Dirty)
            {
                _bam2Dirty = false;
                _state = DosOpState::SAVE_FLUSH_BAM2;
                _storage->requestSectorWrite(40, 2, _secBam2);
            }
            else
            {
                debugLogPrintln(F("[DOS BAM1] SAVE idle"));
                _state = DosOpState::IDLE;
            }
            break;

        case DosOpState::SAVE_FLUSH_BAM2:
            if (_bam2Dirty)
            {
                _bam2Dirty = false;
                _storage->requestSectorWrite(40, 2, _secBam2);
            }
            else
            {
                debugLogPrintln(F("[DOS BAM2] SAVE idle"));
                _state = DosOpState::IDLE;
            }
            break;

        case DosOpState::SCRATCH_WRITE_DIR:
            debugLogPrintf("[DOS SCRATCH] directory T=%u S=%u write complete; verifying",
                           static_cast<unsigned>(track), static_cast<unsigned>(sector),
                           static_cast<unsigned>(_scratchedCount));
            _state = DosOpState::SCRATCH_VERIFY_DIR;
            _storage->requestSectorRead(_curTrack, _curSector);
            break;

        case DosOpState::RENAME_WRITE_DIR:
            debugLogPrintln(F("[DOS RENAME] directory write complete"));
            setError(0);
            _state = DosOpState::IDLE;
            break;

        case DosOpState::NEW_WRITE_HEADER:
            _state = DosOpState::NEW_WRITE_BAM1;
            _storage->requestSectorWrite(40, 1, _secBam1);
            break;

        case DosOpState::NEW_WRITE_BAM1:
            _bam1Dirty = false;
            _state = DosOpState::NEW_WRITE_BAM2;
            _storage->requestSectorWrite(40, 2, _secBam2);
            break;

        case DosOpState::NEW_WRITE_BAM2:
            _bam2Dirty = false;
            memset(_workBuf, 0, 256);
            _workBuf[0] = 0x00;
            _workBuf[1] = 0xFF;
            _state = DosOpState::NEW_WRITE_DIR;
            _storage->requestSectorWrite(40, 3, _workBuf);
            break;

        case DosOpState::NEW_WRITE_DIR:
            debugLogPrintln(F("[DOS] FORMAT complete"));
            setError(0);
            _state = DosOpState::IDLE;
            break;

        case DosOpState::VALIDATE_SCAN_DIR:
            if (_nextTrack != 0)
            {
                _curTrack = _nextTrack;
                _curSector = _nextSector;
                _storage->requestSectorRead(_curTrack, _curSector);
            }
            else
            {
                setError(0);
                flushDirtyBamOrIdle();
            }
            break;

        default:
            break;
    }
}

void CbmDos1581::onStorageError(bool writeOperation)
{
    if (_state == DosOpState::MOUNT_READ_HEADER ||
        _state == DosOpState::MOUNT_READ_BAM1 ||
        _state == DosOpState::MOUNT_READ_BAM2)
    {
        _sysMounted = false;
        _state = DosOpState::ERROR_STATE;
    }

    _workIdx = 0;
    _workLen = 0;
    _eofReached = true;
    _dirSectorInFlight = false;
    _saveStageLen = 0;
    _saveClosePending = false;
    setError(writeOperation ? 25 : 20, _curTrack, _curSector);
}

void CbmDos1581::buildDirectoryHeaderBytes()
{
    uint16_t idx = 0;
    _workIdx = 0;
    _workLen = 0;
    _eofReached = false;
    
    _workBuf[idx++] = 0x01;
    _workBuf[idx++] = 0x04;
    _workBuf[idx++] = 0x00;
    _workBuf[idx++] = 0x00;
    _workBuf[idx++] = 0x00;
    _workBuf[idx++] = 0x00;
    _workBuf[idx++] = 0x12;
    _workBuf[idx++] = '"';

    for (uint8_t i = 0; i < 16; ++i)
    {
        uint8_t c = _secHeader[0x04 + i];
        _workBuf[idx++] = (c == 0xA0 || c == 0x00) ? ' ' : c;
    }

    _workBuf[idx++] = '"';
    _workBuf[idx++] = ' ';
    _workBuf[idx++] = _secHeader[0x16] ? _secHeader[0x16] : '0';
    _workBuf[idx++] = _secHeader[0x17] ? _secHeader[0x17] : '0';
    _workBuf[idx++] = ' ';
    _workBuf[idx++] = _secHeader[0x19] ? _secHeader[0x19] : '3';
    _workBuf[idx++] = _secHeader[0x1A] ? _secHeader[0x1A] : 'D';
    _workBuf[idx++] = 0x00;

    writeBasicLineLink(_workBuf, 2, _dirBufferOffset + idx);
    _workIdx = 0;
    _workLen = idx;
}

void CbmDos1581::buildDirectoryEntryLine(const uint8_t *slot32)
{
    if (static_cast<size_t>(_workLen) + 32U > sizeof(_workBuf))
        return;
    uint16_t lineOffset = _workLen;
    uint16_t idx = lineOffset;

    uint16_t blocks = slot32[30] | ((uint16_t)slot32[31] << 8);
    _workBuf[idx++] = 0x00;
    _workBuf[idx++] = 0x00;
    _workBuf[idx++] = (uint8_t)(blocks & 0xFF);
    _workBuf[idx++] = (uint8_t)((blocks >> 8) & 0xFF);

    if (blocks < 10)
        _workBuf[idx++] = ' ';
    if (blocks < 100)
        _workBuf[idx++] = ' ';
    if (blocks < 1000)
        _workBuf[idx++] = ' ';

    _workBuf[idx++] = '"';
    bool closedQuote = false;
    for (uint8_t i = 0; i < 16; ++i)
    {
        uint8_t c = slot32[5 + i];
        if (c == 0xA0 && !closedQuote)
        {
            _workBuf[idx++] = '"';
            closedQuote = true;
        }
        _workBuf[idx++] = (c == 0xA0) ? ' ' : c;
    }
    if (!closedQuote)
        _workBuf[idx++] = '"';
    else
        _workBuf[idx++] = ' ';

    uint8_t rawType = slot32[2];
    _workBuf[idx++] = (rawType & 0x80) ? ' ' : '*';

    const char *typeStr = "DEL";
    switch (rawType & 0x07)
    {
    case 1:
        typeStr = "SEQ";
        break;
    case 2:
        typeStr = "PRG";
        break;
    case 3:
        typeStr = "USR";
        break;
    case 4:
        typeStr = "REL";
        break;
    }
    _workBuf[idx++] = typeStr[0];
    _workBuf[idx++] = typeStr[1];
    _workBuf[idx++] = typeStr[2];
    _workBuf[idx++] = (rawType & 0x40) ? '<' : ' ';
    _workBuf[idx++] = 0x00;

    writeBasicLineLink(_workBuf, lineOffset, _dirBufferOffset + idx);
    _workLen = idx;
}

void CbmDos1581::buildDirectoryFooterBytes()
{
    // If previous bytes in _workBuf have already been read, reset both index and length together!
    if (_workIdx >= _workLen) {
        _dirBufferOffset += _workLen;
        _workIdx = 0;
        _workLen = 0;
    }

    uint16_t freeBlocks = countTotalFreeBlocks();
    uint16_t lineOffset = _workLen;
    _workBuf[_workLen++] = 0x00;
    _workBuf[_workLen++] = 0x00;
    _workBuf[_workLen++] = static_cast<uint8_t>(freeBlocks & 0xFF);
    _workBuf[_workLen++] = static_cast<uint8_t>((freeBlocks >> 8) & 0xFF);

    const char* footer = "BLOCKS FREE.             ";
    for (size_t i = 0; footer[i] != '\0'; ++i) {
        _workBuf[_workLen++] = static_cast<uint8_t>(footer[i]);
    }
    _workBuf[_workLen++] = 0x00; // End of BASIC line
    writeBasicLineLink(_workBuf, lineOffset, _dirBufferOffset + _workLen);
    _workBuf[_workLen++] = 0x00; // End of BASIC program (link low)
    _workBuf[_workLen++] = 0x00; // End of BASIC program (link high)
    _eofReached = true;
}

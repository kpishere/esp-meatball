#include "drive_1581.h"
#include "debug_log.h"
#include <LittleFS.h>
#include <ESP8266WiFi.h>
#include <cstring>
#include <cstdio>

namespace {
constexpr const char* CONFIG_PATH = "/drive1581.cfg";
constexpr uint32_t D81_TOTAL_BYTES = 819200UL; // 80 tracks * 40 sectors * 256 bytes

void appendU16LE(uint8_t* buf, size_t& pos, uint16_t val) {
    buf[pos++] = val & 0xFF;
    buf[pos++] = (val >> 8) & 0xFF;
}
} // namespace

char petsciiToAsciiChar(uint8_t c) {
    if (c >= 0x41 && c <= 0x5A) {
        // Unshifted C64 keys ('a'..'z' in SHIFT+C= mode) -> lowercase ASCII
        return static_cast<char>(c + 0x20);
    }
    if (c >= 0xC1 && c <= 0xDA) {
        // Shifted C64 keys ('A'..'Z' in SHIFT+C= mode) -> uppercase ASCII
        return static_cast<char>(c - 0x80);
    }
    if (c >= 0x61 && c <= 0x7A) {
        // Alternate lowercase range -> uppercase ASCII
        return static_cast<char>(c - 0x20);
    }
    if (c == 0xA4) {
        // PETSCII underscore graphic -> ASCII '_'
        return '_';
    }
    return static_cast<char>(c);
} // namespace

void convertPetsciiPayloadToAscii(char* str) {
    for (size_t i = 0; str[i] != '\0'; ++i) {
        str[i] = petsciiToAsciiChar(static_cast<uint8_t>(str[i]));
    }
} // namespace


Drive1581::Drive1581(KernelReactor& reactor, IecBus& iecBus, NfsClient& nfsClient)
    : reactor_(reactor), iecBus_(iecBus), nfsClient_(nfsClient), dos_() {
        memset(openNameBuf_, 0, sizeof(openNameBuf_));
        memset(channelOpen_, 0, sizeof(channelOpen_));
        memset(openNameLen_, 0, sizeof(openNameLen_));
}

void Drive1581::begin() {
    if (!LittleFS.begin()) {
        // debugLogPrintln(F("[FS] LittleFS mount failed, formatting..."));
        LittleFS.format();
        if (!LittleFS.begin()) {
            // debugLogPrintln(F("[FS] LittleFS mount failed after format!"));
        }
    }
    loadConfig();
    dos_.attachStorage(this);
}

void Drive1581::poll() {
    // 1. Strict BUS_IDLE: Safe to start deferred commands, opens, and closes
    //    (Guarantees 0x3F UNLISTEN has finished and ATN is back HIGH)
    if (iecBus_.isIdle()) {
        if (cmdPending_) {
            cmdPending_ = false;
            debugLogPrintf("[CMD15] len=%u cmd='%s'", cmdLen_, cmdBuf_);
            parseChannel15Command(reinterpret_cast<const uint8_t*>(cmdBuf_), cmdLen_);
            cmdLen_ = 0;
        }

        if (pendingCloseMask_ != 0) {
            for (uint8_t ch = 0; ch < 15; ++ch) {
                if (pendingCloseMask_ & (1U << ch)) {
                    pendingCloseMask_ &= ~(1U << ch);
                    dos_.closeChannel(ch);
                    break;
                }
            }
        }

        if (!dos_.isBusy() && pendingOpenMask_ != 0) {
            for (uint8_t ch = 0; ch < 15; ++ch) {
                if (pendingOpenMask_ & (1U << ch)) {
                    pendingOpenMask_ &= ~(1U << ch);
                    bool isWrite = (ch == 1) || (strstr(openNameBuf_[ch], ",W") != nullptr);
                    channelOpen_[ch] = dos_.openChannel(ch, openNameBuf_[ch], isWrite);
                    openNameLen_[ch] = 0;
                    break; // Process one channel per poll() to keep loop latency tiny
                }
            }
        }
    }

    // 2. Non-blocking async NFS pump: Safe even while holding CLK low in TALK_DATA_LOOP
    bool canNet = iecBus_.isIdle() || iecBus_.isWaitingTalk() || dos_.isBusy();

    if (deferredSectorRead_ && nfsClient_.isReady() && canNet) {
        deferredSectorRead_ = false;
        uint32_t offset = (static_cast<uint32_t>(activeTrack_ - 1) * 40U + activeSector_) * 256U;
        nfsClient_.readAsync(offset, 256, sectorBuf_);
    } else if (deferredSectorWrite_ && nfsClient_.isReady() && canNet) {
        deferredSectorWrite_ = false;
        uint32_t offset = (static_cast<uint32_t>(activeTrack_ - 1) * 40U + activeSector_) * 256U;
        debugLogPrintf("[NFS WR] T=%u S=%u off=0x%X b0=%02X b1=%02X b2=%02X",
            activeTrack_, activeSector_, offset, sectorBuf_[0], sectorBuf_[1], sectorBuf_[2]);

        nfsClient_.writeAsync(offset, 256, sectorBuf_);
    } else if (deferredDirRead_ && nfsClient_.isReady() && canNet) {
        deferredDirRead_ = false;
        nfsClient_.readDirAsync(0);
    }
}

bool Drive1581::requestSectorRead(uint8_t track, uint8_t sector) {
    if (track < 1 || track > 80 || sector >= 40) {
        return false;
    }
    activeTrack_ = track;
    activeSector_ = sector;

    // Defer UDP packet transmission until the active IEC ATN/LISTEN frame completes
    if (!iecBus_.isIdle() || !nfsClient_.isReady()) {
        deferredSectorRead_ = true;
        return true;
    }

    uint32_t offset = (static_cast<uint32_t>(track - 1) * 40U + sector) * 256U;
    if (!nfsClient_.readAsync(offset, 256, sectorBuf_)) {
        deferredSectorRead_ = true;
    }
    return true;
}

bool Drive1581::requestSectorWrite(uint8_t track, uint8_t sector, const uint8_t* data) {
    if (track < 1 || track > 80 || sector >= 40 || data == nullptr) {
        return false;
    }
    activeTrack_ = track;
    activeSector_ = sector;
    memcpy(sectorBuf_, data, 256);

    if (!iecBus_.isIdle() || !nfsClient_.isReady()) {
        deferredSectorWrite_ = true;
        return true;
    }

    uint32_t offset = (static_cast<uint32_t>(track - 1) * 40U + sector) * 256U;
    if (!nfsClient_.writeAsync(offset, 256, sectorBuf_)) {
        deferredSectorWrite_ = true;
    }
    return true;
}

bool Drive1581::loadConfig() {
    if (!LittleFS.exists(CONFIG_PATH)) return false;
    File f = LittleFS.open(CONFIG_PATH, "r");
    if (!f) return false;
    size_t n = f.read(reinterpret_cast<uint8_t*>(&cfg_), sizeof(cfg_));
    f.close();
    return n == sizeof(cfg_);
}

bool Drive1581::saveConfig() {
    File f = LittleFS.open(CONFIG_PATH, "w");
    if (!f) return false;
    size_t n = f.write(reinterpret_cast<const uint8_t*>(&cfg_), sizeof(cfg_));
    f.close();
    return n == sizeof(cfg_);
}

void Drive1581::setStatus(uint8_t code, const char* msg, uint8_t track, uint8_t sector) {
    snprintf(statusStr_, sizeof(statusStr_), "%02u,%s,%02u,%02u\r", code, msg, track, sector);
    statusPos_ = 0;
}

void Drive1581::handleReactorEvent(const ReactorEvent& ev) {
    switch (ev.type) {
        case EventType::WIFI_CONNECTED:
            if (cfg_.nfsServer[0] != '\0' && cfg_.nfsExport[0] != '\0') {
                nfsClient_.begin(cfg_.nfsServer, cfg_.nfsExport, cfg_.imageName);
            }
            break;

        case EventType::NFS_MOUNTED:
            debugLogPrintf("[NFS] Mounted! arg1=%u", ev.arg1);
            if (ev.arg1 == 1) {
                // Image handle resolved -> mount Track 40 header & BAM
                dos_.beginMountSystemTrack();
                setStatus(0, "IMAGE MOUNTED");
            } else {
                setStatus(0, "EXPORT MOUNTED");
            }
            break;

        case EventType::NFS_IMAGE_CREATED:
            if (provState_ == ImageProvisionState::CREATING_FILE) {
                provState_ = ImageProvisionState::WRITING_ZERO_BLOCKS;
                provOffset_ = 0;
                advanceNewD81Provisioning();
            }
            break;

        case EventType::NFS_DIR_LISTED:
            buildExportDirectoryBasic();
            setStatus(0, "DIR LIST READY", ev.arg1, 0);
            break;

        case EventType::NFS_SECTOR_READY:
            dos_.onSectorReadComplete(activeTrack_, activeSector_, sectorBuf_);
            break;

        case EventType::NFS_SECTOR_WRITTEN:
            if (provState_ == ImageProvisionState::WRITING_ZERO_BLOCKS) {
                provOffset_ += sizeof(zeroChunk_);
                advanceNewD81Provisioning();
            } else {
                dos_.onSectorWriteComplete(activeTrack_, activeSector_);
                if (provState_ == ImageProvisionState::FORMATTING_1581 && dos_.isSystemMounted()) {
                    provState_ = ImageProvisionState::IDLE;
                    saveConfig();
                    setStatus(0, "D81 CREATED");
                }
            }
            break;

        case EventType::NFS_IO_FAILED:
            deferredSectorRead_ = false;
            deferredSectorWrite_ = false;
            deferredDirRead_ = false;
            if (static_cast<NfsIoOperation>(ev.arg1) == NfsIoOperation::DIRECTORY_READ) {
                browseExportMode_ = false;
                browseBasicLen_ = 0;
                browseBasicPos_ = 0;
                setStatus(74, "NFS DIRECTORY READ FAILED", 0,
                          static_cast<uint8_t>(ev.arg2));
            } else {
                bool writeOperation =
                    static_cast<NfsIoOperation>(ev.arg1) == NfsIoOperation::SECTOR_WRITE;
                dos_.onStorageError(writeOperation);
                provState_ = ImageProvisionState::IDLE;
                setStatus(74, writeOperation ? "NFS WRITE FAILED" : "NFS READ FAILED",
                          activeTrack_, activeSector_);
            }
            break;

        case EventType::NFS_ERROR:
            // debugLogPrintf("[NFS] Error code=%u", ev.arg1);
            provState_ = ImageProvisionState::IDLE;
            setStatus(74, "DRIVE NOT READY", 0, static_cast<uint8_t>(ev.arg1));
            break;

        default:
            break;
    }
}

void Drive1581::onIecOpen(uint8_t channel) {
    if (channel < 15) {
        if (pendingCloseMask_ & (1U << channel)) {
            pendingCloseMask_ &= ~(1U << channel);
            dos_.closeChannel(channel);
        }
        pendingOpenMask_ &= ~(1U << channel);
        channelOpen_[channel] = false;
        openNameLen_[channel] = 0;
        openNameBuf_[channel][0] = '\0';
        if (channel == 0) {
            browseExportMode_ = false;
        }
    }
}

void Drive1581::onIecClose(uint8_t channel) {
    if (channel >= 15) return;
    channelOpen_[channel] = false;
    openNameLen_[channel] = 0;
    pendingOpenMask_ &= ~(1U << channel);
    if (browseExportMode_ && channel == 0) {
        browseExportMode_ = false;
        return;
    }
    pendingCloseMask_ |= (1U << channel);
}

bool Drive1581::onIecWriteByte(uint8_t channel, uint8_t byte, bool eoi) {
    if (channel >= 16) return false;

    if (channel < 15 && (pendingCloseMask_ & (1U << channel))) {
        pendingCloseMask_ &= ~(1U << channel);
        dos_.closeChannel(channel);
    }
    
    // 1. Channel 15: CBM DOS / Wi-Fi / NFS Command Channel
    if (channel == 15) {
        if (cmdLen_ < sizeof(cmdBuf_) - 1) {
            cmdBuf_[cmdLen_++] = static_cast<char>(byte);
            cmdBuf_[cmdLen_] = '\0';
        }
        if (eoi || byte == '\r') {
            cmdPending_ = true; // Keep cmdLen_ intact until poll() executes it!
        }
        return true;
    }

    // 2. If OPEN was deferred via pendingOpenMask_, flush it now before streaming data bytes
    if (channel < 15 && (pendingOpenMask_ & (1U << channel))) {
        pendingOpenMask_ &= ~(1U << channel);
        bool isWrite = (channel == 1) || (strstr(openNameBuf_[channel], ",W") != nullptr);
        channelOpen_[channel] = dos_.openChannel(channel, openNameBuf_[channel], isWrite);
        openNameLen_[channel] = 0;
    }

    // 3. Channels 0-14: If channel is already open, stream file payload bytes (SAVE)
    if (channelOpen_[channel]) {
        return dos_.writeNextByte(channel, byte);
    }

    // 4. Otherwise, accumulate filename bytes during OPEN secondary address phase
    if (openNameLen_[channel] < sizeof(openNameBuf_[0]) - 1) {
        openNameBuf_[channel][openNameLen_[channel]++] = static_cast<char>(byte);
        openNameBuf_[channel][openNameLen_[channel]] = '\0';
    }

    if (eoi) {
        // Special prefix "$:*.D81" or "$@" lists .D81 images in the NFS export
        if (channel == 0 &&
            (strncmp(openNameBuf_[0], "$:*.D81", 7) == 0 || strncmp(openNameBuf_[0], "$@", 2) == 0)) {
            browseExportMode_ = true;
            browseBasicPos_ = 0;
            nfsClient_.readDirAsync(0);
            openNameLen_[channel] = 0;
            return true;
        }

        // Defer dos_.openChannel() until UNLISTEN (0x3F) + ATN HIGH in Drive1581::poll()
        pendingOpenMask_ |= (1U << channel);
        return true;
    }

    return true;
}

IecReadResult Drive1581::onIecReadByte(uint8_t channel, uint8_t& outByte, bool& outEoi) {
    if (channel < 15 && (pendingCloseMask_ & (1U << channel))) {
        pendingCloseMask_ &= ~(1U << channel);
        dos_.closeChannel(channel);
    }

    // Flush any deferred OPEN on channels 0-14 before reading the first byte!
    if (channel < 15 && (pendingOpenMask_ & (1U << channel))) {
        if (dos_.isBusy()) {
            return IecReadResult::WAIT_ASYNC; // Hold CLK low until previous SAVE/FORMAT completes
        }
        debugLogPrintf("[RD OPEN] ch=%u name='%s' dosState=%d", channel, openNameBuf_[channel], (int)dos_.getState());

        pendingOpenMask_ &= ~(1U << channel);
        bool isWrite = (channel == 1) || (strstr(openNameBuf_[channel], ",W") != nullptr);
        channelOpen_[channel] = dos_.openChannel(channel, openNameBuf_[channel], isWrite);
        openNameLen_[channel] = 0;
    }

    // 1. Channel 15: Stream CBM DOS ASCII error/status message
    if (channel == 15) {
        if (statusPos_ == 0) {
            if (statusStr_[0] == '\0') {
                setStatus(0, "OK", 0, 0);
            }
            strncpy(statusTxBuf_, statusStr_, sizeof(statusTxBuf_) - 1);
            statusTxBuf_[sizeof(statusTxBuf_) - 1] = '\0';
            statusTxLen_ = strlen(statusTxBuf_);
            setStatus(0, "OK", 0, 0);
        }

        if (statusPos_ >= statusTxLen_) {
            statusPos_ = 0;
            return IecReadResult::END_OR_ERROR;
        }

        outByte = static_cast<uint8_t>(statusTxBuf_[statusPos_++]);
        outEoi = (statusPos_ >= statusTxLen_);
        if (outEoi) {
            statusPos_ = 0;
        }
        return IecReadResult::BYTE_READY;
    }

    // 2. NFS Export Directory Browser Mode (LOAD "$:*.D81",8)
    if (browseExportMode_ && channel == 0) {
        if (browseBasicLen_ == 0) {
            // Still waiting on async NFSPROC3_READDIR reply
            return IecReadResult::WAIT_ASYNC;
        }
        if (browseBasicPos_ >= browseBasicLen_) {
            browseBasicPos_ = 0;
            browseExportMode_ = false;
            return IecReadResult::END_OR_ERROR;
        }
        outByte = browseBasicBuf_[browseBasicPos_++];
        outEoi = (browseBasicPos_ >= browseBasicLen_);
        if (outEoi) {
            browseBasicPos_ = 0;
            browseExportMode_ = false;
        }
        return IecReadResult::BYTE_READY;
    }

    // 3. Channels 0-14: Stream active .D81 file or directory bytes from CbmDos1581
    return dos_.readNextByte(channel, outByte, outEoi);
}

void Drive1581::parseChannel15Command(const uint8_t* rawCmd, size_t len) {
    char cmd[128];
    size_t copyLen = (len < sizeof(cmd) - 1) ? len : (sizeof(cmd) - 1);
    memcpy(cmd, rawCmd, copyLen);
    cmd[copyLen] = '\0';
    while (copyLen > 0 && (cmd[copyLen - 1] == '\r' || cmd[copyLen - 1] == '\n' || cmd[copyLen - 1] == ' ')) {
        cmd[--copyLen] = '\0';
    }
    
    // Convert arguments after ':' from PETSCII to mixed-case ASCII
    // (Use SHIFT + C= on the C64 so unshifted = lowercase, SHIFT = uppercase)
    char* colon = strchr(cmd, ':');
    if (colon != nullptr) {
        convertPetsciiPayloadToAscii(colon + 1);
    }

    // 1. WIFI:SSID,PASSWORD
    if (strncmp(cmd, "WIFI:", 5) == 0) {
        char* comma = strchr(cmd + 5, ',');
        if (!comma) { setStatus(30, "SYNTAX ERROR"); return; }
        *comma = '\0';
        strncpy(cfg_.wifiSsid, cmd + 5, sizeof(cfg_.wifiSsid) - 1);
        strncpy(cfg_.wifiPass, comma + 1, sizeof(cfg_.wifiPass) - 1);
        saveConfig();
        WiFi.begin(cfg_.wifiSsid, cfg_.wifiPass);
        setStatus(0, "WIFI CONNECTING");
        return;
    }

    // 2. NFS:SERVER_IP,/EXPORT/PATH
    if (strncmp(cmd, "NFS:", 4) == 0) {
        char* comma = strchr(cmd + 4, ',');
        if (!comma) { setStatus(30, "SYNTAX ERROR"); return; }
        *comma = '\0';
        strncpy(cfg_.nfsServer, cmd + 4, sizeof(cfg_.nfsServer) - 1);
        strncpy(cfg_.nfsExport, comma + 1, sizeof(cfg_.nfsExport) - 1);
        saveConfig();
        nfsClient_.begin(cfg_.nfsServer, cfg_.nfsExport, cfg_.imageName);
        setStatus(0, "NFS MOUNTING");
        return;
    }

    // 3. CD:IMAGE.D81 or MOUNT:IMAGE.D81 -> Switch & mount existing .D81 image
    if (strncmp(cmd, "CD:", 3) == 0 || strncmp(cmd, "MOUNT:", 6) == 0) {
        const char* img = (cmd[0] == 'C') ? (cmd + 3) : (cmd + 6);
        if (img[0] == '\0') { setStatus(30, "SYNTAX ERROR"); return; }
        strncpy(cfg_.imageName, img, sizeof(cfg_.imageName) - 1);
        saveConfig();
        if (!nfsClient_.selectImage(cfg_.imageName)) {
            setStatus(74, "DRIVE NOT READY");
        } else {
            setStatus(0, "MOUNTING D81");
        }
        return;
    }

    // 4. LIST: -> Query NFS export directory via NFSPROC3_READDIR
    if (strncmp(cmd, "LIST:", 5) == 0 || strcmp(cmd, "LIST") == 0) {
        if (!nfsClient_.readDirAsync(0)) {
            setStatus(74, "DRIVE NOT READY");
        } else {
            setStatus(0, "LISTING EXPORT");
        }
        return;
    }

    // 5. NEWD81:FILENAME.D81,DISKNAME,ID -> Create 800KB .D81 on NFS & format
    if (strncmp(cmd, "NEWD81:", 7) == 0) {
        startNewD81Provisioning(cmd + 7);
        return;
    }

    // 6. Standard CBM DOS commands (S0:, R0:, N0:, V0:, I0)
    dos_.executeDosCommand(cmd);
    strncpy(statusStr_, dos_.getStatusString(), sizeof(statusStr_) - 1);
    statusStr_[sizeof(statusStr_) - 1] = '\0';
    statusPos_ = 0;
}

void Drive1581::startNewD81Provisioning(const char* args) {
    // Expected syntax: FILENAME.D81,DISKNAME,ID
    char buf[96];
    strncpy(buf, args, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    char* c1 = strchr(buf, ',');
    if (!c1) {
        setStatus(30, "SYNTAX ERROR");
        return;
    }
    *c1 = '\0';
    const char* fileName = buf;
    char* c2 = strchr(c1 + 1, ',');
    if (!c2) {
        setStatus(30, "SYNTAX ERROR");
        return;
    }
    *c2 = '\0';
    const char* diskName = c1 + 1;
    const char* diskId = c2 + 1;

    if (fileName[0] == '\0' || strlen(diskId) < 2) {
        setStatus(30, "SYNTAX ERROR");
        return;
    }

    strncpy(cfg_.imageName, fileName, sizeof(cfg_.imageName) - 1);
    strncpy(provDiskName_, diskName, 16);
    provDiskName_[16] = '\0';
    provDiskId_[0] = diskId[0];
    provDiskId_[1] = diskId[1];
    provDiskId_[2] = '\0';

    provState_ = ImageProvisionState::CREATING_FILE;
    if (!nfsClient_.createImageAsync(cfg_.imageName)) {
        provState_ = ImageProvisionState::IDLE;
        setStatus(74, "DRIVE NOT READY");
        return;
    }
    setStatus(0, "CREATING D81");
}

void Drive1581::advanceNewD81Provisioning() {
    // Expand the newly created .D81 file to full 819,200 bytes (3,200 sectors)
    // in 512-byte chunks before formatting Track 40 header/BAM.
    if (provOffset_ < D81_TOTAL_BYTES) {
        if (!nfsClient_.writeAsync(provOffset_, sizeof(zeroChunk_), zeroChunk_)) {
            provState_ = ImageProvisionState::IDLE;
            setStatus(74, "DRIVE NOT READY");
        }
        return;
    }

    // All 800 KB allocated on NFS server -> format with CBM DOS 1581 filesystem
    provState_ = ImageProvisionState::FORMATTING_1581;
    char fmtCmd[40];
    snprintf(fmtCmd, sizeof(fmtCmd), "N0:%s,%s", provDiskName_, provDiskId_);
    
    dos_.executeDosCommand(fmtCmd);
    strncpy(statusStr_, dos_.getStatusString(), sizeof(statusStr_) - 1);
    statusStr_[sizeof(statusStr_) - 1] = '\0';
    statusPos_ = 0;
}

void Drive1581::buildExportDirectoryBasic() {
    // Synthesizes a C64 BASIC program ($0401 load address) listing all .D81 images
    // returned by NFSPROC3_READDIR so LOAD "$:*.D81",8 renders cleanly on screen.
    size_t pos = 0;
    uint8_t* b = browseBasicBuf_;

    // Load address $0401
    b[pos++] = 0x01;
    b[pos++] = 0x04;

    // Line 0: Reverse video export header
    uint16_t nextAddr = 0x0401 + 32;
    appendU16LE(b, pos, nextAddr);
    appendU16LE(b, pos, 0); // Line number 0
    b[pos++] = 0x12;        // RVS ON
    b[pos++] = '"';
    char hdr[17];
    memset(hdr, ' ', 16);
    hdr[16] = '\0';
    size_t expLen = strlen(cfg_.nfsExport);
    if (expLen > 16) expLen = 16;
    memcpy(hdr, cfg_.nfsExport, expLen);
    memcpy(b + pos, hdr, 16);
    pos += 16;
    b[pos++] = '"';
    b[pos++] = ' ';
    memcpy(b + pos, "NFS 3D", 6);
    pos += 6;
    b[pos++] = 0x00;

    // One BASIC line per .D81 file found in the NFS export
    uint8_t count = nfsClient_.getDirEntryCount();
    const NfsDirEntry* entries = nfsClient_.getDirEntries();
    uint16_t d81Shown = 0;

    for (uint8_t i = 0; i < count; ++i) {
        if (!entries[i].isD81) continue;
        if (pos + 40 >= sizeof(browseBasicBuf_)) break;

        size_t lineStart = pos;
        appendU16LE(b, pos, 0x0000); // Placeholder next-line pointer
        appendU16LE(b, pos, 3200);   // 3200 blocks (800 KB .D81 size)
        b[pos++] = ' ';
        b[pos++] = '"';
        size_t nLen = strlen(entries[i].name);
        if (nLen > 16) nLen = 16;
        memcpy(b + pos, entries[i].name, nLen);
        pos += nLen;
        b[pos++] = '"';
        for (size_t pad = nLen; pad < 16; ++pad) b[pos++] = ' ';
        memcpy(b + pos, " D81 ", 5);
        pos += 5;
        b[pos++] = 0x00;

        uint16_t resolvedNext = 0x0401 + static_cast<uint16_t>(pos - 2);
        b[lineStart] = resolvedNext & 0xFF;
        b[lineStart + 1] = (resolvedNext >> 8) & 0xFF;
        d81Shown++;
    }

    // Footer line: "<N> IMAGES FOUND."
    size_t footStart = pos;
    appendU16LE(b, pos, 0x0000);
    appendU16LE(b, pos, d81Shown);
    memcpy(b + pos, " IMAGES FOUND.             ", 27);
    pos += 27;
    b[pos++] = 0x00;
    uint16_t footNext = 0x0401 + static_cast<uint16_t>(pos - 2);
    b[footStart] = footNext & 0xFF;
    b[footStart + 1] = (footNext >> 8) & 0xFF;

    // End of BASIC program marker ($0000)
    b[pos++] = 0x00;
    b[pos++] = 0x00;

    browseBasicLen_ = pos;
    browseBasicPos_ = 0;
}

// ============================================================================
// 1581 Burst Mode Delegate Implementations
// ============================================================================

bool Drive1581::onBurstPrepareRead(uint8_t track, uint8_t sector, uint8_t count) {
    if (!dos_.isSystemMounted() || track < 1 || track > 80 || sector >= 40 || count == 0) {
        return false;
    }
    burstTrack_ = track;
    burstSector_ = sector;
    burstRemaining_ = count;

    // Pre-fetch the first requested 256-byte sector into sectorBuf_ over NFS
    return requestSectorRead(burstTrack_, burstSector_);
}

const uint8_t* Drive1581::onBurstFetchNextSector(uint8_t& outStatus) {
    if (burstRemaining_ == 0) {
        outStatus = 0x02; // File/Sector not found error
        return nullptr;
    }

    burstRemaining_--;
    // 1581 Burst Status: 0x01 = Last sector in transfer, 0x00 = More sectors follow
    outStatus = (burstRemaining_ == 0) ? 0x01 : 0x00;

    // Advance track/sector for the next block using current interleave
    if (burstRemaining_ > 0) {
        burstSector_ = (burstSector_ + burstInterleave_) % 40;
        if (burstSector_ == 0 && burstTrack_ < 80) {
            burstTrack_++;
        }
    }

    return sectorBuf_;
}

bool Drive1581::onBurstCommitSector(uint8_t track, uint8_t sector, const uint8_t* data, uint8_t& outStatus) {
    if (!dos_.isSystemMounted() || track < 1 || track > 80 || sector >= 40 || data == nullptr) {
        outStatus = 0x02; // Illegal track/sector or drive not ready
        return false;
    }

    if (!requestSectorWrite(track, sector, data)) {
        outStatus = 0x05; // Write error
        return false;
    }

    outStatus = 0x00; // Burst write OK
    return true;
}

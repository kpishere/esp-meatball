#include "drive_1581.h"
#include "debug_log.h"
#include <LittleFS.h>
#include <ESP8266WiFi.h>
#include <cstring>
#include <cstdio>

namespace {
    constexpr const char* CONFIG_PATH = "/drive1581.cfg";
    constexpr uint32_t D81_TOTAL_BYTES = 819200UL; // 80 tracks * 40 sectors * 256 bytes
    constexpr uint32_t D81_TRACK_BYTES = 40U * 256U;

    bool hasD64Extension(const char* name) {
        if (name == nullptr) return false;
        size_t length = strlen(name);
        return length >= 4 && strcasecmp(name + length - 4, ".D64") == 0;
    }

    uint8_t d64SectorsOnTrack(uint8_t track) {
        if (track <= 17) return 21;
        if (track <= 24) return 19;
        if (track <= 30) return 18;
        return 17;
    }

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
    : reactor_(reactor), iecBus_(iecBus), nfsClient_(nfsClient), dos_() {}

void Drive1581::begin() {
    if (!LittleFS.begin()) {
        debugLogPrintln(F("[FS] LittleFS mount failed, formatting..."));
        LittleFS.format();
        if (!LittleFS.begin()) {
            debugLogPrintln(F("[FS] LittleFS mount failed after format!"));
        }
    }
    loadConfig();
    dos_.attachStorage(this);
    dos1541_.attachStorage(this);
}

bool Drive1581::dosBusy() const {
    return d64Mode_ ? dos1541_.isBusy() : dos_.isBusy();
}

bool Drive1581::dosSystemMounted() const {
    return d64Mode_ ? dos1541_.isSystemMounted() : dos_.isSystemMounted();
}

bool Drive1581::dosReadActiveOnChannel(uint8_t channel) const {
    return d64Mode_ ? dos1541_.isReadActiveOnChannel(channel)
                    : dos_.isReadActiveOnChannel(channel);
}

void Drive1581::dosCloseChannel(uint8_t channel) {
    if (d64Mode_) dos1541_.closeChannel(channel);
    else dos_.closeChannel(channel);
}

bool Drive1581::dosOpenChannel(uint8_t channel, const char* name, bool isWrite) {
    return d64Mode_ ? dos1541_.openChannel(channel, name, isWrite)
                    : dos_.openChannel(channel, name, isWrite);
}

IecReadResult Drive1581::dosReadNextByte(uint8_t channel, uint8_t& outByte, bool& outEoi) {
    return d64Mode_ ? dos1541_.readNextByte(channel, outByte, outEoi)
                    : dos_.readNextByte(channel, outByte, outEoi);
}

bool Drive1581::dosWriteNextByte(uint8_t channel, uint8_t byte) {
    return d64Mode_ ? dos1541_.writeNextByte(channel, byte)
                    : dos_.writeNextByte(channel, byte);
}

bool Drive1581::dosExecuteCommand(const char* command) {
    return d64Mode_ ? dos1541_.executeDosCommand(command)
                    : dos_.executeDosCommand(command);
}

void Drive1581::dosOnSectorReadComplete(uint8_t track, uint8_t sector,
                                        const uint8_t* data) {
    if (d64Mode_) dos1541_.onSectorReadComplete(track, sector, data);
    else dos_.onSectorReadComplete(track, sector, data);
}

void Drive1581::dosOnStorageError(bool writeOperation) {
    if (d64Mode_) dos1541_.onStorageError(writeOperation);
    else dos_.onStorageError(writeOperation);
}

uint8_t Drive1581::dosLastErrorCode() const {
    return d64Mode_ ? dos1541_.getLastErrorCode() : dos_.getLastErrorCode();
}

const char* Drive1581::dosStatusString() {
    return d64Mode_ ? dos1541_.getStatusString() : dos_.getStatusString();
}

/// Because IecBus::poll() handles the real-time IEC wire protocol, 
/// Drive1581::poll() acts as the non-blocking coordinator between IecBus, 
/// CbmDos1581, and NfsClient.
void Drive1581::poll() {
    char command[sizeof(pendingChannel15Commands_[0])];
    if (takePendingChannel15Command(command, sizeof(command))) {
        nfsCommandAwaitingResult_ = false;
        parseChannel15Command(command, strlen(command));
        if (!nfsCommandAwaitingResult_) {
            iecBus_.releaseHostForCommand();
        }
        return;
    }

    if (nfsStartPending_) {
        nfsStartPending_ = false;
        nfsClient_.begin(cfg_.nfsServer, cfg_.nfsExport, cfg_.imageName);
    }

    // 1. Let handleReactorEvent() drive multi-step 800KB .D81 provisioning asynchronously
    if (provState_ != ImageProvisionState::IDLE) {
        return;
    }

    // Closing a read before EOI must cancel its DOS state or later opens stay blocked.
    for (uint8_t ch = 0; ch < 15; ++ch) {
        uint16_t channelMask = static_cast<uint16_t>(1U << ch);
        if ((pendingCloseMask_ & channelMask) && dosReadActiveOnChannel(ch)) {
            pendingCloseMask_ &= ~channelMask;
            deferredSectorRead_ = false;
            cancelledReadAwaitingNfs_ = !nfsClient_.isReady();
            dosCloseChannel(ch);
            return;
        }
    }

    // Drain an abandoned NFS reply before allowing another read to own the DOS state.
    if (cancelledReadAwaitingNfs_) {
        if (!nfsClient_.isReady()) {
            return;
        }
        cancelledReadAwaitingNfs_ = false;
    }

    // 2. Retry any deferred NFS I/O that previously yielded due to Wi-Fi/NFS client busy
    if (deferredSectorRead_) {
        if (iecBus_.getState() != IecProtocolState::ATN_ACTIVE_RECV && nfsClient_.isReady()) {
            this->requestSectorRead(activeTrack_, activeSector_);
        }
        return;
    }

    if (deferredSectorWrite_) {
        if (iecBus_.getState() != IecProtocolState::ATN_ACTIVE_RECV && nfsClient_.isReady()) {
            this->requestSectorWrite(activeTrack_, activeSector_, sectorBuf_);
        }
        return;
    }

    // Inside Drive1581::poll():
    if (deferredDirRead_) {
        if (nfsClient_.isReady()) {
            nfsClient_.readDirAsync(0);
        }
        return;
    }

    // 3. Process queued channel opens & closes when CbmDos1581 is ready
    if (!dosBusy()) {
        // Process pending closes first so SAVE flushes BAM/directory before any new OPEN
        if (pendingCloseMask_ != 0) {
            for (uint8_t ch = 0; ch < 15; ++ch) {
                if (pendingCloseMask_ & (1U << ch)) {
                    pendingCloseMask_ &= ~(1U << ch);
                    dosCloseChannel(ch);
                    return; // One state-machine operation per poll tick
                }
            }
        }

        // Process pending channel opens (0..14) using filename buffered in IecBus
        if (pendingOpenMask_ != 0) {
            for (uint8_t ch = 0; ch < 15; ++ch) {
                if (pendingOpenMask_ & (1U << ch)) {
                    pendingOpenMask_ &= ~(1U << ch);
                    const IecChannel& iecCh = iecBus_.getChannel(ch);

                    // Channel 1 is SAVE by convention; also check ",W" / ",P,W" / ",S,W" modifiers
                    bool isWrite = (ch == 1) || (strstr(iecCh.nameOrCmd, ",W") != nullptr);
                    dosOpenChannel(ch, iecCh.nameOrCmd, isWrite);
                    return;
                }
            }
        }
    }
}


bool Drive1581::requestSectorRead(uint8_t track, uint8_t sector) {
    uint32_t sectorIndex = 0;
    if (d64Mode_) {
        if (track < 1 || track > d64TrackCount_ || sector >= d64SectorsOnTrack(track)) {
            return false;
        }
        for (uint8_t currentTrack = 1; currentTrack < track; ++currentTrack) {
            sectorIndex += d64SectorsOnTrack(currentTrack);
        }
        sectorIndex += sector;
    } else {
        if (track < 1 || track > 80 || sector >= 40) {
            return false;
        }
        sectorIndex = static_cast<uint32_t>(track - 1) * 40U + sector;
    }

    activeTrack_  = track;
    activeSector_ = sector;

    // Defer UDP packet transmission only while ATN command reception is actively clocking
    // or while NfsClient already has an RPC in flight.
    // (During TALK_DATA_LOOP or BURST_READ_SECTOR, CLK is held steady so UDP I/O is safe.)
    if (iecBus_.getState() == IecProtocolState::ATN_ACTIVE_RECV || !nfsClient_.isReady()) {
        deferredSectorRead_ = true;
        return true;
    }

    uint32_t offset = sectorIndex * 256U;
    if (!nfsClient_.readAsync(offset, 256, sectorBuf_)) {
        deferredSectorRead_ = true;
        return true;
    }

    deferredSectorRead_ = false;
    return true;
}

bool Drive1581::requestSectorWrite(uint8_t track, uint8_t sector, const uint8_t* data) {
    if (d64Mode_) {
        return false;
    }
    if (track < 1 || track > 80 || sector >= 40 || data == nullptr) {
        return false;
    }

    activeTrack_  = track;
    activeSector_ = sector;
    memcpy(sectorBuf_, data, 256);

    // Defer while ATN is actively clocking unless an accepted NFS command is
    // already holding the host, or while NfsClient has another RPC in flight.
    // (During BURST_WRITE_SECTOR or post-SAVE BAM/dir flush, UDP I/O is safe.)
    if ((iecBus_.getState() == IecProtocolState::ATN_ACTIVE_RECV &&
         !nfsCommandAwaitingResult_) ||
        !nfsClient_.isReady()) {
        deferredSectorWrite_ = true;
        return true;
    }

    uint32_t offset = (static_cast<uint32_t>(track - 1) * 40U + sector) * 256U;
    if (!nfsClient_.writeAsync(offset, 256, sectorBuf_)) {
        deferredSectorWrite_ = true;
        return true;
    }

    deferredSectorWrite_ = false;
    return true;
}

bool Drive1581::loadConfig() {
    if (!LittleFS.exists(CONFIG_PATH)) {
        return false;
    }

    File f = LittleFS.open(CONFIG_PATH, "r");
    if (!f) {
        return false;
    }

    size_t fileSize = f.size();
    if (fileSize == 0) {
        f.close();
        return false;
    }

    // Initialize a fresh struct with defaults so any newly added trailing fields
    // (like debugLogging = false) keep their safe defaults on older config files
    DriveConfig loaded{};
    size_t bytesToRead = (fileSize < sizeof(loaded)) ? fileSize : sizeof(loaded);
    size_t n = f.read(reinterpret_cast<uint8_t*>(&loaded), bytesToRead);
    f.close();

    if (n != bytesToRead) {
        return false;
    }

    // Sanity-check deviceNumber (IEC devices are valid in range 4..30)
    if (loaded.deviceNumber < 4 || loaded.deviceNumber > 30) {
        loaded.deviceNumber = 8;
    }

    cfg_ = loaded;

    // Upgrade the on-flash config file automatically if the struct grew
    if (fileSize != sizeof(cfg_)) {
        saveConfig();
    }

    return true;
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
    if (nfsCommandAwaitingResult_ &&
        (ev.type == EventType::NFS_ERROR ||
         ev.type == EventType::NFS_IO_FAILED ||
         (ev.type == EventType::NFS_MOUNTED && ev.arg1 != 1))) {
        nfsCommandAwaitingResult_ = false;
        iecBus_.releaseHostForCommand();
    }

    switch (ev.type) {
        case EventType::WIFI_CONNECTED:
            if (cfg_.nfsServer[0] != '\0' && cfg_.nfsExport[0] != '\0') {
                nfsStartPending_ = true;
            }
            break;

        case EventType::NFS_MOUNTED:
            debugLogPrintf("[NFS] Mounted! arg1=%u", ev.arg1);
            if (ev.arg1 == 1) {
                pendingOpenMask_  = 0;
                pendingCloseMask_ = 0;
                d64Mode_ = hasD64Extension(cfg_.imageName);
                bool mountStarted = false;
                if (d64Mode_) {
                    uint64_t imageSize = nfsClient_.getImageSize();
                    d64TrackCount_ = imageSize >= 196608U ? 40 : 35;
                    dos1541_.setTrackCount(d64TrackCount_);
                    debugLogPrintf("[1541] Mounting D64 geometry tracks=%u size=%lu",
                                   static_cast<unsigned>(d64TrackCount_),
                                   static_cast<unsigned long>(imageSize));
                    mountStarted = dos1541_.beginMount();
                } else {
                    mountStarted = dos_.beginMountSystemTrack();
                }
                if (mountStarted) {
                    setStatus(0, "IMAGE MOUNTING");
                } else {
                    setStatus(74, "DRIVE NOT READY");
                    if (nfsCommandAwaitingResult_) {
                        nfsCommandAwaitingResult_ = false;
                        iecBus_.releaseHostForCommand();
                    }
                }
            } else {
                // NFS export mounted without an active .D81 image file yet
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
            deferredDirRead_ = false;
            buildExportDirectoryBasic();
            setStatus(0, "DIR LIST READY", ev.arg1, 0);
            break;

        case EventType::NFS_SECTOR_READY:
            if (burstSectorInFlight_) {
                // sectorBuf_ now holds the requested 256-byte burst sector
                burstSectorInFlight_ = false;
                burstSectorReady_    = true;
            } else {
                dosOnSectorReadComplete(activeTrack_, activeSector_, sectorBuf_);
                if (dosSystemMounted()) {
                    setStatus(0, "IMAGE MOUNTED");
                    if (nfsCommandAwaitingResult_) {
                        nfsCommandAwaitingResult_ = false;
                        iecBus_.releaseHostForCommand();
                    }
                }
            }
            break;

        case EventType::NFS_SECTOR_WRITTEN:
            if (provState_ == ImageProvisionState::WRITING_ZERO_BLOCKS) {
                provOffset_ += sizeof(zeroChunk_);
                if ((provOffset_ % D81_TRACK_BYTES) == 0) {
                    debugLogPrintf("[NFS] D81 zero-fill track %lu/80",
                                   static_cast<unsigned long>(provOffset_ / D81_TRACK_BYTES));
                }
                advanceNewD81Provisioning();
            } else if (burstSectorInFlight_) {
                // 256-byte burst sector commit completed cleanly
                burstSectorInFlight_ = false;
                burstSectorReady_    = true;
            } else {
                uint8_t writtenTrack = activeTrack_;
                uint8_t writtenSector = activeSector_;
                dos_.onSectorWriteComplete(activeTrack_, activeSector_);
                if (provState_ == ImageProvisionState::FORMATTING_1581) {
                    debugLogPrintf("[NFS] D81 format sector T=%u S=%u written",
                                   static_cast<unsigned>(writtenTrack),
                                   static_cast<unsigned>(writtenSector));
                }
                if (provState_ == ImageProvisionState::FORMATTING_1581 && !dosBusy()) {
                    provState_ = ImageProvisionState::IDLE;
                    saveConfig();
                    setStatus(0, "D81 CREATED");
                    if (nfsCommandAwaitingResult_) {
                        nfsCommandAwaitingResult_ = false;
                        iecBus_.releaseHostForCommand();
                    }
                }
            }
            break;

        case EventType::NFS_IO_FAILED:
            deferredSectorRead_  = false;
            deferredSectorWrite_ = false;
            deferredDirRead_     = false;

            if (static_cast<NfsIoOperation>(ev.arg1) == NfsIoOperation::DIRECTORY_READ) {
                browseExportMode_ = false;
                browseExportPending_ = false;
                browseBasicLen_   = 0;
                browseBasicPos_   = 0;
                setStatus(74, "NFS DIRECTORY READ FAILED", 0,
                          static_cast<uint8_t>(ev.arg2));
            } else {
                bool writeOperation =
                    static_cast<NfsIoOperation>(ev.arg1) == NfsIoOperation::SECTOR_WRITE;

                if (burstSectorInFlight_) {
                    burstSectorInFlight_ = false;
                    burstSectorReady_ = true;
                    // Latch 1581 burst error code (0x04 = Read Error, 0x05 = Write Error)
                    burstLastError_ = writeOperation ? 0x05 : 0x04;
                } else {
                    dosOnStorageError(writeOperation);
                }

                provState_ = ImageProvisionState::IDLE;
                setStatus(74, writeOperation ? "NFS WRITE FAILED" : "NFS READ FAILED",
                          activeTrack_, activeSector_);
            }
            if (nfsCommandAwaitingResult_) {
                nfsCommandAwaitingResult_ = false;
                iecBus_.releaseHostForCommand();
            }
            break;

        case EventType::NFS_ERROR:
            // debugLogPrintf("[NFS] Error code=%u", ev.arg1);
            burstSectorInFlight_ = false;
            burstSectorReady_    = false;
            burstLastError_      = 0x0F; // Drive not ready
            provState_           = ImageProvisionState::IDLE;
            setStatus(74, "DRIVE NOT READY", 0, static_cast<uint8_t>(ev.arg1));
            if (nfsCommandAwaitingResult_) {
                nfsCommandAwaitingResult_ = false;
                iecBus_.releaseHostForCommand();
            }
            break;

        default:
            break;
    }
}

void Drive1581::onIecOpen(uint8_t channel) {
    if (channel >= 16) {
        return;
    }

    const IecChannel& ch = iecBus_.getChannel(channel);

    // Case 1: Command/Error Channel 15 (e.g., OPEN 1,8,15,"CD:GAME.D81" or PRINT#15,"I0")
    if (channel == 15) {
        if (ch.bufferLen > 0) {
            this->queueChannel15Command(ch.nameOrCmd, ch.bufferLen);
        }
        return;
    }

    bool explicitExportRequest = strncasecmp(ch.nameOrCmd, "$:*.D81", 7) == 0;
    bool pendingExportRequest = browseExportPending_ && strcmp(ch.nameOrCmd, "$") == 0;
    if (channel == 0 && (explicitExportRequest || pendingExportRequest)) {
        browseExportMode_ = true;
        browseExportPending_ = false;
        if (explicitExportRequest) {
            browseBasicLen_  = 0;
            browseBasicPos_  = 0;
            deferredDirRead_ = true; // poll() will dispatch nfsClient_.readDirAsync(0) safely
        }
        return;
    }

    // Case 3: Standard .D81 File Open (Channels 0..14)
    // Defer dos_.openChannel() to Drive1581::poll() so NFS sector reads don't block ATN exit
    pendingOpenMask_  |= (1U << channel);
    pendingCloseMask_ &= ~(1U << channel);
}

void Drive1581::onIecClose(uint8_t channel) {
    if (channel >= 16) {
        return;
    }

    // Channel 15: IecBus already loops 0..14 and calls onIecClose() for each open channel,
    // so here we just reset channel 15's status read pointer
    if (channel == 15) {
        statusPos_ = 0;
        return;
    }

    // Exit export browser stream cleanly if channel 0 closes after LOAD "$",8
    if (browseExportMode_ && channel == 0) {
        browseExportMode_ = false;
        browseBasicPos_ = 0;
        return;
    }

    // Cancel any unexecuted open request and flag channel for async close in poll()
    pendingOpenMask_  &= ~(1U << channel);
    pendingCloseMask_ |= (1U << channel);
}

bool Drive1581::onIecWriteByte(uint8_t channel, uint8_t byte, bool eoi) {
    if (channel >= 16) {
        return false;
    }

    // Channel 15: IecBus buffers PRINT#15 commands into _channels[15].nameOrCmd;
    // when EOI arrives, parse the complete command string
    if (channel == 15) {
        if (eoi) {
            const IecChannel& ch = iecBus_.getChannel(15);
            if (ch.bufferLen > 0) {
                return this->queueChannel15Command(ch.nameOrCmd, ch.bufferLen);
            }
        }
        return true;
    }

    // Channels 0..14: Forward byte to CbmDos1581::writeNextByte()
    bool ok = dosWriteNextByte(channel, byte);

    // If EOI arrived on SAVE / sequential write, queue channel close to flush final sector & BAM
    if (eoi) {
        pendingCloseMask_ |= (1U << channel);
    }

    return ok;
}

bool Drive1581::queueChannel15Command(const char* rawCmd, size_t len) {
    if (pendingChannel15CommandSize_ >= PENDING_CHANNEL15_COMMAND_COUNT) {
        setStatus(74, "COMMAND QUEUE FULL");
        return false;
    }

    char* queuedCommand = pendingChannel15Commands_[pendingChannel15CommandHead_];
    size_t copyLen = (len < sizeof(pendingChannel15Commands_[0]) - 1)
                         ? len
                         : sizeof(pendingChannel15Commands_[0]) - 1;
    memcpy(queuedCommand, rawCmd, copyLen);
    queuedCommand[copyLen] = '\0';
    pendingChannel15CommandHead_ =
        (pendingChannel15CommandHead_ + 1) % PENDING_CHANNEL15_COMMAND_COUNT;
    ++pendingChannel15CommandSize_;
    iecBus_.holdHostForCommand();
    return true;
}

bool Drive1581::takePendingChannel15Command(char* command, size_t capacity) {
    if (pendingChannel15CommandSize_ == 0 || capacity == 0) {
        return false;
    }

    const char* queuedCommand = pendingChannel15Commands_[pendingChannel15CommandTail_];
    size_t copyLen = strnlen(queuedCommand, sizeof(pendingChannel15Commands_[0]));
    if (copyLen >= capacity) {
        copyLen = capacity - 1;
    }
    memcpy(command, queuedCommand, copyLen);
    command[copyLen] = '\0';
    pendingChannel15Commands_[pendingChannel15CommandTail_][0] = '\0';
    pendingChannel15CommandTail_ =
        (pendingChannel15CommandTail_ + 1) % PENDING_CHANNEL15_COMMAND_COUNT;
    --pendingChannel15CommandSize_;
    return true;
}

IecReadResult Drive1581::onIecReadByte(uint8_t channel, uint8_t& outByte, bool& outEoi) {
    outByte = 0;
    outEoi  = false;

    if (channel >= 16) {
        return IecReadResult::END_OR_ERROR;
    }

    // 1. Channel 15: Stream DOS status string (from Drive1581 or CbmDos1581)
    if (channel == 15) {
        // If CbmDos1581 has a latched DOS error/status, sync it into statusStr_
        if (statusPos_ == 0 && dosLastErrorCode() != 0) {
            const char* dosMsg = dosStatusString();
            snprintf(statusStr_, sizeof(statusStr_), "%s\r", dosMsg);
        }

        size_t len = strlen(statusStr_);
        if (len == 0) {
            this->setStatus(0, "OK", 0, 0);
            len = strlen(statusStr_);
        }

        if (statusPos_ >= len) {
            this->setStatus(0, "OK", 0, 0);
            statusPos_ = 0;
            return IecReadResult::END_OR_ERROR;
        }

        outByte = static_cast<uint8_t>(statusStr_[statusPos_++]);
        if (statusPos_ >= len) {
            outEoi = true;
            this->setStatus(0, "OK", 0, 0);
            statusPos_ = 0;
        }
        return IecReadResult::BYTE_READY;
    }

    // 2. Export Browser Mode: Stream generated BASIC listing of .D81 images on NFS
    if (browseExportMode_ && channel == 0) {
        if (deferredDirRead_) {
            return IecReadResult::WAIT_ASYNC;
        }
        if (browseBasicPos_ >= browseBasicLen_) {
            return IecReadResult::END_OR_ERROR;
        }

        outByte = browseBasicBuf_[browseBasicPos_++];
        outEoi  = (browseBasicPos_ >= browseBasicLen_);
        return IecReadResult::BYTE_READY;
    }

    // 3. Wait if this channel's dos_.openChannel() is still queued in poll()
    if (pendingOpenMask_ & (1U << channel)) {
        return IecReadResult::WAIT_ASYNC;
    }

    // 4. Delegate directly to CbmDos1581::readNextByte()
    return dosReadNextByte(channel, outByte, outEoi);
}

void Drive1581::parseChannel15Command(const char* rawCmd, size_t len) {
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
        cfg_.wifiSsid[sizeof(cfg_.wifiSsid) - 1] = '\0';
        strncpy(cfg_.wifiPass, comma + 1, sizeof(cfg_.wifiPass) - 1);
        cfg_.wifiPass[sizeof(cfg_.wifiPass) - 1] = '\0';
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
        cfg_.nfsServer[sizeof(cfg_.nfsServer) - 1] = '\0';
        strncpy(cfg_.nfsExport, comma + 1, sizeof(cfg_.nfsExport) - 1);
        cfg_.nfsExport[sizeof(cfg_.nfsExport) - 1] = '\0';
        saveConfig();
        nfsCommandAwaitingResult_ = true;
        nfsClient_.begin(cfg_.nfsServer, cfg_.nfsExport, cfg_.imageName);
        setStatus(0, "NFS MOUNTING");
        return;
    }

    // 3. CD:IMAGE.D81 or MOUNT:IMAGE.D81 -> Switch & mount existing .D81 image
    if (strncmp(cmd, "CD:", 3) == 0 || strncmp(cmd, "MOUNT:", 6) == 0) {
        const char* img = (cmd[0] == 'C') ? (cmd + 3) : (cmd + 6);
        if (img[0] == '\0') { setStatus(30, "SYNTAX ERROR"); return; }
        strncpy(cfg_.imageName, img, sizeof(cfg_.imageName) - 1);
        cfg_.imageName[sizeof(cfg_.imageName) - 1] = '\0';
        browseExportMode_ = false; // Return LOAD "$",8 to mounted .D81 directory mode
        browseExportPending_ = false;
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
        browseExportMode_ = false;
        browseExportPending_ = true;
        browseBasicLen_   = 0;
        browseBasicPos_   = 0;
        if (!nfsClient_.readDirAsync(0)) {
            browseExportPending_ = false;
            setStatus(74, "DRIVE NOT READY");
        } else {
            deferredDirRead_ = true;
            setStatus(0, "LISTING EXPORT");
        }
        return;
    }

    // 5. NEWD81:FILENAME.D81,DISKNAME,ID -> Create 800KB .D81 on NFS & format
    if (strncmp(cmd, "NEWD81:", 7) == 0) {
        browseExportMode_ = false;
        browseExportPending_ = false;
        startNewD81Provisioning(cmd + 7);
        return;
    }

    // 5b. DEBUG:ON / DEBUG:OFF (or DEBUG:1 / DEBUG:0) -> Toggle verbose Reactor serial logging
    if (strncmp(cmd, "DEBUG:", 6) == 0) {
        const char* arg = cmd + 6;
        if (strcasecmp(arg, "ON") == 0 || strcmp(arg, "1") == 0) {
            cfg_.debugLogging = true;
            saveConfig();
            setStatus(0, "DEBUG LOG ON");
        } else if (strcasecmp(arg, "OFF") == 0 || strcmp(arg, "0") == 0) {
            cfg_.debugLogging = false;
            saveConfig();
            setStatus(0, "DEBUG LOG OFF");
        } else {
            setStatus(30, "SYNTAX ERROR");
        }
        return;
    }

    // 6. Standard CBM DOS commands (S0:, R0:, N0:, V0:, I0)
    dosExecuteCommand(cmd);
    snprintf(statusStr_, sizeof(statusStr_), "%s\r", dosStatusString());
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
    nfsCommandAwaitingResult_ = true;
    setStatus(0, "CREATING D81");
}

void Drive1581::advanceNewD81Provisioning() {
    // Expand the newly created .D81 file to full 819,200 bytes (3,200 sectors)
    // in 256-byte writes before formatting Track 40 header/BAM.
    if (provOffset_ < D81_TOTAL_BYTES) {
        if (!nfsClient_.writeAsync(provOffset_, sizeof(zeroChunk_), zeroChunk_)) {
            provState_ = ImageProvisionState::IDLE;
            setStatus(74, "DRIVE NOT READY");
            if (nfsCommandAwaitingResult_) {
                nfsCommandAwaitingResult_ = false;
                iecBus_.releaseHostForCommand();
            }
        }
        return;
    }

    // All 800 KB allocated on NFS server -> format with CBM DOS 1581 filesystem
    provState_ = ImageProvisionState::FORMATTING_1581;
    debugLogPrintln(F("[NFS] D81 zero-fill complete; formatting"));
    char fmtCmd[40];
    snprintf(fmtCmd, sizeof(fmtCmd), "N0:%s,%s", provDiskName_, provDiskId_);

    if (!dos_.executeDosCommand(fmtCmd)) {
        provState_ = ImageProvisionState::IDLE;
        snprintf(statusStr_, sizeof(statusStr_), "%s\r", dos_.getStatusString());
        statusPos_ = 0;
        debugLogPrintf("[DOS] D81 format start failed: %s", dos_.getStatusString());
        if (nfsCommandAwaitingResult_) {
            nfsCommandAwaitingResult_ = false;
            iecBus_.releaseHostForCommand();
        }
        return;
    }
    snprintf(statusStr_, sizeof(statusStr_), "%s\r", dos_.getStatusString());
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
    size_t headerStart = pos;
    appendU16LE(b, pos, 0x0000);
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
    uint16_t headerNext = 0x0401 + static_cast<uint16_t>(pos - 2);
    b[headerStart] = headerNext & 0xFF;
    b[headerStart + 1] = (headerNext >> 8) & 0xFF;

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
    // Validate 1581 geometry (Tracks 1..80, Sectors 0..39)
    if (d64Mode_ || !dos_.isSystemMounted() || track < 1 || track > 80 || sector >= 40) {
        burstTrack_          = track;
        burstSector_         = sector;
        burstRemaining_      = 0;
        burstSectorInFlight_ = false;
        burstSectorReady_    = false;
        burstLastError_      = (d64Mode_ || !dos_.isSystemMounted()) ? 0x0F : 0x02;
        return true; // Return true so IecBus enters BURST_READ_SECTOR and sends the error status byte
    }

    burstTrack_          = track;
    burstSector_         = sector;
    burstRemaining_      = (count == 0) ? 1 : count;
    burstSectorInFlight_ = true;
    burstSectorReady_    = false;
    burstLastError_      = 0x00;

    // Kick off async NFS read for sector 0 immediately into sectorBuf_
    this->requestSectorRead(burstTrack_, burstSector_);
    return true;
}

/*

3. How Drive1581::onBurstFetchNextSector() Should Signal Async Waits vs. Errors

• Async NFS read still in progress: Set outStatus = 0x00 and return nullptr. 
    serviceBurstReadTransfer() will hold off on consuming the CLK toggle until
    your NFS callback populates the sector buffer.
• Sector ready: Set outStatus = 0x00 (or 0x01 if your burst command uses 0x01 
    for valid data) and return a pointer to the 256-byte sector buffer (const uint8_t*).
• Read error (e.g., illegal track/sector 0x02 or read error 0x04): 
    Set outStatus = errorCode (>= 0x02) and return nullptr. serviceBurstReadTransfer() 
    immediately sends that single error status byte to the C128 and transitions cleanly 
    to TRANSFER_COMPLETE.
*/
const uint8_t* Drive1581::onBurstFetchNextSector(uint8_t& outStatus) {
    // 1. Report any latched geometry or NFS read error immediately
    if (burstLastError_ != 0x00) {
        outStatus       = burstLastError_;
        burstLastError_ = 0x00;
        return nullptr;
    }

    // 2. If the async NFS read is still in flight, tell IecBus to keep waiting
    if (!burstSectorReady_) {
        outStatus = 0x00;
        return nullptr;
    }

    // 3. Sector is ready in sectorBuf_: copy into a staging pointer or hand off
    //    Note: Copy sectorBuf_ into a dedicated burstTxBuf_[256] if prefetching the next sector
    //    immediately over NFS so incoming NFS packets never overwrite the sector being shifted out!
    memcpy(burstTxBuf_, sectorBuf_, 256);
    burstSectorReady_ = false;
    outStatus = 0x00; // 0x00 = OK (valid 256-byte sector follows)

    if (burstRemaining_ > 0) {
        burstRemaining_--;
    }

    // 4. Prefetch the next consecutive sector over NFS while IecBus shifts out burstTxBuf_
    if (burstRemaining_ > 0) {
        this->advanceNextSector(burstTrack_, burstSector_);
        if (burstTrack_ > 80) {
            // Next sector wrapped past Track 80; latch error for the next frame
            burstLastError_ = 0x02; // 27, READ ERROR / ILLEGAL TRACK OR SECTOR
        } else {
            burstSectorInFlight_ = true;
            this->requestSectorRead(burstTrack_, burstSector_);
        }
    }

    return burstTxBuf_;
}

bool Drive1581::onBurstCommitSector(uint8_t track, uint8_t sector, const uint8_t* data, uint8_t& outStatus) {
    // 1. Validate drive mount state and 1581 track/sector bounds before issuing NFS write
    if (d64Mode_ || !dos_.isSystemMounted()) {
        outStatus = 0x0F; // Drive not ready
        return true;      // Done immediately so IecBus sends error status byte
    }
    if (track < 1 || track > 80 || sector >= 40) {
        outStatus = 0x02; // Illegal track or sector
        return true;
    }

    // 2. Check if our async NFS write already completed in handleReactorEvent()
    if (burstSectorReady_) {
        burstSectorReady_ = false;
        outStatus         = burstLastError_; // 0x00 if NFS_SECTOR_WRITTEN, 0x05 if NFS_IO_FAILED
        burstLastError_   = 0x00;
        return true;
    }

    // 3. Check if an NFS write error occurred without setting burstSectorReady_
    if (burstLastError_ != 0x00) {
        outStatus       = burstLastError_;
        burstLastError_ = 0x00;
        return true;
    }

    // 4. Start the async NFS sector write if not already in flight
    if (!burstSectorInFlight_) {
        burstSectorInFlight_ = true;
        burstSectorReady_    = false;
        burstLastError_      = 0x00;
        this->requestSectorWrite(track, sector, data);
    }

    // Yield (return false) while NFS_SECTOR_WRITTEN is still pending;
    // IecBus holds CLK steady so the C128 waits safely until the write finishes
    return false;
}

void Drive1581::advanceNextSector(uint8_t& track, uint8_t& sector) {
    // TODO: This needs rework
    // 1581 disk geometry: 80 tracks (1..80), 40 logical sectors per track (0..39)
    constexpr uint8_t MAX_TRACK_1581   = 80;
    constexpr uint8_t SECTORS_PER_TRK  = 40;

    sector++;
    if (sector >= SECTORS_PER_TRK) {
        sector = 0;
        track++;
        if (track > MAX_TRACK_1581) {
            // Clamp or wrap past track 80 (commitBurstSector / fetchNextBurstByte
            // should flag error status 0x02 / ILLEGAL TRACK OR SECTOR if track > 80)
            track = MAX_TRACK_1581 + 1;
        }
    }
}

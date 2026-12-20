#pragma once

#include <Arduino.h>
#include "reactor.h"
#include "iec_bus.h"
#include "nfs_client.h"
#include "cbm_dos_1581.h"
#include "cbm_dos_1541.h"

struct DriveConfig {
    char wifiSsid[33]    = {0};
    char wifiPass[65]    = {0};
    char nfsServer[64]   = {0};
    char nfsExport[96]   = {0};
    char imageName[64]   = "DEFAULT.D81";
    uint8_t deviceNumber = 8;
    bool debugLogging    = false; // Persisted in LittleFS config; toggled via DEBUG:ON / DEBUG:OFF
};

enum class ImageProvisionState : uint8_t {
    IDLE,
    CREATING_FILE,
    WRITING_ZERO_BLOCKS,
    FORMATTING_1581
};

// ============================================================================
// Drive1581: Virtual Commodore 1581 Controller + Image Browser/Creator
// Supports Channel 15 Image Management Commands:
//   - CD:IMAGE.D81          -> Mounts an existing .D81 image from NFS export
//   - NEWD81:IMAGE.D81,NAME,ID -> Creates an 819,200-byte .D81 & formats it
//   - LIST:                 -> Queries NFS export via READDIR for .D81 files
//   - LOAD "$",8 (in browser mode) -> Streams NFS export .D81 list as BASIC
// ============================================================================
class Drive1581 : public IecDeviceDelegate, public ISectorStorage {
    public:
    Drive1581(KernelReactor& reactor, IecBus& iecBus, NfsClient& nfsClient);

    void begin();
    void poll();
    bool loadConfig();
    bool saveConfig();

    const DriveConfig& config() const { return cfg_; }
    void handleReactorEvent(const ReactorEvent& ev);

    // ISectorStorage Delegate Overrides (for CbmDos1581)
    bool requestSectorRead(uint8_t track, uint8_t sector) override;
    bool requestSectorWrite(uint8_t track, uint8_t sector, const uint8_t* data) override;
    
    // Standard IEC Bus Delegate Overrides
    void onIecOpen(uint8_t channel) override;
    void onIecClose(uint8_t channel) override;
    bool onIecWriteByte(uint8_t channel, uint8_t byte, bool eoi) override;
    IecReadResult onIecReadByte(uint8_t channel, uint8_t& outByte, bool& outEoi) override;
    bool isDeviceBusy() const override { return dosBusy(); }

    // 1581 Burst Mode Delegate Overrides
    bool onBurstPrepareRead(uint8_t track, uint8_t sector, uint8_t count) override;
    const uint8_t* onBurstFetchNextSector(uint8_t& outStatus) override;    
    bool onBurstCommitSector(uint8_t track, uint8_t sector, const uint8_t* data, uint8_t& outStatus) override;
    void advanceNextSector(uint8_t& track, uint8_t& sector) override;


private:
    KernelReactor& reactor_;
    IecBus& iecBus_;
    NfsClient& nfsClient_;
    CbmDos1581 dos_;
    CbmDos1541 dos1541_;
    DriveConfig cfg_;
    bool d64Mode_ = false;
    uint8_t d64TrackCount_ = 35;

    // Async deferred masks for dos_.openChannel() / dos_.closeChannel()
    uint16_t pendingOpenMask_ = 0; 
    uint16_t pendingCloseMask_ = 0;

    // Channel 15 command buffer & status string
    char statusStr_[96] = "73,CBM DOS V10 1581 NFS,00,00\r";
    size_t statusPos_ = 0;

    // Export listing is active for this channel, or requested by LIST: for the next "$" open.
    bool browseExportMode_ = false;
    bool browseExportPending_ = false;
    uint8_t browseBasicBuf_[1024] = {0};
    size_t browseBasicLen_ = 0;
    size_t browseBasicPos_ = 0;

    // New .D81 image creation & 800KB zero-fill state machine
    ImageProvisionState provState_ = ImageProvisionState::IDLE;
    uint32_t provOffset_ = 0;
    char provDiskName_[17] = {0};
    char provDiskId_[3] = {'8', '1', '\0'};
    uint8_t zeroChunk_[256] = {0};

    // Raw 256-byte sector I/O staging buffer
    uint8_t sectorBuf_[256] = {0};
    uint8_t activeTrack_ = 0;
    uint8_t activeSector_ = 0;

    // 1581 Burst Mode transfer state
    uint8_t burstTxBuf_[256] = {0};
    uint8_t burstTrack_ = 0;
    uint8_t burstSector_ = 0;
    uint8_t burstRemaining_ = 0;
    uint8_t burstInterleave_ = 1;
    uint8_t burstLastError_ = 0;
    bool burstSectorInFlight_ = false;
    bool burstSectorReady_    = false;

    // Deferred NFS / Wi-Fi state flags
    bool deferredSectorRead_  = false;
    bool deferredSectorWrite_ = false;
    bool deferredDirRead_     = false;
    bool cancelledReadAwaitingNfs_ = false;
    bool nfsStartPending_      = false;
    bool nfsCommandAwaitingResult_ = false;
    static constexpr uint8_t PENDING_CHANNEL15_COMMAND_COUNT = 4;
    char pendingChannel15Commands_[PENDING_CHANNEL15_COMMAND_COUNT][64] = {};
    uint8_t pendingChannel15CommandHead_ = 0;
    uint8_t pendingChannel15CommandTail_ = 0;
    uint8_t pendingChannel15CommandSize_ = 0;
    
    bool queueChannel15Command(const char* rawCmd, size_t len);
    bool takePendingChannel15Command(char* command, size_t capacity);
    void parseChannel15Command(const char* rawCmd, size_t len);
    void startNewD81Provisioning(const char* args);
    void advanceNewD81Provisioning();
    void buildExportDirectoryBasic();
    void setStatus(uint8_t code, const char* msg, uint8_t track = 0, uint8_t sector = 0);
    bool dosBusy() const;
    bool dosSystemMounted() const;
    bool dosReadActiveOnChannel(uint8_t channel) const;
    void dosCloseChannel(uint8_t channel);
    bool dosOpenChannel(uint8_t channel, const char* name, bool isWrite);
    IecReadResult dosReadNextByte(uint8_t channel, uint8_t& outByte, bool& outEoi);
    bool dosWriteNextByte(uint8_t channel, uint8_t byte);
    bool dosExecuteCommand(const char* command);
    void dosOnSectorReadComplete(uint8_t track, uint8_t sector, const uint8_t* data);
    void dosOnStorageError(bool writeOperation);
    uint8_t dosLastErrorCode() const;
    const char* dosStatusString();
};

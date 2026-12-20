#pragma once

#include <Arduino.h>
#include <IPAddress.h>
#include <WiFiUdp.h>
#include "reactor.h"

// RFC 1813 NFSv3 Maximum File Handle Size
constexpr size_t NFS3_FHSIZE = 64;
constexpr size_t NFS_MAX_TX_PACKET = 768;
constexpr size_t NFS_MAX_DIR_ENTRIES = 16;

struct NfsFileHandle {
    uint32_t len = 0;
    uint8_t data[NFS3_FHSIZE] = {0};

    void clear() {
        len = 0;
        memset(data, 0, sizeof(data));
    }
};

struct NfsDirEntry {
    char name[48];
    bool isD81;
};

enum class NfsIoOperation : uint32_t {
    DIRECTORY_READ = 1,
    SECTOR_READ,
    SECTOR_WRITE
};

enum class NfsState : uint8_t {
    UNINITIALIZED,
    RESOLVING_MOUNT_PORT,
    RESOLVING_NFS_PORT,
    MOUNTING_EXPORT,
    LOOKING_UP_IMAGE,
    CREATING_IMAGE,
    READING_DIR,
    READY,
    READING_BLOCK,
    WRITING_BLOCK,
    ERROR
};

// ============================================================================
// NfsClient (RFC 1813 NFSv3 + RFC 1833 Portmapper over Async UDP)
// Supports:
//  - PMAPPROC_GETPORT (Mountd & NFSd UDP ports)
//  - MOUNTPROC3_MNT   (Export directory fhandle3)
//  - NFSPROC3_LOOKUP  (.D81 file resolution)
//  - NFSPROC3_CREATE  (Create new blank .D81 image on server)
//  - NFSPROC3_READDIR (Enumerate .D81 files in export directory)
//  - NFSPROC3_READ    (Non-blocking sector pre-fetch)
//  - NFSPROC3_WRITE   (FILE_SYNC sector write-through)
// ============================================================================
class NfsClient {
public:
    explicit NfsClient(KernelReactor& reactor);

    void begin(const char* serverHost, const char* exportPath, const char* imageName);

    // Switch active .D81 image without re-mounting export
    bool selectImage(const char* imageName);

    // Create a new .D81 image file on the NFS export (UNCHECKED mode)
    bool createImageAsync(const char* imageName);

    // Enumerate files in the mounted NFS export directory
    bool readDirAsync(uint64_t cookie = 0);

    // Non-blocking sector read/write operations
    bool readAsync(uint32_t fileOffset, uint32_t length, uint8_t* destBuffer);
    bool writeAsync(uint32_t fileOffset, uint32_t length, const uint8_t* srcBuffer);

    // Periodic retry tick called from Reactor loop
    void tick();

    NfsState getState() const { return state_; }
    bool isReady() const { return state_ == NfsState::READY; }
    uint64_t getImageSize() const { return imageSize_; }

    // Directory listing results
    uint8_t getDirEntryCount() const { return dirEntryCount_; }
    const NfsDirEntry* getDirEntries() const { return dirEntries_; }
    bool isDirEof() const { return dirEof_; }
    uint64_t getNextDirCookie() const { return nextDirCookie_; }

private:
    KernelReactor& reactor_;
    //AsyncUDP udp_;
    WiFiUDP udp_;

    IPAddress serverIp_;
    char serverHost_[64] = {0};
    char exportPath_[96] = {0};
    char imageName_[64] = {0};

    uint16_t mountPort_ = 0;
    uint16_t nfsPort_ = 0;

    NfsFileHandle exportFh_;
    NfsFileHandle imageFh_;
    uint64_t imageSize_ = 0;

    NfsState state_ = NfsState::UNINITIALIZED;
    uint32_t nextXid_ = 0;
    uint32_t pendingXid_ = 0;
    uint32_t lastTxMs_ = 0;
    uint8_t retryCount_ = 0;
    uint8_t operationRetryCount_ = 0;

    // Active Read/Write transaction targets
    uint32_t activeOffset_ = 0;
    uint32_t activeLength_ = 0;
    uint8_t* activeReadBuf_ = nullptr;
    const uint8_t* activeWriteBuf_ = nullptr;

    // Directory listing state
    uint64_t activeDirCookie_ = 0;
    uint64_t nextDirCookie_ = 0;
    uint8_t dirCookieVerf_[8] = {0};
    NfsDirEntry dirEntries_[NFS_MAX_DIR_ENTRIES];
    uint8_t dirEntryCount_ = 0;
    bool dirEof_ = true;

    // Retransmission snapshot
    uint8_t lastTxPacket_[NFS_MAX_TX_PACKET] = {0};
    size_t lastTxLen_ = 0;

    void sendPortmapGetPort(uint32_t program, uint32_t version);
    void sendMountRequest();
    void sendLookupRequest();
    void sendCreateRequest();
    void sendReadDirRequest(uint64_t cookie);
    void sendReadRequest();
    void sendWriteRequest();
    void transmitPacket(uint16_t port, const uint8_t* data, size_t len);

    void processIncomingPacket(const uint8_t* data, size_t len);
    void handlePortmapReply(const uint8_t* payload, size_t len);
    void handleMountReply(const uint8_t* payload, size_t len);
    void handleLookupReply(const uint8_t* payload, size_t len);
    void handleCreateReply(const uint8_t* payload, size_t len);
    void handleReadDirReply(const uint8_t* payload, size_t len);
    void handleReadReply(const uint8_t* payload, size_t len);
    void handleWriteReply(const uint8_t* payload, size_t len);
    bool retryIoOrFail(uint32_t errorCode);

    static bool hasD81Extension(const char* name);
};

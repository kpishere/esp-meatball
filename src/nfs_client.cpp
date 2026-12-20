#include "nfs_client.h"
#include "debug_log.h"
#include <ESP8266WiFi.h>
#include <cstring>

// SunRPC / Portmapper / Mount / NFSv3 Constants (RFC 1813 / RFC 1833 / RFC 5531)
constexpr uint32_t RPC_VERSION      = 2;
constexpr uint32_t RPC_CALL         = 0;
constexpr uint32_t RPC_REPLY        = 1;
constexpr uint32_t MSG_ACCEPTED     = 0;
constexpr uint32_t SUCCESS          = 0;
constexpr uint32_t AUTH_NULL        = 0;
constexpr uint32_t AUTH_UNIX        = 1;

constexpr uint16_t PMAP_PORT        = 111;
constexpr uint32_t PMAP_PROG        = 100000;
constexpr uint32_t PMAP_VERS        = 2;
constexpr uint32_t PMAPPROC_GETPORT = 3;
constexpr uint32_t IPPROTO_UDP      = 17;

constexpr uint32_t MOUNT_PROG       = 100005;
constexpr uint32_t MOUNT_VERS       = 3;
constexpr uint32_t MOUNTPROC3_MNT   = 1;

constexpr uint32_t NFS_PROG         = 100003;
constexpr uint32_t NFS_VERS         = 3;
constexpr uint32_t NFSPROC3_LOOKUP  = 3;
constexpr uint32_t NFSPROC3_READ    = 6;
constexpr uint32_t NFSPROC3_WRITE   = 7;
constexpr uint32_t NFSPROC3_CREATE  = 8;
constexpr uint32_t NFSPROC3_READDIR = 16;
constexpr uint32_t D81_DIR_SECTOR_OFFSET = ((40U - 1U) * 40U + 3U) * 256U;

constexpr uint32_t NFS3_OK          = 0;
constexpr uint32_t FILE_SYNC        = 2;
constexpr uint32_t CREATE_UNCHECKED = 0;

constexpr uint32_t RPC_TIMEOUT_MS   = 1500;
constexpr uint8_t  RPC_MAX_RETRIES  = 4;
constexpr uint8_t  IO_OPERATION_MAX_RETRIES = 1;

namespace {

class XdrWriter {
public:
    XdrWriter(uint8_t* buf, size_t cap) : buf_(buf), cap_(cap), pos_(0), overflow_(false) {}

    void putU32(uint32_t v) {
        if (pos_ + 4 > cap_) { overflow_ = true; return; }
        buf_[pos_++] = (v >> 24) & 0xFF;
        buf_[pos_++] = (v >> 16) & 0xFF;
        buf_[pos_++] = (v >> 8) & 0xFF;
        buf_[pos_++] = v & 0xFF;
    }

    void putU64(uint64_t v) {
        putU32(static_cast<uint32_t>(v >> 32));
        putU32(static_cast<uint32_t>(v & 0xFFFFFFFFULL));
    }

    void putOpaque(const uint8_t* data, uint32_t len) {
        putU32(len);
        uint32_t pad = (4 - (len & 3)) & 3;
        if (pos_ + len + pad > cap_) { overflow_ = true; return; }
        if (len > 0 && data != nullptr) {
            memcpy(buf_ + pos_, data, len);
            pos_ += len;
        }
        for (uint32_t i = 0; i < pad; ++i) buf_[pos_++] = 0;
    }

    void putRawFixed(const uint8_t* data, uint32_t len) {
        if (pos_ + len > cap_) { overflow_ = true; return; }
        memcpy(buf_ + pos_, data, len);
        pos_ += len;
    }

    void putString(const char* str) {
        uint32_t len = str ? static_cast<uint32_t>(strlen(str)) : 0;
        putOpaque(reinterpret_cast<const uint8_t*>(str), len);
    }

    void putRpcHeader(uint32_t xid, uint32_t prog, uint32_t vers, uint32_t proc) {
        putU32(xid);
        putU32(RPC_CALL);
        putU32(RPC_VERSION);
        putU32(prog);
        putU32(vers);
        putU32(proc);

        // AUTH_UNIX credential (uid=0, gid=0, machine="c1581")
        putU32(AUTH_UNIX);
        uint8_t authBody[32];
        XdrWriter auth(authBody, sizeof(authBody));
        auth.putU32(0);          // stamp
        auth.putString("c1581"); // machinename
        auth.putU32(0);          // uid
        auth.putU32(0);          // gid
        auth.putU32(0);          // auxiliary gids count
        putOpaque(authBody, auth.size());

        // AUTH_NULL verifier
        putU32(AUTH_NULL);
        putU32(0);
    }

    // Minimal sattr3 for NFSPROC3_CREATE (mode = 0664, all other fields unset)
    void putCreateSattr3(uint32_t mode) {
        putU32(1); putU32(mode); // set_mode = TRUE
        putU32(0);               // set_uid = FALSE
        putU32(0);               // set_gid = FALSE
        putU32(0);               // set_size = FALSE
        putU32(0);               // set_atime = DONT_CHANGE
        putU32(0);               // set_mtime = DONT_CHANGE
    }

    size_t size() const { return pos_; }
    bool ok() const { return !overflow_; }

private:
    uint8_t* buf_;
    size_t cap_;
    size_t pos_;
    bool overflow_;
};

class XdrReader {
public:
    XdrReader(const uint8_t* buf, size_t len) : buf_(buf), len_(len), pos_(0), err_(false) {}

    uint32_t getU32() {
        if (pos_ + 4 > len_) { err_ = true; return 0; }
        uint32_t v = (static_cast<uint32_t>(buf_[pos_]) << 24) |
                     (static_cast<uint32_t>(buf_[pos_ + 1]) << 16) |
                     (static_cast<uint32_t>(buf_[pos_ + 2]) << 8) |
                     static_cast<uint32_t>(buf_[pos_ + 3]);
        pos_ += 4;
        return v;
    }

    uint64_t getU64() {
        uint64_t hi = getU32();
        uint64_t lo = getU32();
        return (hi << 32) | lo;
    }

    bool skip(size_t bytes) {
        if (pos_ + bytes > len_) { err_ = true; return false; }
        pos_ += bytes;
        return true;
    }

    bool getFixed(uint8_t* out, size_t bytes) {
        if (pos_ + bytes > len_) { err_ = true; return false; }
        memcpy(out, buf_ + pos_, bytes);
        pos_ += bytes;
        return true;
    }

    bool getFileHandle(NfsFileHandle& fh) {
        uint32_t fhLen = getU32();
        if (err_ || fhLen > NFS3_FHSIZE) { err_ = true; return false; }
        uint32_t pad = (4 - (fhLen & 3)) & 3;
        if (pos_ + fhLen + pad > len_) { err_ = true; return false; }
        fh.len = fhLen;
        memcpy(fh.data, buf_ + pos_, fhLen);
        pos_ += fhLen + pad;
        return true;
    }

    bool getString(char* out, size_t outCap) {
        uint32_t sLen = getU32();
        uint32_t pad = (4 - (sLen & 3)) & 3;
        if (err_ || pos_ + sLen + pad > len_) { err_ = true; return false; }
        size_t copyLen = (sLen < (outCap - 1)) ? sLen : (outCap - 1);
        memcpy(out, buf_ + pos_, copyLen);
        out[copyLen] = '\0';
        pos_ += sLen + pad;
        return true;
    }

    bool skipPostOpAttr() {
        uint32_t present = getU32();
        if (err_) return false;
        if (present == 1) {
            return skip(84); // RFC 1813 fattr3 is fixed 84 bytes
        }
        return true;
    }

    bool skipPostOpFh3() {
        uint32_t present = getU32();
        if (err_) return false;
        if (present == 1) {
            NfsFileHandle tmp;
            return getFileHandle(tmp);
        }
        return true;
    }

    bool getPostOpAttr(uint64_t& fileId, uint64_t& size,
                       uint32_t& mtimeSec, uint32_t& mtimeNsec, bool& present) {
        present = getU32() == 1;
        if (err_ || !present) return !err_;

        getU32(); // type
        getU32(); // mode
        getU32(); // nlink
        getU32(); // uid
        getU32(); // gid
        size = getU64();
        getU64(); // used
        getU32(); // rdev major
        getU32(); // rdev minor
        getU64(); // fsid
        fileId = getU64();
        getU32(); // atime seconds
        getU32(); // atime nanoseconds
        mtimeSec = getU32();
        mtimeNsec = getU32();
        getU32(); // ctime seconds
        getU32(); // ctime nanoseconds
        return !err_;
    }

    bool getWccPostOpAttr(uint64_t& fileId, uint64_t& size,
                          uint32_t& mtimeSec, uint32_t& mtimeNsec, bool& present) {
        uint32_t prePresent = getU32();
        if (err_) return false;
        if (prePresent == 1 && !skip(24)) return false;
        return getPostOpAttr(fileId, size, mtimeSec, mtimeNsec, present);
    }

    const uint8_t* currentPtr() const { return buf_ + pos_; }
    size_t remaining() const { return (pos_ <= len_) ? (len_ - pos_) : 0; }
    bool ok() const { return !err_; }

private:
    const uint8_t* buf_;
    size_t len_;
    size_t pos_;
    bool err_;
};

} // namespace

NfsClient::NfsClient(KernelReactor& reactor) : reactor_(reactor) {}

bool NfsClient::hasD81Extension(const char* name) {
    if (!name) return false;
    size_t len = strlen(name);
    if (len < 4) return false;
    const char* ext = name + len - 4;
    return (strcasecmp(ext, ".d81") == 0);
}

void NfsClient::begin(const char* serverHost, const char* exportPath, const char* imageName) {
    nextXid_ = ESP.random();
    imageSize_ = 0;
    memset(serverHost_, 0, sizeof(serverHost_));
    memset(exportPath_, 0, sizeof(exportPath_));
    memset(imageName_, 0, sizeof(imageName_));
    strncpy(serverHost_, serverHost, sizeof(serverHost_) - 1);
    strncpy(exportPath_, exportPath, sizeof(exportPath_) - 1);
    strncpy(imageName_, imageName, sizeof(imageName_) - 1);

    debugLogPrintf("[NFS] Mounting host='%s' export='%s' img='%s'",
        serverHost_, exportPath_, imageName_);
    debugLogPrintf("[NFS] RPC XID seed=%08lX",
                   static_cast<unsigned long>(nextXid_));

    mountPort_ = 0;
    nfsPort_ = 0;
    exportFh_.clear();
    imageFh_.clear();

    if (!WiFi.hostByName(serverHost_, serverIp_) || serverIp_ == IPAddress(0, 0, 0, 0)) {
        state_ = NfsState::ERROR;
        reactor_.postEvent(EventType::NFS_ERROR, 1);
        return;
    }

    udp_.stop();
    if (!udp_.begin(15810)) {
        state_ = NfsState::ERROR;
        reactor_.postEvent(EventType::NFS_ERROR, 2);
        return;
    }

    retryCount_ = 0;
    state_ = NfsState::RESOLVING_MOUNT_PORT;
    sendPortmapGetPort(MOUNT_PROG, MOUNT_VERS);
}


bool NfsClient::selectImage(const char* imageName) {
    if (exportFh_.len == 0 || nfsPort_ == 0) return false;
    strncpy(imageName_, imageName, sizeof(imageName_) - 1);
    imageSize_ = 0;
    imageFh_.clear();
    retryCount_ = 0;
    state_ = NfsState::LOOKING_UP_IMAGE;
    sendLookupRequest();
    return true;
}

bool NfsClient::createImageAsync(const char* imageName) {
    if (exportFh_.len == 0 || nfsPort_ == 0) return false;
    strncpy(imageName_, imageName, sizeof(imageName_) - 1);
    imageFh_.clear();
    retryCount_ = 0;
    state_ = NfsState::CREATING_IMAGE;
    sendCreateRequest();
    return true;
}

bool NfsClient::readDirAsync(uint64_t cookie) {
    if (exportFh_.len == 0 || nfsPort_ == 0) return false;
    activeDirCookie_ = cookie;
    if (cookie == 0) {
        memset(dirCookieVerf_, 0, sizeof(dirCookieVerf_));
    }
    dirEntryCount_ = 0;
    dirEof_ = true;
    retryCount_ = 0;
    operationRetryCount_ = 0;
    state_ = NfsState::READING_DIR;
    sendReadDirRequest(cookie);
    return true;
}

bool NfsClient::readAsync(uint32_t fileOffset, uint32_t length, uint8_t* destBuffer) {
    if (state_ != NfsState::READY || imageFh_.len == 0 || destBuffer == nullptr) {
        return false;
    }
    activeOffset_ = fileOffset;
    activeLength_ = length;
    activeReadBuf_ = destBuffer;
    retryCount_ = 0;
    operationRetryCount_ = 0;
    state_ = NfsState::READING_BLOCK;
    sendReadRequest();
    return true;
}

bool NfsClient::writeAsync(uint32_t fileOffset, uint32_t length, const uint8_t* srcBuffer) {
    if (state_ != NfsState::READY || imageFh_.len == 0 || srcBuffer == nullptr) {
        debugLogPrintf("[NFS] writeAsync rejected state=%d", (int)state_);
        return false;
    }
    activeOffset_ = fileOffset;
    activeLength_ = length;
    activeWriteBuf_ = srcBuffer;
    retryCount_ = 0;
    operationRetryCount_ = 0;
    state_ = NfsState::WRITING_BLOCK;
    sendWriteRequest();
    return true;
}

void NfsClient::tick() {
    if (state_ == NfsState::UNINITIALIZED) {
        return;
    }

    int pktSize = udp_.parsePacket();
    if (pktSize > 0) {
        uint8_t rxBuf[1024];
        int n = udp_.read(rxBuf, sizeof(rxBuf));
        if (n > 0) {
            processIncomingPacket(rxBuf, static_cast<size_t>(n));
        }
    }

    if (state_ == NfsState::READY || state_ == NfsState::ERROR) {
        return;
    }

    uint32_t now = millis();
    if ((now - lastTxMs_) >= RPC_TIMEOUT_MS) {
        if (retryCount_ >= RPC_MAX_RETRIES) {
            if (state_ == NfsState::READING_DIR ||
                state_ == NfsState::READING_BLOCK ||
                state_ == NfsState::WRITING_BLOCK) {
                retryIoOrFail(0xFF);
            } else {
                state_ = NfsState::ERROR;
                reactor_.postEvent(EventType::NFS_ERROR, 0xFF);
            }
            return;
        }
        retryCount_++;
        uint16_t targetPort = (state_ == NfsState::RESOLVING_MOUNT_PORT ||
                               state_ == NfsState::RESOLVING_NFS_PORT)
                                  ? PMAP_PORT
                                  : (state_ == NfsState::MOUNTING_EXPORT ? mountPort_ : nfsPort_);
        if (lastTxLen_ > 0 && targetPort > 0) {
            udp_.beginPacket(serverIp_, targetPort);
            udp_.write(lastTxPacket_, lastTxLen_);
            udp_.endPacket();
            lastTxMs_ = now;
        }
    }
}

void NfsClient::transmitPacket(uint16_t port, const uint8_t* data, size_t len) {
    if (len > sizeof(lastTxPacket_)) return;
    memcpy(lastTxPacket_, data, len);
    lastTxLen_ = len;
    lastTxMs_ = millis();
    udp_.beginPacket(serverIp_, port);
    udp_.write(lastTxPacket_, lastTxLen_);
    udp_.endPacket();
}

void NfsClient::sendPortmapGetPort(uint32_t program, uint32_t version) {
    uint8_t pkt[128];
    XdrWriter w(pkt, sizeof(pkt));
    pendingXid_ = nextXid_++;
    w.putRpcHeader(pendingXid_, PMAP_PROG, PMAP_VERS, PMAPPROC_GETPORT);
    w.putU32(program);
    w.putU32(version);
    w.putU32(IPPROTO_UDP);
    w.putU32(0);
    if (w.ok()) transmitPacket(PMAP_PORT, pkt, w.size());
}

void NfsClient::sendMountRequest() {
    uint8_t pkt[256];
    XdrWriter w(pkt, sizeof(pkt));
    pendingXid_ = nextXid_++;
    w.putRpcHeader(pendingXid_, MOUNT_PROG, MOUNT_VERS, MOUNTPROC3_MNT);
    w.putString(exportPath_);
    if (w.ok()) transmitPacket(mountPort_, pkt, w.size());
}

void NfsClient::sendLookupRequest() {
    uint8_t pkt[256];
    XdrWriter w(pkt, sizeof(pkt));
    pendingXid_ = nextXid_++;
    w.putRpcHeader(pendingXid_, NFS_PROG, NFS_VERS, NFSPROC3_LOOKUP);
    w.putOpaque(exportFh_.data, exportFh_.len);
    w.putString(imageName_);
    if (w.ok()) transmitPacket(nfsPort_, pkt, w.size());
}

void NfsClient::sendCreateRequest() {
    uint8_t pkt[320];
    XdrWriter w(pkt, sizeof(pkt));
    pendingXid_ = nextXid_++;
    w.putRpcHeader(pendingXid_, NFS_PROG, NFS_VERS, NFSPROC3_CREATE);
    w.putOpaque(exportFh_.data, exportFh_.len);
    w.putString(imageName_);
    w.putU32(CREATE_UNCHECKED);
    w.putCreateSattr3(0664);
    if (w.ok()) transmitPacket(nfsPort_, pkt, w.size());
}

void NfsClient::sendReadDirRequest(uint64_t cookie) {
    uint8_t pkt[256];
    XdrWriter w(pkt, sizeof(pkt));
    pendingXid_ = nextXid_++;
    w.putRpcHeader(pendingXid_, NFS_PROG, NFS_VERS, NFSPROC3_READDIR);
    w.putOpaque(exportFh_.data, exportFh_.len);
    w.putU64(cookie);
    w.putRawFixed(dirCookieVerf_, 8); // cookieverf3 (8 bytes)
    w.putU32(1024);                   // dircount max bytes
    if (w.ok()) transmitPacket(nfsPort_, pkt, w.size());
}

void NfsClient::sendReadRequest() {
    uint8_t pkt[256];
    XdrWriter w(pkt, sizeof(pkt));
    pendingXid_ = nextXid_++;
    w.putRpcHeader(pendingXid_, NFS_PROG, NFS_VERS, NFSPROC3_READ);
    w.putOpaque(imageFh_.data, imageFh_.len);
    w.putU64(static_cast<uint64_t>(activeOffset_));
    w.putU32(activeLength_);
    if (w.ok()) transmitPacket(nfsPort_, pkt, w.size());
}

void NfsClient::sendWriteRequest() {
    uint8_t pkt[NFS_MAX_TX_PACKET];
    XdrWriter w(pkt, sizeof(pkt));
    pendingXid_ = nextXid_++;
    w.putRpcHeader(pendingXid_, NFS_PROG, NFS_VERS, NFSPROC3_WRITE);
    w.putOpaque(imageFh_.data, imageFh_.len);
    size_t offsetField = w.size();
    w.putU64(static_cast<uint64_t>(activeOffset_));
    w.putU32(activeLength_);
    w.putU32(FILE_SYNC);
    size_t dataLengthField = w.size();
    w.putOpaque(activeWriteBuf_, activeLength_);
    if (w.ok()) {
        if (activeOffset_ == D81_DIR_SECTOR_OFFSET && activeLength_ > 130) {
            debugLogPrintf("[NFS WRITE] RPC offset bytes=%02X%02X%02X%02X len=%02X%02X%02X%02X byte130=%02X",
                           pkt[offsetField + 4], pkt[offsetField + 5],
                           pkt[offsetField + 6], pkt[offsetField + 7],
                           pkt[dataLengthField], pkt[dataLengthField + 1],
                           pkt[dataLengthField + 2], pkt[dataLengthField + 3],
                           pkt[dataLengthField + 4 + 130]);
        }
        transmitPacket(nfsPort_, pkt, w.size());
    }
}

void NfsClient::processIncomingPacket(const uint8_t* data, size_t len) {
    XdrReader r(data, len);
    uint32_t xid = r.getU32();
    uint32_t msgType = r.getU32();
    if (!r.ok() || xid != pendingXid_ || msgType != RPC_REPLY) return;

    uint32_t replyStat = r.getU32();
    if (replyStat != MSG_ACCEPTED) {
        if (state_ == NfsState::READING_DIR ||
            state_ == NfsState::READING_BLOCK ||
            state_ == NfsState::WRITING_BLOCK) {
            retryIoOrFail(10);
        } else {
            state_ = NfsState::ERROR;
            reactor_.postEvent(EventType::NFS_ERROR, 10);
        }
        return;
    }

    r.getU32(); // verf flavor
    uint32_t verfLen = r.getU32();
    r.skip((verfLen + 3) & ~3U);

    uint32_t acceptStat = r.getU32();
    if (!r.ok() || acceptStat != SUCCESS) {
        if (state_ == NfsState::READING_DIR ||
            state_ == NfsState::READING_BLOCK ||
            state_ == NfsState::WRITING_BLOCK) {
            retryIoOrFail(11);
        } else {
            state_ = NfsState::ERROR;
            reactor_.postEvent(EventType::NFS_ERROR, 11);
        }
        return;
    }

    const uint8_t* body = r.currentPtr();
    size_t bodyLen = r.remaining();

    switch (state_) {
        case NfsState::RESOLVING_MOUNT_PORT:
        case NfsState::RESOLVING_NFS_PORT:
            handlePortmapReply(body, bodyLen);
            break;
        case NfsState::MOUNTING_EXPORT:
            handleMountReply(body, bodyLen);
            break;
        case NfsState::LOOKING_UP_IMAGE:
            handleLookupReply(body, bodyLen);
            break;
        case NfsState::CREATING_IMAGE:
            handleCreateReply(body, bodyLen);
            break;
        case NfsState::READING_DIR:
            handleReadDirReply(body, bodyLen);
            break;
        case NfsState::READING_BLOCK:
            handleReadReply(body, bodyLen);
            break;
        case NfsState::WRITING_BLOCK:
            handleWriteReply(body, bodyLen);
            break;
        default:
            break;
    }
}

void NfsClient::handlePortmapReply(const uint8_t* payload, size_t len) {
    XdrReader r(payload, len);
    uint32_t port = r.getU32();
    if (!r.ok() || port == 0) {
        state_ = NfsState::ERROR;
        reactor_.postEvent(EventType::NFS_ERROR, 20);
        return;
    }

    retryCount_ = 0;
    if (state_ == NfsState::RESOLVING_MOUNT_PORT) {
        mountPort_ = static_cast<uint16_t>(port);
        state_ = NfsState::RESOLVING_NFS_PORT;
        sendPortmapGetPort(NFS_PROG, NFS_VERS);
    } else {
        nfsPort_ = static_cast<uint16_t>(port);
        state_ = NfsState::MOUNTING_EXPORT;
        sendMountRequest();
    }
}

void NfsClient::handleMountReply(const uint8_t* payload, size_t len) {
    XdrReader r(payload, len);
    uint32_t status = r.getU32();
    if (!r.ok() || status != NFS3_OK || !r.getFileHandle(exportFh_)) {
        state_ = NfsState::ERROR;
        reactor_.postEvent(EventType::NFS_ERROR, static_cast<uint16_t>(status));
        return;
    }

    retryCount_ = 0;
    if (imageName_[0] != '\0') {
        state_ = NfsState::LOOKING_UP_IMAGE;
        sendLookupRequest();
    } else {
        state_ = NfsState::READY;
        reactor_.postEvent(EventType::NFS_MOUNTED, 0);
    }
}

void NfsClient::handleLookupReply(const uint8_t* payload, size_t len) {
    XdrReader r(payload, len);
    uint32_t status = r.getU32();
    if (!r.ok() || status != NFS3_OK || !r.getFileHandle(imageFh_)) {
        state_ = NfsState::READY; // Export stays mounted so user can browse/create
        reactor_.postEvent(EventType::NFS_ERROR, static_cast<uint16_t>(status));
        return;
    }

    uint64_t fileId = 0;
    uint64_t size = 0;
    uint32_t mtimeSec = 0;
    uint32_t mtimeNsec = 0;
    bool attrsPresent = false;
    imageSize_ = 0;
    if (r.getPostOpAttr(fileId, size, mtimeSec, mtimeNsec, attrsPresent) &&
        attrsPresent) {
        imageSize_ = size;
        debugLogPrintf("[NFS LOOKUP] img=%s fhlen=%lu fileid=%llu size=%llu mtime=%lu.%09lu",
                       imageName_, static_cast<unsigned long>(imageFh_.len),
                       static_cast<unsigned long long>(fileId),
                       static_cast<unsigned long long>(size),
                       static_cast<unsigned long>(mtimeSec),
                       static_cast<unsigned long>(mtimeNsec));
    }

    retryCount_ = 0;
    state_ = NfsState::READY;
    reactor_.postEvent(EventType::NFS_MOUNTED, 1);
}

void NfsClient::handleCreateReply(const uint8_t* payload, size_t len) {
    XdrReader r(payload, len);
    uint32_t status = r.getU32();
    if (!r.ok() || status != NFS3_OK) {
        state_ = NfsState::READY;
        reactor_.postEvent(EventType::NFS_ERROR, static_cast<uint16_t>(status));
        return;
    }

    // CREATE3resok: post_op_fh3 obj, post_op_attr obj_attributes, wcc_data dir_wcc
    uint32_t fhPresent = r.getU32();
    if (fhPresent == 1) {
        if (!r.getFileHandle(imageFh_)) {
            state_ = NfsState::ERROR;
            reactor_.postEvent(EventType::NFS_ERROR, 31);
            return;
        }
    } else {
        // Rare server behavior: fall back to explicit LOOKUP
        retryCount_ = 0;
        state_ = NfsState::LOOKING_UP_IMAGE;
        sendLookupRequest();
        return;
    }

    retryCount_ = 0;
    state_ = NfsState::READY;
    reactor_.postEvent(EventType::NFS_IMAGE_CREATED, 1);
}

void NfsClient::handleReadDirReply(const uint8_t* payload, size_t len) {
    XdrReader r(payload, len);
    uint32_t status = r.getU32();
    if (!r.ok() || status != NFS3_OK) {
        retryIoOrFail(r.ok() ? status : 0xFE);
        return;
    }

    // READDIR3resok: post_op_attr dir_attributes, cookieverf3 (8 bytes), dirlist3 reply
    uint8_t replyCookieVerf[sizeof(dirCookieVerf_)];
    if (!r.skipPostOpAttr() || !r.getFixed(replyCookieVerf, sizeof(replyCookieVerf))) {
        retryIoOrFail(40);
        return;
    }

    dirEntryCount_ = 0;
    while (true) {
        uint32_t valueFollows = r.getU32();
        if (!r.ok()) {
            retryIoOrFail(41);
            return;
        }
        if (valueFollows == 0) {
            break;
        }
        r.getU64(); // fileid3 (8 bytes)
        char entryName[48];
        if (!r.ok() || !r.getString(entryName, sizeof(entryName))) {
            retryIoOrFail(41);
            return;
        }
        uint64_t cookie = r.getU64();
        if (!r.ok()) {
            retryIoOrFail(41);
            return;
        }
        nextDirCookie_ = cookie;

        // Filter out "." and ".." and collect directory entries
        if (strcmp(entryName, ".") != 0 && strcmp(entryName, "..") != 0) {
            if (dirEntryCount_ < NFS_MAX_DIR_ENTRIES) {
                strncpy(dirEntries_[dirEntryCount_].name, entryName, sizeof(dirEntries_[0].name) - 1);
                dirEntries_[dirEntryCount_].name[sizeof(dirEntries_[0].name) - 1] = '\0';
                dirEntries_[dirEntryCount_].isD81 = hasD81Extension(entryName);
                dirEntryCount_++;
            }
        }
    }

    uint32_t eofFlag = r.getU32();
    if (!r.ok()) {
        retryIoOrFail(41);
        return;
    }
    dirEof_ = (eofFlag != 0);

    memcpy(dirCookieVerf_, replyCookieVerf, sizeof(dirCookieVerf_));
    retryCount_ = 0;
    operationRetryCount_ = 0;
    state_ = NfsState::READY;
    reactor_.postEvent(EventType::NFS_DIR_LISTED, dirEntryCount_);
}

void NfsClient::handleReadReply(const uint8_t* payload, size_t len) {
    XdrReader r(payload, len);
    uint32_t status = r.getU32();
    if (!r.ok() || status != NFS3_OK) {
        retryIoOrFail(r.ok() ? status : 0xFE);
        return;
    }

    if (!r.skipPostOpAttr()) {
        retryIoOrFail(30);
        return;
    }

    uint32_t count = r.getU32();
    r.getU32(); // eof flag
    uint32_t dataLen = r.getU32();
    if (!r.ok() || r.remaining() < dataLen || activeReadBuf_ == nullptr) {
        retryIoOrFail(31);
        return;
    }

    uint32_t copyBytes = (dataLen < activeLength_) ? dataLen : activeLength_;
    memcpy(activeReadBuf_, r.currentPtr(), copyBytes);
    if (copyBytes < activeLength_) {
        memset(activeReadBuf_ + copyBytes, 0, activeLength_ - copyBytes);
    }

    state_ = NfsState::READY;
    operationRetryCount_ = 0;
    reactor_.postEvent(EventType::NFS_SECTOR_READY, static_cast<uint16_t>(count));
}

void NfsClient::handleWriteReply(const uint8_t* payload, size_t len) {
    XdrReader r(payload, len);
    uint32_t status = r.getU32();
    if (!r.ok() || status != NFS3_OK) {
        retryIoOrFail(r.ok() ? status : 0xFE);
        return;
    }

    uint64_t fileId = 0;
    uint64_t size = 0;
    uint32_t mtimeSec = 0;
    uint32_t mtimeNsec = 0;
    bool attrsPresent = false;
    if (!r.getWccPostOpAttr(fileId, size, mtimeSec, mtimeNsec, attrsPresent)) {
        retryIoOrFail(32);
        return;
    }

    uint32_t writtenCount = r.getU32();
    uint32_t committed = r.getU32();
    r.skip(8);  // writeverf3 (8 bytes)

    if (!r.ok() || writtenCount < activeLength_) {
        retryIoOrFail(33);
        return;
    }

    if (activeOffset_ == D81_DIR_SECTOR_OFFSET) {
        debugLogPrintf("[NFS WRITE] dir reply count=%lu committed=%lu attrs=%u fileid=%llu size=%llu mtime=%lu.%09lu",
                       static_cast<unsigned long>(writtenCount),
                       static_cast<unsigned long>(committed),
                       static_cast<unsigned>(attrsPresent),
                       static_cast<unsigned long long>(fileId),
                       static_cast<unsigned long long>(size),
                       static_cast<unsigned long>(mtimeSec),
                       static_cast<unsigned long>(mtimeNsec));
    }

    state_ = NfsState::READY;
    operationRetryCount_ = 0;
    reactor_.postEvent(EventType::NFS_SECTOR_WRITTEN, static_cast<uint16_t>(writtenCount));
}

bool NfsClient::retryIoOrFail(uint32_t errorCode) {
    if (operationRetryCount_ < IO_OPERATION_MAX_RETRIES) {
        ++operationRetryCount_;
        retryCount_ = 0;
        switch (state_) {
            case NfsState::READING_DIR:
                sendReadDirRequest(activeDirCookie_);
                return true;
            case NfsState::READING_BLOCK:
                sendReadRequest();
                return true;
            case NfsState::WRITING_BLOCK:
                sendWriteRequest();
                return true;
            default:
                break;
        }
    }

    NfsIoOperation operation;
    switch (state_) {
        case NfsState::READING_DIR:
            operation = NfsIoOperation::DIRECTORY_READ;
            break;
        case NfsState::READING_BLOCK:
            operation = NfsIoOperation::SECTOR_READ;
            break;
        case NfsState::WRITING_BLOCK:
            operation = NfsIoOperation::SECTOR_WRITE;
            break;
        default:
            return false;
    }

    state_ = NfsState::READY;
    pendingXid_ = nextXid_++;
    reactor_.postEvent(EventType::NFS_IO_FAILED,
                       static_cast<uint32_t>(operation), errorCode);
    return false;
}

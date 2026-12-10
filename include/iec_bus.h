#pragma once

#include <Arduino.h>
#include "config.h"
#include "reactor.h"

// ============================================================================
// Commodore IEC Protocol Constants (ATN Bus Commands & Secondary Addresses)
// ============================================================================
enum class IecAtnCommand : uint8_t {
    LISTEN_BASE   = 0x20,
    UNLISTEN      = 0x3F,
    TALK_BASE     = 0x40,
    UNTALK        = 0x5F,
    DATA_BASE     = 0x60,
    CLOSE_BASE    = 0xE0,
    OPEN_BASE     = 0xF0
};

enum class IecProtocolState : uint8_t {
    BUS_IDLE = 0,
    ATN_ACTIVE_RECV,
    LISTEN_DATA_LOOP,
    TURNAROUND_TO_TALK,
    TALK_DATA_LOOP,
    BURST_READ_SECTOR,
    BURST_WRITE_SECTOR,
    BUS_ERROR_TIMEOUT
};

// ============================================================================
// Delegate Interface implemented by Drive1581
// ============================================================================
enum class IecReadResult : uint8_t {
    BYTE_READY,   // Valid byte placed in outByte
    WAIT_ASYNC,   // Async NFS read in flight -> keep CLK held LOW & yield
    END_OR_ERROR  // EOF reached or file not found -> abort TALK
};

class IecDeviceDelegate {
public:
    virtual ~IecDeviceDelegate() = default;

    virtual void onIecOpen(uint8_t channel) = 0;
    virtual void onIecClose(uint8_t channel) = 0;
    virtual bool onIecWriteByte(uint8_t channel, uint8_t byte, bool eoi) = 0;
    virtual IecReadResult onIecReadByte(uint8_t channel, uint8_t& outByte, bool& outEoi) = 0;
    virtual bool isDeviceBusy() const { return false; }

    // 1581 Burst Mode Delegate Hooks
    virtual bool onBurstPrepareRead(uint8_t track, uint8_t sector, uint8_t count) = 0;
    virtual const uint8_t* onBurstFetchNextSector(uint8_t& outStatus) = 0;
    virtual bool onBurstCommitSector(uint8_t track, uint8_t sector, const uint8_t* data, uint8_t& outStatus) = 0;
};

// ============================================================================
// IecBus: Two-Tier IEC Protocol & 1581 Burst Mode Handler
// ============================================================================
class IecBus {
public:
    IecBus(KernelReactor& reactor, uint8_t deviceId = 8);

    void begin(IecDeviceDelegate* delegate);
    void setDeviceId(uint8_t deviceId);
    uint8_t getDeviceId() const { return _deviceId; }

    // Tier 1: Non-blocking Reactor Poll
    void poll();
    bool isIdle() const { return _state == IecProtocolState::BUS_IDLE && !_atnPending; }
    bool isWaitingTalk() const {     
        return _state == IecProtocolState::TALK_DATA_LOOP ||
               _state == IecProtocolState::TURNAROUND_TO_TALK;
    }

    // Tier 2: Burst Mode Critical Section Primitives
    // Sends a 256-byte sector via SRQ fast serial shift clock + DATA
    bool burstSendSector(const uint8_t* sectorData, uint8_t burstStatusByte);

    // Receives a 256-byte sector from C128 via CLK handshake + DATA
    bool burstReceiveSector(uint8_t* outSectorData);

    // Sends a single burst status byte (used for errors or U0 inquiry/verify)
    bool burstSendByte(uint8_t value);

    // Enter burst mode transfer loops (called by Drive1581 when U0 command arrives)
    void startBurstReadTransfer(uint8_t startTrack, uint8_t startSector, uint8_t sectorCount, uint8_t interleave);
    void startBurstWriteTransfer(uint8_t startTrack, uint8_t startSector, uint8_t sectorCount, uint8_t interleave);

    // ISR Hooks (must reside in IRAM)
    static void IRAM_ATTR onAtnFallingISR();
    static void IRAM_ATTR onResetFallingISR();

private:
    KernelReactor& _reactor;
    IecDeviceDelegate* _delegate;
    uint8_t _deviceId;

    IecProtocolState _state;
    bool _isListener;
    bool _isTalker;
    uint8_t _currentChannel;
    uint8_t _lastSecondaryCmd;

    // Burst Mode Transfer Context
    uint8_t _burstTrack;
    uint8_t _burstSector;
    uint8_t _burstRemaining;
    uint8_t _burstInterleave;
    uint8_t _burstScratch[256];

    static volatile bool _atnPending;
    static volatile bool _resetPending;

    // Open-Collector Line Helpers (static + IRAM-safe via direct registers)
    static inline void pullClkLow()    { GPOC = (1 << PIN_IEC_CLK);  GPES = (1 << PIN_IEC_CLK); }
    static inline void releaseClk()    { GPEC = (1 << PIN_IEC_CLK); }
    static inline bool readClk()       { return (GPI & (1 << PIN_IEC_CLK)) != 0; }

    static inline void pullDataLow()   { GPOC = (1 << PIN_IEC_DATA); GPES = (1 << PIN_IEC_DATA); }
    static inline void releaseData()   { GPEC = (1 << PIN_IEC_DATA); }
    static inline bool readData()      { return (GPI & (1 << PIN_IEC_DATA)) != 0; }

    static inline void pullSrqLow()    { GPOC = (1 << PIN_IEC_SRQ);  GPES = (1 << PIN_IEC_SRQ); }
    static inline void releaseSrq()    { GPEC = (1 << PIN_IEC_SRQ); }
    static inline bool readSrq()       { return (GPI & (1 << PIN_IEC_SRQ)) != 0; }

    static inline bool readAtn()       { return (GPI & (1 << PIN_IEC_ATN)) != 0; }
    
    // Standard IEC Bit-Bang Byte Primitives
    bool receiveByte(uint8_t& outByte, bool& outEoi, bool isAtnByte);
    bool sendByte(uint8_t byte, bool isEoi);
    void enterAtnReceive();
    void handleAtnCommandByte(uint8_t cmd);
    bool waitForLineState(uint8_t pin, bool targetHigh, uint32_t timeoutUs);
};

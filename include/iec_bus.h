#pragma once

#include <type_traits>
#include <Arduino.h>
#include "config.h"
#include "reactor.h"

// ============================================================================
// Commodore IEC Protocol Constants (ATN Bus Commands & Secondary Addresses)
// ============================================================================
enum class IecAtnCommand : uint8_t {
    NONE          = 0x00,
    LISTEN_BASE   = 0x20,
    UNLISTEN      = 0x3F,
    TALK_BASE     = 0x40,
    UNTALK        = 0x5F,
    DATA_BASE     = 0x60,
    CLOSE_BASE    = 0xE0,
    OPEN_BASE     = 0xF0
};

// 1. Enables: (cmd & IecAtnCommand::CLOSE_BASE) == IecAtnCommand::LISTEN_BASE
constexpr inline IecAtnCommand operator&(IecAtnCommand lhs, IecAtnCommand rhs) noexcept {
    using T = std::underlying_type_t<IecAtnCommand>;
    return static_cast<IecAtnCommand>(static_cast<T>(lhs) & static_cast<T>(rhs));
}

// 2. Optional: Enables masking a raw uint8_t byte directly with an IecAtnCommand mask
// Example: (rawByte & IecAtnCommand::CLOSE_BASE) == IecAtnCommand::LISTEN_BASE
constexpr inline IecAtnCommand operator&(uint8_t lhs, IecAtnCommand rhs) noexcept {
    using T = std::underlying_type_t<IecAtnCommand>;
    return static_cast<IecAtnCommand>(lhs & static_cast<T>(rhs));
}

// Compare raw uint8_t on the left with IecAtnCommand on the right
// Example: if (rawByte == IecAtnCommand::UNLISTEN)
constexpr inline bool operator==(uint8_t lhs, IecAtnCommand rhs) noexcept {
    using T = std::underlying_type_t<IecAtnCommand>;
    return lhs == static_cast<T>(rhs);
}

// Compare IecAtnCommand on the left with raw uint8_t on the right
// Example: if (IecAtnCommand::UNLISTEN == rawByte)
constexpr inline bool operator==(IecAtnCommand lhs, uint8_t rhs) noexcept {
    return rhs == lhs;
}

// ============================================================================
// Timestamped ISR events replayed by poll()
// ============================================================================

enum class EventsPending : uint8_t {
    None = 0,
    AttnFalling = 1 << 0,
    AttnRising  = 1 << 1, 
    ClkFalling  = 1 << 2,
    ClkRising   = 1 << 3,
    BurstRead   = 1 << 4,
    BurstWrite  = 1 << 5,
    // = 1 << 6,
    ResetFalling = 1 << 7
};

// Enable bitwise OR to combine flags
inline EventsPending operator|(volatile EventsPending lhs, EventsPending rhs) noexcept {
    using T = std::underlying_type_t<EventsPending>;
    return static_cast<EventsPending>(static_cast<T>(lhs) | static_cast<T>(rhs));
}

// Enable bitwise AND to check flags
inline void operator|=(volatile EventsPending& lhs, EventsPending rhs) noexcept {
    using T = std::underlying_type_t<EventsPending>;
    lhs = static_cast<EventsPending>(static_cast<T>(lhs) | static_cast<T>(rhs));
}

inline EventsPending operator~(EventsPending rhs) noexcept {
    using T = std::underlying_type_t<EventsPending>;
    return static_cast<EventsPending>(~static_cast<T>(rhs));
}

inline void operator&=(EventsPending& lhs, EventsPending rhs) noexcept {
    using T = std::underlying_type_t<EventsPending>;
    lhs = static_cast<EventsPending>(static_cast<T>(lhs) & static_cast<T>(rhs));
}

inline void clearFlag(volatile EventsPending& flags, EventsPending flagToClear) noexcept {
    using T = std::underlying_type_t<EventsPending>;
    flags = static_cast<EventsPending>(static_cast<T>(flags) & ~static_cast<T>(flagToClear));
}

// Helper function for clean boolean checks
inline bool has_flag(volatile EventsPending value, EventsPending flag) noexcept {
    using T = std::underlying_type_t<EventsPending>;
    return (static_cast<T>(value) & static_cast<T>(flag)) == static_cast<T>(flag);
}

enum class IecProtocolState : uint8_t {
    //                     ATTN CLK DATA SRQ  || H-high, L-low, HC-Host clocked, V-Variable, T-C64 toggles
    //                                           DRL-device releases then pull low, CL-c64 pulls low, DT-device toggles
    //                                           DB-Device supplies bits, BH-burst handshake, CB-c64 supplies payload
    //                                           R-released
    BUS_IDLE = 0,       //   H   H    H   -  No active protocol. ATN falling begins command reception.
    ATN_ACTIVE_RECV,    //   L   HC   V   -  C64 owns and clocks the ATN command sequence.
    LISTEN_DATA_LOOP,   //   H   T    A   -  Device receives bytes and/or C64/listener uses DATA for timing and EOI.
    TURNAROUND_TO_TALK, //   H  DRL   CL  -  Device change from listener to talker
    TALK_DATA_LOOP,     //   H  DT    DB  -  Device sends normal serial IEC bytes
    BURST_READ_SECTOR,  //   H  BH    DB  -  1581 burst mode sends status and 256-byte sectors over SRQ
    BURST_WRITE_SECTOR, //   H  BH    CB  -  1581 burst mode receives 256-byte sectors over SRQ.
    BUS_ERROR_TIMEOUT   //   H  R     R   -  Timeout or protocol error; the implementation releases the bus and returns to BUS_IDLE
};

enum class IecTalkSubState : uint8_t {
    FETCH_NEXT_BYTE = 0, // Wait for data byte from channel/reactor buffer
    WAIT_FOR_RFD,        // CLK is HIGH; wait for C64 to release DATA (Ready-For-Data)
    EOI_HOLD,            // Final byte: keep CLK HIGH > 200us so C64 detects EOI
    EOI_WAIT_ACK_LOW,    // Wait for C64 to pull DATA low (~60us) to ACK EOI
    EOI_WAIT_ACK_HIGH,   // Wait for C64 to release DATA back high after EOI ACK
    BIT_SETUP,           // Pull CLK LOW, place next bit (0..7) on DATA line
    BIT_CLOCK_HIGH,      // Release CLK HIGH so C64 samples DATA bit
    BYTE_END_WAIT_ACK,   // Pull CLK LOW after bit 7 and release DATA
    BYTE_END_ACK_LOW     // Wait for C64 to pull DATA LOW (ACK)
};

// ============================================================================
// IEC generic device channel support
// ============================================================================

struct IecChannel {
    bool isOpen = false;
    bool isReadMode = false;
    uint16_t bufferLen = 0;
    uint16_t bufferPos = 0;
    char nameOrCmd[64] = {0}; // Holds filename (ch 0..14) or DOS command (ch 15)

    void reset() {
        isOpen = false;
        isReadMode = false;
        bufferLen = 0;
        bufferPos = 0;
        nameOrCmd[0] = '\0';
    }
};

enum class IecBurstReadSubState : uint8_t {
    WAIT_HOST_CLK_TOGGLE = 0, // Wait for C128 to toggle CLK line to request next byte
    TRANSFER_COMPLETE         // All status/sector bytes transmitted
};

enum class IecBurstWriteSubState : uint8_t {
    RECV_SECTOR_BYTE = 0,     // Toggle CLK and receive next byte (0..255) from C128
    FLUSH_SECTOR_TO_STORAGE,  // Commit 256-byte sector buffer via reactor/storage
    WAIT_STATUS_CLK_TOGGLE,   // Release CLK and wait for C128 to toggle CLK for status byte
    TRANSFER_COMPLETE         // All requested sectors written and acknowledged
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
    virtual void advanceNextSector(uint8_t& track, uint8_t& sector) = 0; // Get next sector for writing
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
    // Bracket background work only when the IEC state machine can safely hold the host off.
    bool tryBeginBackgroundWork();
    void endBackgroundWork();
    void holdHostForCommand();
    void releaseHostForCommand();

    // ISR Hooks (must reside in IRAM)
    static void IRAM_ATTR onAtnChangeISR();
    static void IRAM_ATTR onClkChangeISR();    
    static void IRAM_ATTR onResetFallingISR();
    
    // Tier 1: Non-blocking Reactor Poll
    void poll();    

    // Tier 2: Burst Mode Critical Section Primitives
    void IRAM_ATTR sendFastSerialByte(uint8_t data);
    bool IRAM_ATTR receiveFastSerialByte(uint8_t& outByte);

    const IecChannel& getChannel(uint8_t channel) const noexcept {
        static const IecChannel kEmptyChannel{};
        return (channel < 16) ? _channels[channel] : kEmptyChannel;
    }
    IecProtocolState getState() const noexcept { return _state; }

private:
    enum class ReceivePhase : uint8_t {
        Inactive,
        WaitReady,
        WaitReadyAck,
        WaitDataRising,
        WaitDataFalling
    };

    struct InterruptEvent {
        EventsPending type;
        uint32_t timestampUs;
        bool dataHigh;
        bool readyForData;
        bool responseDeferred;
    };

    static constexpr uint8_t INTERRUPT_QUEUE_SIZE = 64;

    // Device and context
    KernelReactor& _reactor;
    IecDeviceDelegate* _delegate = nullptr;
    uint8_t _deviceId;

    // Communication state 
    uint8_t _currentChannel;
    IecAtnCommand _atnSubCmd;
    boolean _isListener = false;
    boolean _isTalker = false;
    uint8_t _bitCount = 0;
    uint8_t _rxByte   = 0;
    boolean _isEoi    = false;
    boolean _waitingForBit0 = false;
    uint32_t _rfdTimestampUs = 0;
    uint32_t _stateActivityUs = 0;
    IecChannel _channels[16]{};
    static volatile InterruptEvent _interruptQueue[INTERRUPT_QUEUE_SIZE];
    static volatile uint8_t _interruptQueueHead;
    static volatile uint8_t _interruptQueueTail;
    static volatile bool _interruptQueueOverflow;
    static volatile ReceivePhase _isrReceivePhase;
    static volatile uint8_t _isrRxBitCount;
    static volatile bool _backgroundWorkActive;
    static volatile bool _commandHoldActive;
    IecProtocolState _state = IecProtocolState::BUS_ERROR_TIMEOUT;
    bool _queueOverflowError = false;
   
    // Tx substate
    IecTalkSubState _talkSubState = IecTalkSubState::FETCH_NEXT_BYTE;
    uint32_t _talkTimerUs         = 0;
    uint32_t _talkBytesAcknowledged = 0;
    uint8_t  _txByte              = 0;
    uint8_t  _txBitIndex          = 0;
    bool     _txIsLastByte        = false;

    // Burst Mode Transfer Context
    IecBurstReadSubState _burstReadSubState = IecBurstReadSubState::WAIT_HOST_CLK_TOGGLE;
    bool     _lastHostClkState = false;
    uint16_t _burstBytesSent   = 0;
    uint16_t _burstTotalBytes  = 0; // e.g., 1 (status) + 256 * sectorCount
    uint8_t _burstTrack        = 0;
    uint8_t _burstSector       = 0;
    uint8_t _burstSectorCount  = 0;
    IecBurstWriteSubState _burstWriteSubState = IecBurstWriteSubState::RECV_SECTOR_BYTE;
    bool     _driveClkHigh         = true;
    uint8_t  _burstSectorBuf[256]  = {0};
    uint16_t _burstByteIndex       = 0;
    uint8_t  _burstSectorsDone     = 0;
    uint8_t  _burstWriteStatus     = 0x00; // 0x00 = OK, >= 0x02 = DOS error code
    const uint8_t* _burstReadSectorPtr  = nullptr; // Points to current 256-byte sector in Drive1581
    uint8_t        _burstReadStatus     = 0x00;    // Status byte (0x00 = OK, >= 0x02 = DOS error)
    uint16_t       _burstSectorBytePos  = 0;       // 0 = status byte, 1..256 = sector payload bytes

    
    // Open-Collector Line Helpers (static + IRAM-safe via direct registers)
    static inline void IRAM_ATTR pullClkLow()    { GPOC = (1 << PIN_IEC_CLK);  GPES = (1 << PIN_IEC_CLK); }
    static inline void IRAM_ATTR releaseClk()    { GPEC = (1 << PIN_IEC_CLK); }
    static inline bool IRAM_ATTR readClk()       { return (GPI & (1 << PIN_IEC_CLK)) != 0; }

    static inline void IRAM_ATTR pullDataLow()   { GPOC = (1 << PIN_IEC_DATA); GPES = (1 << PIN_IEC_DATA); }
    static inline void IRAM_ATTR releaseData()   { GPEC = (1 << PIN_IEC_DATA); }
    static inline bool IRAM_ATTR readData()      { return (GPI & (1 << PIN_IEC_DATA)) != 0; }

    static inline void IRAM_ATTR pullSrqLow()    { GPOC = (1 << PIN_IEC_SRQ);  GPES = (1 << PIN_IEC_SRQ); }
    static inline void IRAM_ATTR releaseSrq()    { GPEC = (1 << PIN_IEC_SRQ); }
    static inline bool IRAM_ATTR readSrq()       { return (GPI & (1 << PIN_IEC_SRQ)) != 0; }

    static inline bool IRAM_ATTR readAtn()       { return (GPI & (1 << PIN_IEC_ATN)) != 0; }
    static inline bool IRAM_ATTR isBusClear()    { return (GPIP(PIN_IEC_ATN)  != 0)
                                            &&  (GPIP(PIN_IEC_CLK)  != 0)
                                            &&  (GPIP(PIN_IEC_DATA) != 0);}

    // State transition matrix
    static void IRAM_ATTR queueInterruptEvent(EventsPending type, bool dataHigh = false,
                                              bool readyForData = false, bool responseDeferred = false);
    bool takeNextInterruptEvent(InterruptEvent& event);
    bool takeInterruptQueueOverflow();
    void respondToDeferredReadyForData();
    void synchronizeReceivePhase();
    bool isBackgroundWorkSafe() const;
    void evaluateCurrentEvents(EventsPending currentEvent, uint32_t timestampUs, bool dataHigh,
                               bool readyForData, bool responseDeferred, IecProtocolState& pastState);
    void handleStateTransition(IecProtocolState pastState);

    // State transitions 
    void handleIllegalTransition(IecProtocolState fromState, IecProtocolState toState);
    void stateToActiveRecv();
    void stateToTalkLoop();
    void stateToBurstRead();
    void stateToBurstWrite();
    void stateToErrorTimeout();
    void stateToBusIdle();
    void stateToListenLoop();
    void stateToTurnaroundTalk();

    // Standard IEC Bit-Bang Byte Primitives
    bool clockInBit(bool dataHigh);
    void decodeAtnCommand();
    void closeChannel(uint8_t channel);
    EventsPending completeReceivedByte(); 
    EventsPending finalizeOpenOrCommand(uint8_t channel);
    inline void resetActivityTimer(uint32_t timestampUs = micros()) { _stateActivityUs = timestampUs; }
    bool hasTimedOut() const;
    bool hasTimedOut(uint32_t timestampUs) const;

    // Communicating methods
    bool serviceTalkByteTransfer();
    bool serviceBurstReadTransfer();
    bool serviceBurstWriteTransfer();
};

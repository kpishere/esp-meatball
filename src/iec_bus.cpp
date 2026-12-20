#include "iec_bus.h"
#include "debug_log.h"

struct IrqLock {
    uint32_t _savedPs;

    IrqLock() noexcept {
        // Atomically raise interrupt level to 15 (max mask) and save previous Processor State
        _savedPs = xt_rsil(15);
    }

    ~IrqLock() noexcept {
        // Restore the exact Processor State (and interrupt level) that existed before locking
        xt_wsr_ps(_savedPs);
    }

    // Prevent copying or moving so RAII scope lifetime stays strictly bound to the stack
    IrqLock(const IrqLock&) = delete;
    IrqLock& operator=(const IrqLock&) = delete;
};

volatile IecBus::InterruptEvent IecBus::_interruptQueue[IecBus::INTERRUPT_QUEUE_SIZE]{};
volatile uint8_t IecBus::_interruptQueueHead = 0;
volatile uint8_t IecBus::_interruptQueueTail = 0;
volatile bool IecBus::_interruptQueueOverflow = false;
volatile IecBus::ReceivePhase IecBus::_isrReceivePhase = IecBus::ReceivePhase::Inactive;
volatile uint8_t IecBus::_isrRxBitCount = 0;
volatile bool IecBus::_backgroundWorkActive = false;
volatile bool IecBus::_commandHoldActive = false;

IecBus::IecBus(KernelReactor& reactor, uint8_t deviceId)
    : _reactor(reactor), 
      _deviceId(deviceId) {}

void IecBus::begin(IecDeviceDelegate* delegate) {
    _delegate = delegate;
    {
        IrqLock lck;
        IecBus::_interruptQueueHead = 0;
        IecBus::_interruptQueueTail = 0;
        IecBus::_interruptQueueOverflow = false;
        IecBus::_isrReceivePhase = ReceivePhase::Inactive;
        IecBus::_isrRxBitCount = 0;
        IecBus::_backgroundWorkActive = false;
        IecBus::_commandHoldActive = false;
    }

    // 1. Ensure all open-collector pins are strictly released (Hi-Z input, output latch 0)
    pinMode(PIN_IEC_ATN, INPUT_PULLUP);
    pinMode(PIN_IEC_RESET, INPUT_PULLUP);
    pinMode(PIN_IEC_CLK, INPUT_PULLUP);
    pinMode(PIN_IEC_DATA, INPUT_PULLUP);
    pinMode(PIN_IEC_SRQ, INPUT_PULLUP);

    releaseClk();
    releaseData();
    releaseSrq();

    // Enter BUS_ERROR_TIMEOUT cleanly: releases lines, starts 10ms cooldown timer,
    // and lets poll() transition smoothly to BUS_IDLE once isBusClear() is true
    _state = IecProtocolState::BUS_ERROR_TIMEOUT;
    this->stateToErrorTimeout();

    // 2. Attach interrupts
    attachInterrupt(digitalPinToInterrupt(PIN_IEC_ATN), IecBus::onAtnChangeISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_IEC_CLK), IecBus::onClkChangeISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_IEC_RESET), IecBus::onResetFallingISR, FALLING);
}
    
void IecBus::setDeviceId(uint8_t deviceId) {
    if (deviceId >= 4 && deviceId <= 30) {
        _deviceId = deviceId;
    }
}

void IRAM_ATTR IecBus::queueInterruptEvent(EventsPending type, bool dataHigh,
                                           bool readyForData, bool responseDeferred) {
    uint8_t head = IecBus::_interruptQueueHead;
    uint8_t next = (head + 1) & (INTERRUPT_QUEUE_SIZE - 1);
    if (next == IecBus::_interruptQueueTail) {
        IecBus::_interruptQueueOverflow = true;
        return;
    }

    IecBus::_interruptQueue[head].type = type;
    IecBus::_interruptQueue[head].timestampUs = micros();
    IecBus::_interruptQueue[head].dataHigh = dataHigh;
    IecBus::_interruptQueue[head].readyForData = readyForData;
    IecBus::_interruptQueue[head].responseDeferred = responseDeferred;
    IecBus::_interruptQueueHead = next;
}

bool IecBus::takeNextInterruptEvent(InterruptEvent& event) {
    IrqLock lck;
    uint8_t tail = IecBus::_interruptQueueTail;
    if (tail == IecBus::_interruptQueueHead) {
        return false;
    }

    event.type = IecBus::_interruptQueue[tail].type;
    event.timestampUs = IecBus::_interruptQueue[tail].timestampUs;
    event.dataHigh = IecBus::_interruptQueue[tail].dataHigh;
    event.readyForData = IecBus::_interruptQueue[tail].readyForData;
    event.responseDeferred = IecBus::_interruptQueue[tail].responseDeferred;
    IecBus::_interruptQueueTail = (tail + 1) & (INTERRUPT_QUEUE_SIZE - 1);
    return true;
}

bool IecBus::takeInterruptQueueOverflow() {
    IrqLock lck;
    if (!IecBus::_interruptQueueOverflow) {
        return false;
    }

    IecBus::_interruptQueueOverflow = false;
    IecBus::_interruptQueueTail = IecBus::_interruptQueueHead;
    return true;
}

void IecBus::respondToDeferredReadyForData() {
    IrqLock lck;
    IecBus::_isrRxBitCount = 0;
    IecBus::_isrReceivePhase = ReceivePhase::WaitReadyAck;
    releaseData();
}

void IecBus::synchronizeReceivePhase() {
    IrqLock lck;
    if (IecBus::_interruptQueueHead != IecBus::_interruptQueueTail ||
        IecBus::_interruptQueueOverflow) {
        return;
    }

    switch (_state) {
        case IecProtocolState::ATN_ACTIVE_RECV:
        case IecProtocolState::LISTEN_DATA_LOOP:
            break;
        default:
            IecBus::_isrRxBitCount = 0;
            IecBus::_isrReceivePhase = ReceivePhase::Inactive;
            break;
    }
}

bool IecBus::isBackgroundWorkSafe() const {
    switch (_state) {
        case IecProtocolState::BUS_IDLE:
        case IecProtocolState::BUS_ERROR_TIMEOUT:
            return (IecBus::_isrReceivePhase == ReceivePhase::Inactive) ||
                   ((IecBus::_isrReceivePhase == ReceivePhase::WaitReady) && !readData());
        case IecProtocolState::ATN_ACTIVE_RECV:
            return IecBus::_commandHoldActive &&
                   (IecBus::_isrReceivePhase == ReceivePhase::WaitReady) && !readData();
        case IecProtocolState::LISTEN_DATA_LOOP:
            return (IecBus::_isrReceivePhase == ReceivePhase::WaitReady) && !readData();
        case IecProtocolState::TALK_DATA_LOOP:
            return _talkSubState == IecTalkSubState::FETCH_NEXT_BYTE;
        case IecProtocolState::BURST_READ_SECTOR:
            return _burstReadSubState == IecBurstReadSubState::WAIT_HOST_CLK_TOGGLE &&
                   _burstSectorBytePos == 0 && _burstReadSectorPtr == nullptr;
        case IecProtocolState::BURST_WRITE_SECTOR:
            return _burstWriteSubState == IecBurstWriteSubState::FLUSH_SECTOR_TO_STORAGE;
        default:
            return false;
    }
}

bool IecBus::tryBeginBackgroundWork() {
    IrqLock lck;
    if (IecBus::_backgroundWorkActive || !this->isBackgroundWorkSafe()) {
        return false;
    }

    IecBus::_backgroundWorkActive = true;
    return true;
}

void IecBus::endBackgroundWork() {
    IrqLock lck;
    IecBus::_backgroundWorkActive = false;
}

void IecBus::holdHostForCommand() {
    IrqLock lck;
    IecBus::_commandHoldActive = true;
    if (IecBus::_isrReceivePhase == ReceivePhase::WaitReady) {
        pullDataLow();
    }
}

void IecBus::releaseHostForCommand() {
    IrqLock lck;
    IecBus::_commandHoldActive = false;
    if (IecBus::_isrReceivePhase == ReceivePhase::WaitReady) {
        IecBus::_isrRxBitCount = 0;
        IecBus::_isrReceivePhase = ReceivePhase::WaitReadyAck;
        releaseData();
    }
}

void IRAM_ATTR IecBus::onAtnChangeISR() {
    if ( readAtn() ) {
        IecBus::queueInterruptEvent(EventsPending::AttnRising);
    } else {
        pullDataLow();
        IecBus::_isrRxBitCount = 0;
        IecBus::_isrReceivePhase = ReceivePhase::WaitReady;
        IecBus::queueInterruptEvent(EventsPending::AttnFalling);
    }
}

void IRAM_ATTR IecBus::onClkChangeISR() {
    if ( readClk() ) {
        if (IecBus::_isrReceivePhase == ReceivePhase::WaitReady) {
            bool responseDeferred = IecBus::_backgroundWorkActive || IecBus::_commandHoldActive;
            if (!responseDeferred) {
                releaseData();
                IecBus::_isrReceivePhase = ReceivePhase::WaitReadyAck;
            }
            IecBus::queueInterruptEvent(EventsPending::ClkRising, false, true, responseDeferred);
        } else if (IecBus::_isrReceivePhase == ReceivePhase::WaitDataRising) {
            bool dataHigh = readData();
            if (++IecBus::_isrRxBitCount >= 8) {
                pullDataLow();
                IecBus::_isrRxBitCount = 0;
                IecBus::_isrReceivePhase = ReceivePhase::WaitReady;
            } else {
                IecBus::_isrReceivePhase = ReceivePhase::WaitDataFalling;
            }
            IecBus::queueInterruptEvent(EventsPending::ClkRising, dataHigh);
        } else {
            IecBus::queueInterruptEvent(EventsPending::ClkRising, readData());
        }
    } else {
        if (IecBus::_isrReceivePhase == ReceivePhase::WaitReadyAck) {
            IecBus::_isrRxBitCount = 0;
            IecBus::_isrReceivePhase = ReceivePhase::WaitDataRising;
            IecBus::queueInterruptEvent(EventsPending::ClkFalling, false, true);
        } else {
            if (IecBus::_isrReceivePhase == ReceivePhase::WaitDataFalling) {
                IecBus::_isrReceivePhase = ReceivePhase::WaitDataRising;
            }
            IecBus::queueInterruptEvent(EventsPending::ClkFalling);
        }
    }
}

void IRAM_ATTR IecBus::onResetFallingISR() {
    IecBus::queueInterruptEvent(EventsPending::ResetFalling);
}

void IecBus::poll() {
    InterruptEvent event{};
    while (true) {
        if (this->takeInterruptQueueOverflow()) {
            _queueOverflowError = true;
            IecProtocolState pastState = _state;
            _state = IecProtocolState::BUS_ERROR_TIMEOUT;
            if (pastState == _state) {
                this->stateToErrorTimeout();
            } else {
                this->handleStateTransition(pastState);
            }
        }

        if (!this->takeNextInterruptEvent(event)) {
            break;
        }

        IecProtocolState pastState = _state;
        if (event.type == EventsPending::AttnFalling) {
            resetActivityTimer(event.timestampUs);
            _reactor.postEvent(EventType::IEC_ATN_ASSERTED, static_cast<uint8_t>(pastState), 0);
            _state = IecProtocolState::ATN_ACTIVE_RECV;

            if (pastState == IecProtocolState::ATN_ACTIVE_RECV) {
                this->stateToActiveRecv();
                continue;
            }
        } else if (event.type == EventsPending::ResetFalling) {
            resetActivityTimer(event.timestampUs);
            _reactor.postEvent(EventType::IEC_RESET_ASSERTED, static_cast<uint8_t>(pastState), 0);
            _isListener = false;
            _isTalker   = false;
            for (auto& ch : _channels) {
                ch.reset();
            }
            _state = IecProtocolState::BUS_IDLE;
            continue;
        } else {
            this->evaluateCurrentEvents(event.type, event.timestampUs, event.dataHigh,
                                        event.readyForData, event.responseDeferred, pastState);
        }

        if (pastState != _state) {
            this->handleStateTransition(pastState);
        }
        this->synchronizeReceivePhase();
    }

    IecProtocolState pastState = _state;
    this->evaluateCurrentEvents(EventsPending::None, micros(), false, false, false, pastState);
    if (pastState != _state) {
        this->handleStateTransition(pastState);
    }
    this->synchronizeReceivePhase();
}

void IecBus::evaluateCurrentEvents(EventsPending currentEvent, uint32_t timestampUs, bool dataHigh,
                                   bool readyForData, bool responseDeferred,
                                   IecProtocolState& pastState) {
    // 2. State-specific event evaluation
    switch (_state) {
        case IecProtocolState::BUS_IDLE:
            // Waiting for AttnFalling (handled in global check); ignore stray CLK edges
            break;

        case IecProtocolState::ATN_ACTIVE_RECV:
            // C64 is clocking ATN command bytes (LISTEN, TALK, UNLISTEN, UNTALK, SECOND)
            if (currentEvent == EventsPending::ClkFalling) {
                resetActivityTimer(timestampUs);
                if (readyForData) {
                    _bitCount = 0;
                    _rxByte = 0;
                    _waitingForBit0 = false;
                }
            }
            if (currentEvent == EventsPending::ClkRising) {
                resetActivityTimer(timestampUs);
                if (readyForData) {
                    if (IecBus::_commandHoldActive) {
                        _waitingForBit0 = false;
                    } else {
                        if (responseDeferred) {
                            this->respondToDeferredReadyForData();
                        }
                        _waitingForBit0 = true;
                        _rfdTimestampUs = responseDeferred ? micros() : timestampUs;
                        _isEoi = false;
                    }
                } else if (this->clockInBit(dataHigh)) {
                    this->decodeAtnCommand();
                }
            }
            if (currentEvent == EventsPending::AttnRising) {
                resetActivityTimer(timestampUs);
                pastState = IecProtocolState::ATN_ACTIVE_RECV;
                // Host released ATN; switch bus role based on decoded ATN command
                if (_isListener) {
                    _state = IecProtocolState::LISTEN_DATA_LOOP;
                } else if (_isTalker) {
                    _state = IecProtocolState::TURNAROUND_TO_TALK;
                } else {
                    // UNLISTEN, UNTALK, or addressed to another device ID
                    _state = IecProtocolState::BUS_IDLE;
                }
            }
            break;

        case IecProtocolState::LISTEN_DATA_LOOP:
            // Device is receiving normal serial data bytes from the C64
            // 1. Test for EOI while waiting for the host to acknowledge RFD
            if (_waitingForBit0 && !_isEoi &&
                static_cast<int32_t>(timestampUs - _rfdTimestampUs) >= 200) {
                _isEoi = true;

                // 2. Respond to talker: pulse DATA low for ~60us to acknowledge EOI
                pullDataLow();
                delayMicroseconds(60);
                releaseData();
            }
            if (currentEvent == EventsPending::ClkFalling) {
                resetActivityTimer(timestampUs);
                if (readyForData) {
                    _bitCount = 0;
                    _rxByte = 0;
                    _waitingForBit0 = false;
                }
            }
            if (currentEvent == EventsPending::ClkRising) {
                resetActivityTimer(timestampUs);
                if (readyForData) {
                    if (IecBus::_commandHoldActive) {
                        _waitingForBit0 = false;
                    } else {
                        if (responseDeferred) {
                            this->respondToDeferredReadyForData();
                        }
                        _waitingForBit0 = true;
                        _rfdTimestampUs = responseDeferred ? micros() : timestampUs;
                        _isEoi = false;
                    }
                } else if (this->clockInBit(dataHigh)) {
                    // 8 bits received: pull DATA low to ACK byte and push to buffer/reactor
                    EventsPending localEvent = this->completeReceivedByte();

                    // Check if a 1581 burst command (e.g., "U0") just completed on channel 15
                    if (localEvent == EventsPending::BurstRead) {
                        pastState = IecProtocolState::LISTEN_DATA_LOOP;
                        _state = IecProtocolState::BURST_READ_SECTOR;
                    } else if (localEvent == EventsPending::BurstWrite) {
                        pastState = IecProtocolState::LISTEN_DATA_LOOP;
                        _state = IecProtocolState::BURST_WRITE_SECTOR;
                    }
                }
            }
            if (IecBus::_commandHoldActive) {
                resetActivityTimer(timestampUs);
            } else if (this->hasTimedOut(timestampUs)) {
                pastState = IecProtocolState::LISTEN_DATA_LOOP;
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
            }
            break;

        case IecProtocolState::TURNAROUND_TO_TALK:
            // Wait for C64 to release CLK (ClkRising) and pull DATA low
            if (currentEvent == EventsPending::ClkRising) {
                resetActivityTimer(timestampUs);
                // Host relinquished CLK; device now pulls CLK low and releases DATA
                pastState = IecProtocolState::TURNAROUND_TO_TALK;
                _state = IecProtocolState::TALK_DATA_LOOP;
            } else if (this->hasTimedOut(timestampUs)) {
                pastState = IecProtocolState::TURNAROUND_TO_TALK;
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
            }
            break;

        case IecProtocolState::TALK_DATA_LOOP:
            // Device owns CLK and drives DATA bits; ISR events on CLK are not used here
            // Advance bit/byte transmission via microsecond non-blocking timer
            if (this->serviceTalkByteTransfer()) {
                // Last byte (EOI) acknowledged by host; return to idle
                _isTalker = false;
                pastState = IecProtocolState::TALK_DATA_LOOP;
                _state    = IecProtocolState::BUS_IDLE;
            } else if (this->hasTimedOut(timestampUs)) {
                pastState = IecProtocolState::TALK_DATA_LOOP;
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
            }
            break;

        case IecProtocolState::BURST_READ_SECTOR:
            // 1581 Fast Serial: Device toggles CLK and shifts 8 bits per byte via SRQ
            if (this->serviceBurstReadTransfer()) {
                pastState = IecProtocolState::BURST_READ_SECTOR;
                _state = IecProtocolState::BUS_IDLE;
            } else if (this->hasTimedOut(timestampUs)) {
                pastState = IecProtocolState::BURST_READ_SECTOR;
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
            }
            break;

        case IecProtocolState::BURST_WRITE_SECTOR:
            // 1581 Fast Serial: Host toggles CLK/SRQ to send 256-byte sector payload
            // Drive controls CLK handshake for the 256 payload bytes, then polls CLK for status
            if (this->serviceBurstWriteTransfer()) {
                pastState = IecProtocolState::BURST_WRITE_SECTOR;
                _state = IecProtocolState::BUS_IDLE;
            } else if ( _state == IecProtocolState::BUS_ERROR_TIMEOUT // serviceBurstWriteTransfer() can set timeout
                || this->hasTimedOut(timestampUs)
            ) {
                pastState = IecProtocolState::BURST_WRITE_SECTOR;
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
            }
            break;

        case IecProtocolState::BUS_ERROR_TIMEOUT:
            // Hold error state briefly or recover immediately once lines are clear
            if (this->hasTimedOut(timestampUs) && this->isBusClear()) {
                _state = IecProtocolState::BUS_IDLE;
            }
            break;
    }
}

void IecBus::handleStateTransition(IecProtocolState pastState) {
    if (pastState == _state) {
        return; // Ignore self-transitions unless re-entry logic is required
    }
    // Restart counter for activity timeout
    resetActivityTimer();

    switch (pastState) {
        case IecProtocolState::BUS_IDLE:
            switch (_state) {
                case IecProtocolState::ATN_ACTIVE_RECV:
                    this->stateToActiveRecv(); // Pull DATA low to acknowledge ATN
                    break;
                case IecProtocolState::BUS_ERROR_TIMEOUT:
                    this->stateToErrorTimeout();
                    break;
                case IecProtocolState::BUS_IDLE: // Case happens on startup
                    // UNLISTEN, UNTALK, or command addressed to a different device ID
                    this->stateToBusIdle();
                    break;
                default:
                    // Invalid transition from IDLE (e.g., jumping straight to TALK)
                    this->handleIllegalTransition(pastState, _state);
                    break;
            }
            break;

        case IecProtocolState::ATN_ACTIVE_RECV:
            // After ATN releases (goes HIGH), transition depends on the command received
            switch (_state) {
                case IecProtocolState::BUS_IDLE:
                    // UNLISTEN, UNTALK, or command addressed to a different device ID
                    this->stateToBusIdle();
                    break;
                case IecProtocolState::LISTEN_DATA_LOOP:
                    // Addressed as LISTEN (0x20 + dev) / SECOND (0x60 + sa)
                    this->stateToListenLoop();
                    break;
                case IecProtocolState::TURNAROUND_TO_TALK:
                    // Addressed as TALK (0x40 + dev) / SECOND (0x60 + sa)
                    this->stateToTurnaroundTalk();
                    break;
                case IecProtocolState::BURST_READ_SECTOR:
                    // 1581 Burst Read command (U0) received via command channel
                    this->stateToBurstRead();
                    break;
                case IecProtocolState::BURST_WRITE_SECTOR:
                    // 1581 Burst Write command (U0) received via command channel
                    this->stateToBurstWrite();
                    break;
                case IecProtocolState::BUS_ERROR_TIMEOUT:
                    this->stateToErrorTimeout();
                    break;
                default:
                    this->handleIllegalTransition(pastState, _state);
                    break;
            }
            break;

        case IecProtocolState::LISTEN_DATA_LOOP:
            switch (_state) {
                case IecProtocolState::ATN_ACTIVE_RECV:
                    // Host pulled ATN low (usually to send UNLISTEN 0x3F)
                    this->stateToActiveRecv();
                    break;
                case IecProtocolState::BUS_IDLE:
                    // Host released bus or transfer completed cleanly
                    this->stateToBusIdle();
                    break;
                case IecProtocolState::BUS_ERROR_TIMEOUT:
                    this->stateToErrorTimeout();
                    break;
                default:
                    this->handleIllegalTransition(pastState, _state);
                    break;
            }
            break;

        case IecProtocolState::TURNAROUND_TO_TALK:
            // Host releases CLK and pulls DATA low; device releases DATA and pulls CLK low
            switch (_state) {
                case IecProtocolState::TALK_DATA_LOOP:
                    // Turnaround handshake complete; device now owns CLK
                    this->stateToTalkLoop();
                    break;
                case IecProtocolState::ATN_ACTIVE_RECV:
                    // Host aborted turnaround with ATN
                    this->stateToActiveRecv();
                    break;
                case IecProtocolState::BUS_ERROR_TIMEOUT:
                    this->stateToErrorTimeout();
                    break;
                default:
                    this->handleIllegalTransition(pastState, _state);
                    break;
            }
            break;

        case IecProtocolState::TALK_DATA_LOOP:
            switch (_state) {
                case IecProtocolState::ATN_ACTIVE_RECV:
                    // Host pulled ATN low (usually to send UNTALK 0x5F)
                    this->stateToActiveRecv();
                    break;
                case IecProtocolState::BUS_IDLE:
                    // EOI acknowledged and talk session ended
                    this->stateToBusIdle();
                    break;
                case IecProtocolState::BUS_ERROR_TIMEOUT:
                    this->stateToErrorTimeout();
                    break;
                default:
                    this->handleIllegalTransition(pastState, _state);
                    break;
            }
            break;

        case IecProtocolState::BURST_READ_SECTOR:
            switch (_state) {
                case IecProtocolState::ATN_ACTIVE_RECV:
                    // Host asserted ATN to abort or issue next command
                    this->stateToActiveRecv();
                    break;
                case IecProtocolState::BUS_IDLE:
                    // All requested burst sectors sent; release lines
                    this->stateToBusIdle();
                    break;
                case IecProtocolState::BUS_ERROR_TIMEOUT:
                    this->stateToErrorTimeout();
                    break;
                default:
                    this->handleIllegalTransition(pastState, _state);
                    break;
            }
            break;

        case IecProtocolState::BURST_WRITE_SECTOR:
            switch (_state) {
                case IecProtocolState::ATN_ACTIVE_RECV:
                    this->stateToActiveRecv();
                    break;
                case IecProtocolState::BUS_IDLE:
                    // Burst sector payload received and status sent
                    this->stateToBusIdle();
                    break;
                case IecProtocolState::BUS_ERROR_TIMEOUT:
                    this->stateToErrorTimeout();
                    break;
                default:
                    this->handleIllegalTransition(pastState, _state);
                    break;
            }
            break;

        case IecProtocolState::BUS_ERROR_TIMEOUT:
            switch (_state) {
                case IecProtocolState::BUS_IDLE:
                    // Lines released (CLK/DATA/SRQ high) and error cleared
                    this->stateToBusIdle();
                    break;
                case IecProtocolState::ATN_ACTIVE_RECV:
                    // Host immediately initiated a new ATN command after timeout
                    this->stateToActiveRecv();
                    break;
                default:
                    this->handleIllegalTransition(pastState, _state);
                    break;
            }
            break;
    }        
}

void IecBus::stateToActiveRecv() {
    _isListener = false;
    _isTalker = false;
    releaseClk();
    releaseSrq();
    pullDataLow(); // Pull DATA low so the C64 knows a device is listening
    // Reset ATN bit/byte shift registers and timeout timers here
}

void IecBus::stateToBurstRead() {
    // 1. Release all open-collector lines (HIGH) so the C128 controls CLK for handshaking
    //    and SRQ/DATA are ready for fast serial shifting
    releaseClk();
    releaseData();
    releaseSrq();

    // 2. Capture the initial state of CLK so serviceBurstReadTransfer() detects
    //    the very first toggle (HIGH->LOW or LOW->HIGH) from the C128
    _lastHostClkState = readClk();

    // 3. Reset burst read sub-state and byte counters
    //    Each sector in 1581 burst read consists of 1 status byte + 256 data bytes = 257 bytes
    _burstReadSubState = IecBurstReadSubState::WAIT_HOST_CLK_TOGGLE;
    _burstBytesSent    = 0;
    _burstTotalBytes   = static_cast<uint16_t>(_burstSectorCount) * 257;

    _burstReadSectorPtr  = nullptr; // Points to current 256-byte sector in Drive1581
    _burstReadStatus     = 0x00;    // Status byte (0x00 = OK, >= 0x02 = DOS error)
    _burstSectorBytePos  = 0;       // 0 = status byte, 1..256 = sector payload bytes

    // 4. Refresh the state timeout clock and notify the reactor/storage layer
    this->resetActivityTimer();
    _reactor.postEvent(EventType::IEC_BURST_READ_STARTED, _burstTrack, _burstSector);
}

void IecBus::stateToBurstWrite() {
    // 1. Release all open-collector lines (HIGH) before starting the burst write handshake
    releaseClk();
    releaseData();
    releaseSrq();

    // 2. Capture the physical CLK line state so the first toggle in RECV_SECTOR_BYTE
    //    is guaranteed to produce an actual edge (HIGH -> LOW)
    _driveClkHigh = readClk();

    // 3. Reset burst write sub-state, sector buffer index, and status flags
    _burstWriteSubState = IecBurstWriteSubState::RECV_SECTOR_BYTE;
    _burstByteIndex     = 0;
    _burstSectorsDone   = 0;
    _burstWriteStatus   = 0x00; // Default to 0x00 (OK)

    // 4. Refresh the timeout timer and notify your reactor/storage layer
    this->resetActivityTimer();
    _reactor.postEvent(EventType::IEC_BURST_WRITE_STARTED, _burstTrack, _burstSector);
}

void IecBus::stateToErrorTimeout() {
    uint32_t errorDetail = _isTalker
        ? static_cast<uint8_t>(static_cast<uint8_t>(_talkSubState) + 1)
        : 0;
    if (_isTalker) {
        debugLogPrintf("[IEC TALK TIMEOUT] ch=%u acked=%lu substate=%u byte=%02X bit=%u eoi=%u",
                       static_cast<unsigned>(_currentChannel),
                       static_cast<unsigned long>(_talkBytesAcknowledged),
                       static_cast<unsigned>(_talkSubState),
                       static_cast<unsigned>(_txByte),
                       static_cast<unsigned>(_txBitIndex),
                       static_cast<unsigned>(_txIsLastByte));
    }
    if (_queueOverflowError) {
        errorDetail |= 0x100; // High byte distinguishes interrupt-queue overflow.
    }

    // 1. Release all open-collector lines immediately so the C64/C128 bus is never held down
    releaseClk();
    releaseData();
    releaseSrq();

    // 2. Close the active channel so an aborted DOS read/write cannot block later opens
    if (_currentChannel < 16 && _channels[_currentChannel].isOpen) {
        closeChannel(_currentChannel);
    }

    // 3. Clear active bus role and pending transfer flags
    _isListener        = false;
    _isTalker          = false;

    // 4. Reset bit/byte shift registers and sub-state machines to clean defaults
    _bitCount           = 0;
    _rxByte             = 0;
    _waitingForBit0     = false;
    _isEoi              = false;
    _talkSubState       = IecTalkSubState::FETCH_NEXT_BYTE;
    _burstReadSubState  = IecBurstReadSubState::WAIT_HOST_CLK_TOGGLE;
    _burstWriteSubState = IecBurstWriteSubState::RECV_SECTOR_BYTE;

    // 5. Start the 10ms BUS_ERROR_TIMEOUT cooldown timer before returning to BUS_IDLE
    this->resetActivityTimer();

    // 6. Notify the reactor/UI/logging layer that an IEC timeout or reset occurred
    _reactor.postEvent(EventType::IEC_BUS_ERROR, _currentChannel, errorDetail);
    _queueOverflowError = false;
}

void IecBus::stateToBusIdle() {
    // 1. Release all open-collector bus lines so they float HIGH via pull-ups
    releaseClk();
    releaseData();
    releaseSrq();

    // 2. Clear active bus ownership and transient bit/transfer state
    _isListener        = false;
    _isTalker          = false;
    _waitingForBit0    = false;
    _isEoi             = false;
    _bitCount          = 0;
    _rxByte            = 0;

    // 3. Reset sub-state machines so the next session always starts cleanly
    _talkSubState       = IecTalkSubState::FETCH_NEXT_BYTE;
    _burstReadSubState  = IecBurstReadSubState::WAIT_HOST_CLK_TOGGLE;
    _burstWriteSubState = IecBurstWriteSubState::RECV_SECTOR_BYTE;

    // 4. Refresh activity timestamp and notify reactor that the bus is idle
    this->resetActivityTimer();
    _reactor.postEvent(EventType::IEC_BUS_IDLE, 0, 0);
}

void IecBus::stateToListenLoop() {
    // 1. Release CLK and SRQ so the C64/C128 host owns the clock line
    //    Keep DATA pulled LOW until the host releases CLK to request data
    releaseClk();
    releaseSrq();
    pullDataLow();

    // 2. Reset bit/byte reception flags so the first byte starts clean
    _bitCount       = 0;
    _rxByte         = 0;
    _isEoi          = false;
    _waitingForBit0 = false;

    // 3. Refresh timeout clock and notify reactor that listen data reception has started
    this->resetActivityTimer();
    _reactor.postEvent(EventType::IEC_LISTEN_STARTED, _currentChannel, 0);
}

void IecBus::stateToTurnaroundTalk() {
    // 1. Release all open-collector lines so we don't interfere while the C64
    //    transitions CLK from LOW -> HIGH and pulls DATA LOW
    releaseClk();
    releaseData();
    releaseSrq();

    // 2. Reset bit/byte state and start the 20ms turnaround timeout clock
    _bitCount       = 0;
    _rxByte         = 0;
    _isEoi          = false;
    _waitingForBit0 = false;

    this->resetActivityTimer();
}

void IecBus::handleIllegalTransition(IecProtocolState fromState, IecProtocolState toState) {
    // 1. Immediately release all lines to prevent bus contention or lockup
    releaseClk();
    releaseData();
    releaseSrq();

    // 2. Pack both state enums into the reactor event payload for debugging
    uint8_t pastVal = static_cast<uint8_t>(fromState);
    uint8_t nextVal = static_cast<uint8_t>(toState);
    _reactor.postEvent(EventType::IEC_ILLEGAL_TRANSITION, pastVal, nextVal);

    // 3. Force the state machine into BUS_ERROR_TIMEOUT and run its cleanup
    _state = IecProtocolState::BUS_ERROR_TIMEOUT;
    this->stateToErrorTimeout();
}

bool IecBus::clockInBit(bool dataHigh) {
    // Shift the bit into the accumulator (Commodore IEC is LSB-first)
    _rxByte |= (static_cast<uint8_t>(dataHigh) << _bitCount);
    _bitCount++;

    // 3. Check if a complete 8-bit byte has arrived
    if (_bitCount >= 8) {
        // Immediately acknowledge the received byte by pulling DATA low
        pullDataLow();
        return true;
    }

    return false;
}

void IecBus::decodeAtnCommand() {
    uint8_t cmd = _rxByte;

    if (cmd == IecAtnCommand::UNLISTEN) {
        // UNLISTEN (1-byte command)
        if (_isListener && _currentChannel < 16) {
            IecChannel& ch = _channels[_currentChannel];
            // Fallback for fast-loaders or PRINT#15 routines that omit EOI before UNLISTEN
            if ((_atnSubCmd == IecAtnCommand::OPEN_BASE && !ch.isOpen && ch.bufferLen > 0) ||
                (_currentChannel == 15 && ch.bufferLen > 0)) {
                ch.isOpen = true;
                this->finalizeOpenOrCommand(_currentChannel);
            }
        }
        _isListener = false;
    } else if (cmd == IecAtnCommand::UNTALK) {
        // UNTALK (1-byte command)
        _isTalker = false;
    } else if ((cmd & IecAtnCommand::CLOSE_BASE) == IecAtnCommand::LISTEN_BASE) {
        // LISTEN (0x20..0x3E): check if lower 5 bits match our device ID (e.g., 8)
        uint8_t targetDev = cmd & 0x1F;
        _isListener = (targetDev == _deviceId);
        if (_isListener) {
            _isTalker = false; // A device cannot listen and talk simultaneously
        }
    } else if ((cmd & IecAtnCommand::CLOSE_BASE) == IecAtnCommand::TALK_BASE) {
        // TALK (0x40..0x5E): check if lower 5 bits match our device ID
        uint8_t targetDev = cmd & 0x1F;
        _isTalker = (targetDev == _deviceId);
        if (_isTalker) {
            _isListener = false;
        }
    } else if ((cmd & IecAtnCommand::OPEN_BASE) == IecAtnCommand::DATA_BASE && (_isListener || _isTalker)) {
        // SECOND / DATA (0x60..0x6F)
        _atnSubCmd = IecAtnCommand::DATA_BASE;
        _currentChannel = cmd & 0x0F;
        if (_currentChannel == 15) {
            _channels[15].bufferLen    = 0;
            _channels[15].nameOrCmd[0] = '\0';
        }
    } else if ((cmd & IecAtnCommand::OPEN_BASE) == IecAtnCommand::OPEN_BASE && (_isListener || _isTalker)) {
        // OPEN (0xF0..0xFF)
        _atnSubCmd = IecAtnCommand::OPEN_BASE;
        _currentChannel = cmd & 0x0F;
        if (_currentChannel < 15 && _channels[_currentChannel].isOpen) {
            closeChannel(_currentChannel);
        } else {
            _channels[_currentChannel].reset();
        }
    } else if ((cmd & IecAtnCommand::OPEN_BASE) == IecAtnCommand::CLOSE_BASE && (_isListener || _isTalker)) {
        // CLOSE (0xE0..0xEF)
        _atnSubCmd = IecAtnCommand::CLOSE_BASE;
        _currentChannel = cmd & 0x0F;
        this->closeChannel(_currentChannel);
        _isListener = false; // Remain idle when ATN rises
    }
}

void IecBus::closeChannel(uint8_t channel) {
    if (channel >= 16) {
        return; // IEC secondary addresses are strictly 4-bit (0..15)
    }
        
    if (channel == 15) {
        // Special case: Closing channel 15 (command/status channel)
        // In Commodore DOS, CLOSE 15 closes ALL open files on the drive (0..14)
        for (uint8_t ch = 0; ch < 15; ++ch) {
            if (_channels[ch].isOpen) {
                _channels[ch].reset();
                if (_delegate) {
                    _delegate->onIecClose(ch);
                }
                _reactor.postEvent(EventType::IEC_CHANNEL_CLOSED, ch, 0);
            }
        }
        _channels[channel].reset();
        if (_delegate) {
            _delegate->onIecClose(channel);
        }
        _reactor.postEvent(EventType::IEC_CHANNEL_CLOSED, channel, 0);
        return;
    }

    // Standard data channel (0 = LOAD, 1 = SAVE, 2..14 = general sequential/relative files)
    if (_channels[channel].isOpen) {
        _channels[channel].reset();
        if (_delegate) {
            _delegate->onIecClose(channel);
        }
        _reactor.postEvent(EventType::IEC_CHANNEL_CLOSED, channel, 0);
    }
}

EventsPending IecBus::completeReceivedByte() {
    EventsPending pendingEventType = EventsPending::None;
    if (_currentChannel >= 16) {
        return pendingEventType;
    }

    IecChannel& ch = _channels[_currentChannel];

    // Helper lambda: true if channel 15 is currently receiving binary parameters after "U0"
    auto isBinaryBurstPayload = [&]() -> bool {
        return (_currentChannel == 15) &&
               (ch.bufferLen >= 2) &&
               (ch.nameOrCmd[0] == 'U') &&
               (ch.nameOrCmd[1] == '0');
    };

    // Case 1: OPEN subcommand (0xF0) — bytes arriving are the filename or DOS command string
    if (_atnSubCmd == IecAtnCommand::OPEN_BASE) {
        if (ch.bufferLen < sizeof(ch.nameOrCmd) - 1) {
            // Strip trailing CR (0x0D) on channel 15 text commands, but preserve 0x0D
            // if it is a binary Track 13 / Sector 13 / Count 13 byte in a "U0" burst command
            bool stripCr = (_currentChannel == 15) && (_rxByte == 0x0D) && !isBinaryBurstPayload();
            if (!stripCr) {
                ch.nameOrCmd[ch.bufferLen++] = static_cast<char>(_rxByte);
                ch.nameOrCmd[ch.bufferLen]   = '\0';
            }
        }

        // When EOI arrives (or UNLISTEN follows), the filename/command string is complete
        if (_isEoi) {
            ch.isOpen = true;
            pendingEventType = this->finalizeOpenOrCommand(_currentChannel);
        }
        return pendingEventType;
    }

    // Case 2: Channel 15 direct command without OPEN (e.g., PRINT#15,"I0" or PRINT#15,"U0...")
    if (_currentChannel == 15) {
        if (ch.bufferLen < sizeof(ch.nameOrCmd) - 1) {
            bool stripCr = (_rxByte == 0x0D) && !isBinaryBurstPayload();
            if (!stripCr) {
                ch.nameOrCmd[ch.bufferLen++] = static_cast<char>(_rxByte);
                ch.nameOrCmd[ch.bufferLen]   = '\0';
            }
        }
        if (_isEoi) {
            pendingEventType = this->finalizeOpenOrCommand(15);
        }
        return pendingEventType;
    }

    // Case 3: Normal data byte for an open file (SAVE or PRINT# on channels 0..14)
    if (_delegate) {
        _delegate->onIecWriteByte(_currentChannel, _rxByte, _isEoi);
    }

    uint16_t payload = static_cast<uint16_t>(_rxByte) | (_isEoi ? 0x0100 : 0x0000);
    _reactor.postEvent(EventType::IEC_BYTE_RECEIVED, _currentChannel, payload);
    return pendingEventType;
}

EventsPending IecBus::finalizeOpenOrCommand(uint8_t channel) {
    EventsPending pendingEventType = EventsPending::None;
    if (channel >= 16) {
        return pendingEventType;
    }

    IecChannel& ch = _channels[channel];

    // 1. Check for 1581 Burst Utility command ("U0" followed by control byte) on channel 15
    if (channel == 15 && ch.bufferLen >= 3 && ch.nameOrCmd[0] == 'U' && ch.nameOrCmd[1] == '0') {
        uint8_t burstCmd = static_cast<uint8_t>(ch.nameOrCmd[2]);

        // Set track/sector/count from 6-byte sector commands, or safe defaults for 3-byte commands
        if (ch.bufferLen >= 6) {
            _burstTrack       = static_cast<uint8_t>(ch.nameOrCmd[3]);
            _burstSector      = static_cast<uint8_t>(ch.nameOrCmd[4]);
            _burstSectorCount = static_cast<uint8_t>(ch.nameOrCmd[5]);
            if (_burstSectorCount == 0) {
                _burstSectorCount = 1;
            }
        } else {
            // 3-byte U0 command (e.g., Inquire/Status): single-packet defaults
            _burstTrack       = 1;
            _burstSector      = 0;
            _burstSectorCount = 1;
        }

        // Bit 0 of burstCmd determines direction in 1581 burst protocol (0 = Read, 1 = Write)
        if ((burstCmd & 0x01) == 0) {
            if (_delegate && _delegate->onBurstPrepareRead(_burstTrack, _burstSector, _burstSectorCount)) {
                pendingEventType  = EventsPending::BurstRead;
            }
        } else {
            pendingEventType   = EventsPending::BurstWrite;
        }

        ch.bufferLen    = 0; // Reset command buffer for next DOS command
        ch.nameOrCmd[0] = '\0';
        return pendingEventType;
    }

    // 2. Notify delegate first so Drive1581::onIecOpen() can read ch.nameOrCmd
    if (_delegate) {
        _delegate->onIecOpen(channel);
    }

    // 3. Post reactor event for logging/UI/async hooks
    _reactor.postEvent(
        (channel == 15) ? EventType::IEC_CMD_RECEIVED : EventType::IEC_FILE_OPEN,
        channel,
        0
    );

    // 4. Clear channel 15 command buffer after delegate has parsed it
    if (channel == 15) {
        ch.bufferLen    = 0;
        ch.nameOrCmd[0] = '\0';
    }

    return pendingEventType;
}

bool IecBus::hasTimedOut() const {
    return this->hasTimedOut(micros());
}

bool IecBus::hasTimedOut(uint32_t timestampUs) const {
    uint32_t timeoutUs = 0;

    switch (_state) {
        case IecProtocolState::BUS_IDLE:
            return false; // Never times out while idle

        case IecProtocolState::ATN_ACTIVE_RECV:
            timeoutUs = 50000;      // 50 ms
            break;

        case IecProtocolState::LISTEN_DATA_LOOP:
        case IecProtocolState::TALK_DATA_LOOP:
            timeoutUs = 2000000;    // 2 seconds (accommodates slow BASIC loops)
            break;

        case IecProtocolState::TURNAROUND_TO_TALK:
            timeoutUs = 20000;      // 20 ms
            break;

        case IecProtocolState::BURST_READ_SECTOR:
        case IecProtocolState::BURST_WRITE_SECTOR:
            timeoutUs = 100000;     // 100 ms
            break;

        case IecProtocolState::BUS_ERROR_TIMEOUT:
            timeoutUs = 10000;      // 10 ms recovery cooldown
            break;
    }

    return static_cast<int32_t>(timestampUs - _stateActivityUs) >=
           static_cast<int32_t>(timeoutUs);
}

// ============================================================================
// Transmit state
// ============================================================================

bool IecBus::serviceTalkByteTransfer() {
    uint32_t now = micros();
    bool dataIsHigh = readData();

    switch (_talkSubState) {
        case IecTalkSubState::FETCH_NEXT_BYTE: {
            // 1. Enforce the 80us Talk-Attention Turnaround hold before byte 0
            if ((now - _talkTimerUs) < 80) {
                return false;
            }

            // 2. Ask Drive1581 delegate for the next byte
            IecReadResult readResult = _delegate->onIecReadByte(_currentChannel, _txByte, _txIsLastByte);

            if (readResult == IecReadResult::WAIT_ASYNC) {
                // Hold DATA low while async storage work is pending so the C64 waits.
                pullClkLow();
                pullDataLow();
                this->resetActivityTimer();
                return false;
            }

            if (readResult == IecReadResult::END_OR_ERROR) {
                // File not found or empty stream: release CLK/DATA immediately so the C64
                // detects a timeout/abort (?FILE NOT FOUND ERROR) and transition to BUS_IDLE
                releaseClk();
                releaseData();
                _isTalker = false;
                return true;
            }

            // BYTE_READY: release CLK high to signal "Ready-to-Send"
            _txBitIndex = 0;
            releaseData();
            releaseClk();
            _talkSubState = IecTalkSubState::WAIT_FOR_RFD;
            this->resetActivityTimer();
            break;
        }
        case IecTalkSubState::WAIT_FOR_RFD: {
            // Wait until C64 releases DATA (HIGH = Ready-For-Data)
            if (dataIsHigh) {
                _talkTimerUs = now;
                if (_txIsLastByte) {
                    // Must hold CLK high >= 200us to signal EOI to the C64
                    _talkSubState = IecTalkSubState::EOI_HOLD;
                } else {
                    // Normal byte: start clocking bit 0 immediately
                    _talkSubState = IecTalkSubState::BIT_SETUP;
                }
                this->resetActivityTimer();
            }
            break;
        }
        case IecTalkSubState::EOI_HOLD: {
            // Hold CLK high for 250us (>200us threshold) so C64 recognizes EOI
            if ((now - _talkTimerUs) >= 250) {
                _talkSubState = IecTalkSubState::EOI_WAIT_ACK_LOW;
            }
            break;
        }
        case IecTalkSubState::EOI_WAIT_ACK_LOW: {
            // C64 acknowledges EOI by pulling DATA low
            if (!dataIsHigh) {
                _talkSubState = IecTalkSubState::EOI_WAIT_ACK_HIGH;
                this->resetActivityTimer();
            }
            break;
        }
        case IecTalkSubState::EOI_WAIT_ACK_HIGH: {
            // C64 finishes EOI ACK by releasing DATA back high
            if (dataIsHigh) {
                _talkSubState = IecTalkSubState::BIT_SETUP;
                this->resetActivityTimer();
            }
            break;
        }
        case IecTalkSubState::BIT_SETUP: {
            // For bits 1..7, ensure CLK stayed HIGH for a full 60us on the previous bit
            // before pulling CLK low again
            if (_txBitIndex > 0 && (now - _talkTimerUs) < 60) {
                return false;
            }

            // Pull CLK low and set DATA to the current bit (LSB first)
            pullClkLow();
            if ((_txByte >> _txBitIndex) & 0x01) {
                releaseData(); // Bit = 1 -> DATA HIGH
            } else {
                pullDataLow(); // Bit = 0 -> DATA LOW
            }
            _talkTimerUs  = now;
            _talkSubState = IecTalkSubState::BIT_CLOCK_HIGH;
            break;
        }
        case IecTalkSubState::BIT_CLOCK_HIGH: {
            // Hold bit setup for ~60us, then release CLK high so C64 samples DATA
            if ((now - _talkTimerUs) >= 60) {
                releaseClk();
                _talkTimerUs = now;
                _txBitIndex++;

                if (_txBitIndex < 8) {
                    // Wait ~60us with CLK high before setting up the next bit
                    // (Handled by checking elapsed time on next entry to BIT_SETUP)
                    _talkSubState = IecTalkSubState::BIT_SETUP;
                } else {
                    // All 8 bits clocked; wait ~60us before ending byte handshake
                    _talkSubState = IecTalkSubState::BYTE_END_WAIT_ACK;
                }
            }
            break;
        }
        case IecTalkSubState::BYTE_END_WAIT_ACK: {
            // After ~60us hold on bit 7, pull CLK low and release DATA
            if ((now - _talkTimerUs) >= 60) {
                pullClkLow();
                releaseData();
                _talkSubState = IecTalkSubState::BYTE_END_ACK_LOW;
            }
            break;
        }
        case IecTalkSubState::BYTE_END_ACK_LOW: {
            // Sample DATA only after the device has released its final data bit.
            if (!dataIsHigh) {
                this->resetActivityTimer();
                ++_talkBytesAcknowledged;
                if (_txIsLastByte) {
                    // EOI byte acknowledged: talk transfer complete
                    releaseClk();
                    _talkSubState = IecTalkSubState::FETCH_NEXT_BYTE;
                    return true;
                }
                // Prepare next byte in stream
                _talkTimerUs  = now;
                _talkSubState = IecTalkSubState::FETCH_NEXT_BYTE;
            }
            break;
        }
    }

    return false; // Transfer still in progress
}

void IecBus::stateToTalkLoop() {
    // 1. Complete the IEC Talk-Attention Turnaround handshake:
    //    Device claims CLK (LOW) and relinquishes DATA (HIGH)
    pullClkLow();
    releaseData();

    // 2. Reset talker sub-state machine and bit counters
    _talkSubState = IecTalkSubState::FETCH_NEXT_BYTE;
    _txByte       = 0;
    _txBitIndex   = 0;
    _txIsLastByte = false;
    _talkBytesAcknowledged = 0;

    // 3. Enforce the Commodore IEC minimum Talk-Attention Turnaround delay (~80us)
    //    so the C64 sees CLK low before FETCH_NEXT_BYTE releases CLK for byte 0
    _talkTimerUs = micros();
    this->resetActivityTimer();

    // 4. Optional: Notify reactor that the drive is now actively talking on _secondaryAddr
    _reactor.postEvent(EventType::IEC_TALK_STARTED, _currentChannel, 0);
}

// ============================================================================
// 1581 Burst Mode Entry Points
// ============================================================================

bool IecBus::serviceBurstReadTransfer() {
    bool currentClkHigh = readClk();

    switch (_burstReadSubState) {
        case IecBurstReadSubState::WAIT_HOST_CLK_TOGGLE: {
            // Wait for C128 to toggle CLK to request the next byte
            if (currentClkHigh != _lastHostClkState) {
                // 1. At the start of each 257-byte sector frame, ask Drive1581 for the next sector
                if (_burstSectorBytePos == 0) {
                    _burstReadSectorPtr = _delegate->onBurstFetchNextSector(_burstReadStatus);

                    // If async NFS read is still in flight, do NOT consume the CLK toggle yet;
                    // yield and retry on the next poll()
                    if (_burstReadSectorPtr == nullptr && _burstReadStatus < 0x02) {
                        return false;
                    }
                }

                // 2. Consume the host's CLK toggle and refresh the timeout clock
                _lastHostClkState = currentClkHigh;
                this->resetActivityTimer();

                // 3. Select byte 0 (status byte) or bytes 1..256 (sector payload)
                uint8_t byteToSend = 0;
                if (_burstSectorBytePos == 0) {
                    byteToSend = _burstReadStatus;
                } else {
                    byteToSend = _burstReadSectorPtr[_burstSectorBytePos - 1];
                }

                // 4. Shift the byte MSB-first via DATA + SRQ pulses (~24us)
                this->sendFastSerialByte(byteToSend);
                _burstSectorBytePos++;
                _burstBytesSent++;

                // 5. Check for immediate error abort or end of 257-byte sector frame
                if (_burstSectorBytePos == 1 && _burstReadStatus >= 0x02) {
                    // 1581 burst protocol: on error (>= 0x02), send ONLY the error status byte and abort
                    _burstReadSubState = IecBurstReadSubState::TRANSFER_COMPLETE;
                } else if (_burstSectorBytePos >= 257) {
                    // Finished 1 status byte + 256 data bytes; reset for next sector
                    _burstSectorBytePos = 0;
                    _burstReadSectorPtr = nullptr;

                    if (_burstBytesSent >= _burstTotalBytes) {
                        _burstReadSubState = IecBurstReadSubState::TRANSFER_COMPLETE;
                    }
                }
            }
            break;
        }

        case IecBurstReadSubState::TRANSFER_COMPLETE: {
            releaseData();
            releaseSrq();
            _burstReadSectorPtr = nullptr;
            _burstSectorBytePos = 0;
            _burstReadSubState  = IecBurstReadSubState::WAIT_HOST_CLK_TOGGLE;
            return true;
        }
    }

    return false; // Burst transfer still in progress
}

bool IecBus::serviceBurstWriteTransfer() {
    switch (_burstWriteSubState) {
        case IecBurstWriteSubState::RECV_SECTOR_BYTE: {
            // 1. Toggle CLK to signal the C128 that we are ready for the next fast byte
            _driveClkHigh = !_driveClkHigh;
            if (_driveClkHigh) {
                releaseClk();
            } else {
                pullClkLow();
            }

            // 2. Capture the 8 bits shifted out immediately by the C128's 6526 CIA
            uint8_t rxByte = 0;
            if (!this->receiveFastSerialByte(rxByte)) {
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
                return false;
            }

            this->resetActivityTimer();
            _burstSectorBuf[_burstByteIndex++] = rxByte;

            // 3. Once 256 bytes arrive, flush the full sector to storage
            if (_burstByteIndex >= 256) {
                _burstByteIndex = 0;
                _burstWriteSubState = IecBurstWriteSubState::FLUSH_SECTOR_TO_STORAGE;
            }
            break;
        }

        case IecBurstWriteSubState::FLUSH_SECTOR_TO_STORAGE: {
            // Commit the 256-byte sector to LittleFS/SD/D81 image
            // Returns true when storage write completes (non-blocking or synchronous)
            if (!_delegate->onBurstCommitSector(_burstTrack, _burstSector, _burstSectorBuf, _burstWriteStatus)) {
                return false; // Wait if async storage write is still busy
            }

            // Release CLK so the C128 can toggle CLK to request our 1-byte status response
            releaseClk();
            _lastHostClkState = readClk();
            _burstWriteSubState = IecBurstWriteSubState::WAIT_STATUS_CLK_TOGGLE;
            this->resetActivityTimer();
            break;
        }

        case IecBurstWriteSubState::WAIT_STATUS_CLK_TOGGLE: {
            // Wait for C128 to toggle CLK to read the 1-byte sector write status
            bool currentClkHigh = readClk();
            if (currentClkHigh != _lastHostClkState) {
                _lastHostClkState = currentClkHigh;
                this->resetActivityTimer();

                // Shift the 1-byte status code back to the C128 over SRQ/DATA
                this->sendFastSerialByte(_burstWriteStatus);
                _burstSectorsDone++;

                // Abort immediately on write error or finish if all sectors are written
                if (_burstWriteStatus >= 0x02 || _burstSectorsDone >= _burstSectorCount) {
                    _burstWriteSubState = IecBurstWriteSubState::TRANSFER_COMPLETE;
                } else {
                    // Advance to next logical sector and prepare for next 256-byte block
                    _delegate->advanceNextSector(_burstTrack, _burstSector);
                    _driveClkHigh = readClk();
                    _burstWriteSubState = IecBurstWriteSubState::RECV_SECTOR_BYTE;
                }
            }
            break;
        }

        case IecBurstWriteSubState::TRANSFER_COMPLETE:
            releaseClk();
            releaseData();
            releaseSrq();
            _burstWriteSubState = IecBurstWriteSubState::RECV_SECTOR_BYTE;
            return true;
    }

    return false; // Burst write still in progress
}

// ============================================================================
// Tier 2: Cycle-Accurate Burst Mode Transfer Primitives (IRAM_ATTR)
// ============================================================================

void IRAM_ATTR IecBus::sendFastSerialByte(uint8_t data) {
    // Calculate cycle counts dynamically for 80MHz or 160MHz ESP8266 clock
    constexpr uint32_t CYCLES_1US = F_CPU / 1000000UL;
    constexpr uint32_t HALF_BIT_CYCLES = CYCLES_1US + (CYCLES_1US / 2); // ~1.5us

    // Disable interrupts for the ~24us byte burst so Wi-Fi/ISR jitter cannot stretch SRQ
    {
        IrqLock lck;

        // 1571/1581 hardware burst shifts MSB first (Bit 7 down to Bit 0)
        for (int8_t bit = 7; bit >= 0; --bit) {
            // 1. Put current bit on DATA line while SRQ is still HIGH
            if ((data >> bit) & 0x01) {
                releaseData(); // Bit = 1 -> DATA floats HIGH
            } else {
                pullDataLow(); // Bit = 0 -> DATA pulled LOW
            }

            // 2. Pull SRQ LOW (gives DATA ~1.5us setup time before rising edge)
            pullSrqLow();
            uint32_t start = ESP.getCycleCount();
            while ((ESP.getCycleCount() - start) < HALF_BIT_CYCLES) {
                // Busy-wait ~1.5us
            }

            // 3. Release SRQ HIGH -> C128's 6526 CIA latches DATA on this rising edge
            releaseSrq();
            start = ESP.getCycleCount();
            while ((ESP.getCycleCount() - start) < HALF_BIT_CYCLES) {
                // Hold SRQ HIGH ~1.5us before modifying DATA for the next bit
            }
        }

        // 4. Leave DATA released (HIGH) after bit 0 completes
        releaseData();
    }
}
bool IRAM_ATTR IecBus::receiveFastSerialByte(uint8_t& outByte) {
    // Ensure our open-collector drivers are released so the C128 owns SRQ and DATA
    releaseData();
    releaseSrq();

    // Safety timeout (~200us max per byte) so a disconnected/halted C128 never hangs the ESP8266
    constexpr uint32_t BYTE_TIMEOUT_CYCLES = (F_CPU / 1000000UL) * 200;
    uint32_t startCycles = ESP.getCycleCount();

    uint8_t rx = 0;

    // Disable interrupts for ~24us so Wi-Fi/GPIO ISRs don't miss a 2us SRQ edge
    IrqLock lck;

    // C128 6526 CIA shifts MSB first (Bit 7 down to Bit 0)
    for (int8_t bit = 7; bit >= 0; --bit) {
        // 1. Wait for SRQ to go LOW (setup phase of the bit)
        while (readSrq()) {
            if ((ESP.getCycleCount() - startCycles) > BYTE_TIMEOUT_CYCLES) {
                interrupts();
                return false; // Timeout waiting for SRQ falling edge
            }
        }

        // 2. Wait for SRQ to go HIGH (6526 CIA data is valid on the rising edge of SRQ)
        while (!readSrq()) {
            if ((ESP.getCycleCount() - startCycles) > BYTE_TIMEOUT_CYCLES) {
                interrupts();
                return false; // Timeout waiting for SRQ rising edge
            }
        }

        // 3. Immediately sample DATA line on the rising edge of SRQ (MSB first)
        if (readData()) {
            rx |= (1 << bit);
        }
    }
    outByte = rx;
    return true;
}

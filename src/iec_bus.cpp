#include "iec_bus.h"

volatile bool IecBus::_atnPending = false;
volatile bool IecBus::_resetPending = false;

static volatile uint8_t atnTraceBuf[16];
static volatile uint8_t atnTraceIdx = 0;

struct IrqLock {
    IrqLock()  { noInterrupts(); }
    ~IrqLock() { interrupts(); }
};

IecBus::IecBus(KernelReactor& reactor, uint8_t deviceId)
    : _reactor(reactor),
      _delegate(nullptr),
      _deviceId(deviceId),
      _state(IecProtocolState::BUS_IDLE),
      _isListener(false),
      _isTalker(false),
      _currentChannel(0),
      _lastSecondaryCmd(0),
      _burstTrack(1),
      _burstSector(0),
      _burstRemaining(0),
      _burstInterleave(1) {}

void IecBus::begin(IecDeviceDelegate* delegate) {
    _delegate = delegate;

    pinMode(PIN_IEC_ATN, INPUT_PULLUP);
    pinMode(PIN_IEC_RESET, INPUT_PULLUP);
    pinMode(PIN_IEC_CLK, INPUT_PULLUP);
    pinMode(PIN_IEC_DATA, INPUT_PULLUP);
    pinMode(PIN_IEC_SRQ, INPUT_PULLUP);

    releaseClk();
    releaseData();
    releaseSrq();

    attachInterrupt(digitalPinToInterrupt(PIN_IEC_ATN), IecBus::onAtnFallingISR, FALLING);
    attachInterrupt(digitalPinToInterrupt(PIN_IEC_RESET), IecBus::onResetFallingISR, FALLING);
}

void IecBus::setDeviceId(uint8_t deviceId) {
    if (deviceId >= 4 && deviceId <= 30) {
        _deviceId = deviceId;
    }
}

void IRAM_ATTR IecBus::onAtnFallingISR() {
    if ((GPI & (1U << PIN_IEC_ATN)) == 0) {
        _atnPending = true;
        GPOC = (1U << PIN_IEC_DATA); // Drive DATA output register LOW
        GPES = (1U << PIN_IEC_DATA); // Enable DATA output driver (pull DATA LOW)
    }
}

void IRAM_ATTR IecBus::onResetFallingISR() {
    _resetPending = true;
}

bool IecBus::waitForLineState(uint8_t pin, bool targetHigh, uint32_t timeoutUs) {
    uint32_t start = micros();
    while ((digitalRead(pin) == HIGH) != targetHigh) {
        if (pin != PIN_IEC_ATN) {
            if (!readAtn() && _state != IecProtocolState::ATN_ACTIVE_RECV) {
                return false;
            }
            if (readAtn() && _state == IecProtocolState::ATN_ACTIVE_RECV) {
                return false;
            }
        }
        if ((uint32_t)(micros() - start) > timeoutUs) {
            return false;
        }
    }
    return true;
}

void IecBus::poll() {
    if (_resetPending) {
        _resetPending = false;
        _isListener = false;
        _isTalker = false;
        _burstRemaining = 0;
        _state = IecProtocolState::BUS_IDLE;
        releaseClk();
        releaseData();
        releaseSrq();
        _reactor.postEvent(EventType::IEC_RESET_ASSERTED, 0, 0);
        return;
    }

    if (_state != IecProtocolState::ATN_ACTIVE_RECV && (_atnPending || !readAtn())) {
        _atnPending = false;
        enterAtnReceive();
    }

    switch (_state) {
        case IecProtocolState::BUS_IDLE:
            if (readAtn() && !_atnPending) {
                releaseData();
                releaseClk();
            }
            break;

        case IecProtocolState::ATN_ACTIVE_RECV: {
            auto exitAtnState = [this]() {
                _atnPending = false;
                if (_isListener) {
                    _state = IecProtocolState::LISTEN_DATA_LOOP;
                } else if (_isTalker) {
                    _state = IecProtocolState::TURNAROUND_TO_TALK;
                } else {
                    releaseData();
                    releaseClk();
                    _state = IecProtocolState::BUS_IDLE;
                }
            };

            if (readAtn()) {
                exitAtnState();
                break;
            }

            uint8_t cmdByte = 0;
            bool eoi = false;
            _atnPending = false;
            if (receiveByte(cmdByte, eoi, true)) {
                handleAtnCommandByte(cmdByte);
            } 
            if (readAtn()) {
                exitAtnState();
            }
            break;
        }
    
        case IecProtocolState::LISTEN_DATA_LOOP: {
            if (!readAtn()) {
                pullDataLow();
                _state = IecProtocolState::ATN_ACTIVE_RECV;
                break;
            }

            uint8_t dataByte = 0;
            bool eoi = false;
            if (receiveByte(dataByte, eoi, false)) {
                if (_delegate) {
                    _delegate->onIecWriteByte(_currentChannel, dataByte, eoi);
                }
            } else if (!readAtn()) {
                pullDataLow();
                _state = IecProtocolState::ATN_ACTIVE_RECV;
            }
            break;
        }

        case IecProtocolState::TURNAROUND_TO_TALK: {
            if (!waitForLineState(PIN_IEC_CLK, true, 5000)) {
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
                break;
            }
            releaseData();          // 1. Hand DATA ownership back to C64 first
            // 3. Explicitly wait for C64 to acknowledge by pulling DATA LOW!
            if (!waitForLineState(PIN_IEC_DATA, false, 2000)) {
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
                break;
            }
            pullClkLow();           // 3. Assert Talker CLK low
            delayMicroseconds(100); // 4. Standard T_DA turnaround hold (>= 80us)
            _state = IecProtocolState::TALK_DATA_LOOP;
            break;
        }        

        case IecProtocolState::TALK_DATA_LOOP: {
            while (true) {
                if (!readAtn()) {
                    enterAtnReceive();
                    break;
                }

                uint8_t outByte = 0;
                bool isEoi = false;
                IecReadResult res = _delegate
                                        ? _delegate->onIecReadByte(_currentChannel, outByte, isEoi)
                                        : IecReadResult::END_OR_ERROR;

                if (res == IecReadResult::WAIT_ASYNC) {
                    // Hold CLK LOW and return to loop() so Drive1581/NfsClient can fetch the sector
                    break;
                }

                if (res == IecReadResult::BYTE_READY) {
                    if (!sendByte(outByte, isEoi)) {
                        releaseClk();
                        _isTalker = false;
                        if (_atnPending || !readAtn()) {
                            enterAtnReceive();
                        } else {
                            _state = IecProtocolState::BUS_ERROR_TIMEOUT;
                        }
                        break;
                    }
                    if (isEoi) {
                        releaseClk();
                        _isTalker = false;
                        _state = IecProtocolState::BUS_IDLE;
                        break;
                    }
                    // Continue immediately to the next buffered byte without Wi-Fi/yield jitter!
                } else {
                    releaseClk();
                    _isTalker = false;
                    _state = IecProtocolState::BUS_IDLE;
                    break;
                }
            }
            break;
        }

        case IecProtocolState::BURST_READ_SECTOR: {
            if (_burstRemaining == 0 || !_delegate) {
                releaseSrq();
                _state = IecProtocolState::BUS_IDLE;
                break;
            }

            // Tier 1: Fetch cached/NFS sector from Drive1581 before entering Tier 2 critical section
            uint8_t burstStatus = 0x00;
            const uint8_t* sectorPtr = _delegate->onBurstFetchNextSector(burstStatus);

            if (!sectorPtr) {
                // Sector not ready yet (waiting on async NFS read RPC) — yield to reactor!
                break;
            }

            // Tier 2: Blast 256 bytes over SRQ + DATA with interrupts locked
            if (!burstSendSector(sectorPtr, burstStatus)) {
                releaseSrq();
                _burstRemaining = 0;
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
                break;
            }

            _burstRemaining--;
            if (_burstRemaining == 0 || burstStatus >= 0x02) {
                releaseSrq();
                _state = IecProtocolState::BUS_IDLE;
            }
            break;
        }

        case IecProtocolState::BURST_WRITE_SECTOR: {
            if (_burstRemaining == 0 || !_delegate) {
                releaseSrq();
                _state = IecProtocolState::BUS_IDLE;
                break;
            }

            // Tier 2: Clock in 256 bytes from C128 over CLK + DATA
            if (!burstReceiveSector(_burstScratch)) {
                releaseSrq();
                _burstRemaining = 0;
                _state = IecProtocolState::BUS_ERROR_TIMEOUT;
                break;
            }

            // Tier 1: Commit sector to Drive1581 / NFS and return 1-byte Burst Status
            uint8_t burstStatus = 0x00;
            _delegate->onBurstCommitSector(_burstTrack, _burstSector, _burstScratch, burstStatus);
            burstSendByte(burstStatus);

            // Advance sector with interleave for multi-sector burst writes
            _burstRemaining--;
            if (_burstRemaining > 0 && burstStatus < 0x02) {
                _burstSector = (_burstSector + _burstInterleave) % 40;
                if (_burstSector == 0) {
                    _burstTrack++;
                }
            } else {
                releaseSrq();
                _state = IecProtocolState::BUS_IDLE;
            }
            break;
        }

        case IecProtocolState::BUS_ERROR_TIMEOUT:
        default:
            releaseClk();
            releaseData();
            _isListener = false;
            _isTalker = false;
            _state = IecProtocolState::BUS_IDLE;
            break;
    }
}

void IecBus::enterAtnReceive() {
    _isListener = false;
    _isTalker = false;
    _burstRemaining = 0;
    releaseClk();
    releaseSrq();
    pullDataLow();
    _state = IecProtocolState::ATN_ACTIVE_RECV;
    _reactor.postEvent(EventType::IEC_ATN_ASSERTED, 0, 0);
}

void IecBus::handleAtnCommandByte(uint8_t cmd) {
    if (atnTraceIdx < 16) atnTraceBuf[atnTraceIdx++] = cmd;

    if (cmd == static_cast<uint8_t>(IecAtnCommand::UNLISTEN)) {
        _isListener = false;
        releaseData();
        return;
    }
    if (cmd == static_cast<uint8_t>(IecAtnCommand::UNTALK)) {
        _isTalker = false;
        releaseClk();
        releaseData();
        return;
    }

    uint8_t group = cmd & 0xF0;
    uint8_t param = cmd & 0x1F;

    if (cmd >= 0x20 && cmd <= 0x3E) {
        if (param == _deviceId) {
            _isListener = true;
            _isTalker = false;
            pullDataLow();
        } else {
            _isListener = false;
            releaseData();
        }
        return;
    }

    if (cmd >= 0x40 && cmd <= 0x5E) {
        if (param == _deviceId) {
            _isTalker = true;
            _isListener = false;
            pullDataLow();
        } else {
            _isTalker = false;
            releaseData();
        }
        return;
    }

    if (_isListener || _isTalker) {
        uint8_t channel = cmd & 0x0F;
        _currentChannel = channel;
        _lastSecondaryCmd = group;

        if (group == static_cast<uint8_t>(IecAtnCommand::OPEN_BASE)) {
            if (_delegate) _delegate->onIecOpen(channel);
        } else if (group == static_cast<uint8_t>(IecAtnCommand::CLOSE_BASE)) {
            if (_delegate) _delegate->onIecClose(channel);
        }    
    }
}

bool IecBus::receiveByte(uint8_t& outByte, bool& outEoi, bool isAtnByte) {
    outByte = 0;
    outEoi = false;

    // When ATN just fell, the C64 can take ~15-50us to pull CLK LOW.
    // Wait for CLK to go LOW first so we don't falsely trigger on the pre-ATN HIGH state!
    if (isAtnByte) {
        if (!waitForLineState(PIN_IEC_CLK, false, 2000)) {
            return false;
        }
    }

    if (!waitForLineState(PIN_IEC_CLK, true, 50000)) {
        return false;
    }

    releaseData();

    uint32_t eoiStart = micros();
    while (readClk()) {
        if (!isAtnByte && !readAtn()) return false;
        if (isAtnByte && readAtn()) return false;
        if ((uint32_t)(micros() - eoiStart) > 200) {
            outEoi = true;
            pullDataLow();
            delayMicroseconds(60);
            releaseData();
            if (!waitForLineState(PIN_IEC_CLK, false, 10000)) {
                return false;
            }
            break;
        }
    }

    for (uint8_t bit = 0; bit < 8; bit++) {
        if (!waitForLineState(PIN_IEC_CLK, true, 2000)) return false;
        if (readData()) {
            outByte |= (1 << bit);
        }
        if (!waitForLineState(PIN_IEC_CLK, false, 2000)) return false;
    }

    pullDataLow();
    delayMicroseconds(100);
    // this adds 300us delay
    //Serial.printf("[IEC RX ch=%u eoi=%d] 0x%02X ('%c')\n", _currentChannel, eoiStart, outByte
    //    , (outByte >= 32 && outByte < 127) ? outByte : '.');
    return true;
}

bool IecBus::sendByte(uint8_t byte, bool isEoi) {
    releaseClk();

    if (!waitForLineState(PIN_IEC_DATA, true, 50000)) {
        return false;
    }

    if (isEoi) {
        delayMicroseconds(250);
        if (!waitForLineState(PIN_IEC_DATA, false, 2000)) return false;
        if (!waitForLineState(PIN_IEC_DATA, true, 2000)) return false;
    } else {
        delayMicroseconds(60);
    }

    pullClkLow();
    delayMicroseconds(40);

    { 
        IrqLock lck;
        for (uint8_t bit = 0; bit < 8; bit++) {
            if ((byte >> bit) & 0x01) {
                releaseData();
            } else {
                pullDataLow();
            }
            delayMicroseconds(60);
            releaseClk();
            delayMicroseconds(60);
            pullClkLow();
        }
        releaseData();
    }

    if (!waitForLineState(PIN_IEC_DATA, false, 50000)) {
        return false;
    }

    delayMicroseconds(100); // Standard T_BB inter-byte hold before next releaseClk()
    return true;
}

// ============================================================================
// 1581 Burst Mode Entry Points
// ============================================================================
void IecBus::startBurstReadTransfer(uint8_t startTrack, uint8_t startSector, uint8_t sectorCount, uint8_t interleave) {
    _burstTrack = startTrack;
    _burstSector = startSector;
    _burstRemaining = sectorCount;
    _burstInterleave = (interleave == 0) ? 1 : interleave;
    _isListener = false;
    _state = IecProtocolState::BURST_READ_SECTOR;
}

void IecBus::startBurstWriteTransfer(uint8_t startTrack, uint8_t startSector, uint8_t sectorCount, uint8_t interleave) {
    _burstTrack = startTrack;
    _burstSector = startSector;
    _burstRemaining = sectorCount;
    _burstInterleave = (interleave == 0) ? 1 : interleave;
    _isListener = false;
    _state = IecProtocolState::BURST_WRITE_SECTOR;
}

// ============================================================================
// Tier 2: Cycle-Accurate Burst Mode Transfer Primitives (IRAM_ATTR)
// ============================================================================
bool IRAM_ATTR IecBus::burstSendByte(uint8_t value) {
    const uint32_t halfClockCycles = 12 * (F_CPU / 1000000UL); // 12 us (~41 kHz shift rate)

    // Handshake with C128 CIA1 Shift Register via CLK toggle
    bool initialClk = (GPI & (1 << PIN_IEC_CLK)) != 0;
    uint32_t waitStart = ESP.getCycleCount();
    const uint32_t timeoutCycles = 50000UL * (F_CPU / 1000000UL);

    while (((GPI & (1 << PIN_IEC_CLK)) != 0) == initialClk) {
        if ((uint32_t)(ESP.getCycleCount() - waitStart) > timeoutCycles) {
            return false;
        }
        if ((GPI & (1 << PIN_IEC_ATN)) == 0) {
            return false; // Host asserted ATN abort
        }
    }

    {
        IrqLock lck;
        // Shift out 8 bits MSB-first (C128 CIA1 hardware shift register clocks MSB first!)
        for (int8_t bit = 7; bit >= 0; bit--) {
            // Pull SRQ low (falling edge prepares bit)
            GPES = (1 << PIN_IEC_SRQ);
            GPOC = (1 << PIN_IEC_SRQ);

            // Set DATA line according to bit
            if ((value >> bit) & 0x01) {
                GPEC = (1 << PIN_IEC_DATA); // Release DATA high
            } else {
                GPES = (1 << PIN_IEC_DATA); // Pull DATA low
                GPOC = (1 << PIN_IEC_DATA);
            }

            uint32_t t0 = ESP.getCycleCount();
            while ((uint32_t)(ESP.getCycleCount() - t0) < halfClockCycles) {}

            // Release SRQ high (rising edge latches bit into C128 CIA1 SP!)
            GPEC = (1 << PIN_IEC_SRQ);

            t0 = ESP.getCycleCount();
            while ((uint32_t)(ESP.getCycleCount() - t0) < halfClockCycles) {}
        }

        // Leave DATA released high after byte completion
        GPEC = (1 << PIN_IEC_DATA);
    }
    return true;
}

bool IRAM_ATTR IecBus::burstSendSector(const uint8_t* sectorData, uint8_t burstStatusByte) {
    // 1. Send 1581 Burst Status byte first (0x00/0x01 = OK, >=0x02 = Error)
    if (!burstSendByte(burstStatusByte)) {
        return false;
    }

    // If status indicates an error (e.g., sector not found), 1581 stops after status byte
    if (burstStatusByte >= 0x02) {
        return true;
    }

    // 2. Clock out all 256 bytes of sector payload
    for (uint16_t i = 0; i < 256; i++) {
        if (!burstSendByte(sectorData[i])) {
            return false;
        }
    }

    return true;
}

bool IRAM_ATTR IecBus::burstReceiveSector(uint8_t* outSectorData) {
    const uint32_t timeoutCycles = 50000UL * (F_CPU / 1000000UL);

    // Release DATA and SRQ as inputs so C128 CIA1 can drive fast serial clock on SRQ
    GPEC = (1 << PIN_IEC_DATA);
    GPEC = (1 << PIN_IEC_SRQ);

    for (uint16_t i = 0; i < 256; i++) {
        // Toggle/Acknowledge readiness by waiting for C128 CLK handshake edge
        bool initialClk = (GPI & (1 << PIN_IEC_CLK)) != 0;
        uint32_t waitStart = ESP.getCycleCount();
        while (((GPI & (1 << PIN_IEC_CLK)) != 0) == initialClk) {
            if ((uint32_t)(ESP.getCycleCount() - waitStart) > timeoutCycles) {
                return false;
            }
            if ((GPI & (1 << PIN_IEC_ATN)) == 0) {
                return false;
            }
        }

        uint8_t rxByte = 0;
        {
            IrqLock lck;

            // Sample 8 bits MSB-first on each rising edge of SRQ driven by C128 CIA1
            for (int8_t bit = 7; bit >= 0; bit--) {
                // Wait for SRQ falling edge
                waitStart = ESP.getCycleCount();
                while ((GPI & (1 << PIN_IEC_SRQ)) != 0) {
                    if ((uint32_t)(ESP.getCycleCount() - waitStart) > timeoutCycles) {
                        interrupts();
                        return false;
                    }
                }
                // Wait for SRQ rising edge (data valid)
                waitStart = ESP.getCycleCount();
                while ((GPI & (1 << PIN_IEC_SRQ)) == 0) {
                    if ((uint32_t)(ESP.getCycleCount() - waitStart) > timeoutCycles) {
                        interrupts();
                        return false;
                    }
                }
                if ((GPI & (1 << PIN_IEC_DATA)) != 0) {
                    rxByte |= (1 << bit);
                }
            }
        }
        outSectorData[i] = rxByte;
    }

    return true;
}

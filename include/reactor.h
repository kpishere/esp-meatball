#pragma once

#include <Arduino.h>
#include <cstdint>

enum class EventType : uint8_t {
    NONE = 0,
    IEC_ATN_ASSERTED,
    IEC_ATN_RELEASED,
    IEC_BURST_READ_STARTED,
    IEC_BURST_WRITE_STARTED,
    IEC_BUS_ERROR,
    IEC_BUS_IDLE,
    IEC_BYTE_RECEIVED,
    IEC_CHANNEL_CLOSED,
    IEC_CMD_RECEIVED,
    IEC_FILE_OPEN,
    IEC_ILLEGAL_TRANSITION,
    IEC_LISTEN_STARTED,
    IEC_RESET_ASSERTED,
    IEC_TALK_STARTED,
    NFS_DIR_LISTED,
    NFS_ERROR,
    NFS_IMAGE_CREATED,
    NFS_IO_FAILED,
    NFS_MOUNTED,
    NFS_SECTOR_READY,
    NFS_SECTOR_WRITTEN,
    WIFI_CONNECTED,
    WIFI_DISCONNECTED
};

struct ReactorEvent {
    EventType type;
    uint32_t arg1;
    uint32_t arg2;
};

using EventHandler = void (*)(const ReactorEvent& ev, void* ctx);

// ============================================================================
// KernelReactor: Lock-Free Single-Producer / Single-Consumer Event Ring
// ============================================================================
class KernelReactor {
public:
    static constexpr size_t QUEUE_CAPACITY = 64;

    void begin();
    bool IRAM_ATTR postEvent(EventType type, uint32_t arg1 = 0, uint32_t arg2 = 0);
    void poll(EventHandler handler, void* ctx);

private:
    volatile ReactorEvent queue_[QUEUE_CAPACITY];
    volatile uint8_t head_ = 0;
    volatile uint8_t tail_ = 0;
};

#include "reactor.h"

void KernelReactor::begin() {
    head_ = 0;
    tail_ = 0;
}

bool IRAM_ATTR KernelReactor::postEvent(EventType type, uint32_t arg1, uint32_t arg2) {
    uint8_t nextHead = (head_ + 1) % QUEUE_CAPACITY;
    if (nextHead == tail_) {
        // Queue full; drop event rather than blocking inside ISR/callback
        return false;
    }
    queue_[head_].type = type;
    queue_[head_].arg1 = arg1;
    queue_[head_].arg2 = arg2;
    head_ = nextHead;
    return true;
}

void KernelReactor::poll(EventHandler handler, void* ctx) {
    while (tail_ != head_) {
        ReactorEvent evt;
        evt.type = queue_[tail_].type;
        evt.arg1 = queue_[tail_].arg1;
        evt.arg2 = queue_[tail_].arg2;
        tail_ = (tail_ + 1) % QUEUE_CAPACITY;

        if (handler != nullptr) {
            handler(evt, ctx);
        }
    }
}

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include "reactor.h"
#include "iec_bus.h"
#include "nfs_client.h"
#include "drive_1581.h"
#include "debug_log.h"

// ============================================================================
// Core Kernel & Subsystem Instances
// ============================================================================
static KernelReactor reactor;
static IecBus        iecBus(reactor);
static NfsClient     nfsClient(reactor);
static Drive1581     drive1581(reactor, iecBus, nfsClient);

// ============================================================================
// Central Reactor Event Logger
// ============================================================================
class ReactorEventLogger {
public:
    static void handleEvent(const ReactorEvent& event, void* context) {
        static_cast<ReactorEventLogger*>(context)->onEvent(event);
    }

    void onEvent(const ReactorEvent& event) {
        debugLogPrintf("[REACTOR] type=%s arg1=%lu arg2=%lu",
            eventTypeName(event.type),
            static_cast<unsigned long>(event.arg1),
            static_cast<unsigned long>(event.arg2));
    }

private:
    static const char* eventTypeName(EventType type) {
        switch (type) {
            case EventType::NONE: return "NONE";
            case EventType::IEC_ATN_ASSERTED: return "IEC_ATN_ASSERTED";
            case EventType::IEC_RESET_ASSERTED: return "IEC_RESET_ASSERTED";
            case EventType::IEC_COMMAND_RECEIVED: return "IEC_COMMAND_RECEIVED";
            case EventType::IEC_ATN_RELEASED: return "IEC_ATN_RELEASED";
            case EventType::IEC_BYTE_RECEIVED: return "IEC_BYTE_RECEIVED";
            case EventType::IEC_CMD_RECEIVED: return "IEC_CMD_RECEIVED";
            case EventType::WIFI_CONNECTED: return "WIFI_CONNECTED";
            case EventType::WIFI_DISCONNECTED: return "WIFI_DISCONNECTED";
            case EventType::NFS_MOUNTED: return "NFS_MOUNTED";
            case EventType::NFS_IMAGE_CREATED: return "NFS_IMAGE_CREATED";
            case EventType::NFS_DIR_LISTED: return "NFS_DIR_LISTED";
            case EventType::NFS_SECTOR_READY: return "NFS_SECTOR_READY";
            case EventType::NFS_SECTOR_WRITTEN: return "NFS_SECTOR_WRITTEN";
            case EventType::NFS_IO_FAILED: return "NFS_IO_FAILED";
            case EventType::NFS_ERROR: return "NFS_ERROR";
        }
        return "UNKNOWN";
    }
};

static ReactorEventLogger eventLogger;

// ============================================================================
// Arduino Setup & Two-Tier Reactor Loop
// ============================================================================
void setup() {
    Serial.begin(115200);
    delay(100);
    debugLogPrintln(F("\n=== ESP8266 Commodore 1581 + Burst + NFSv3 Reactor ==="));
    flushDebugLog();

    // 1. Initialize lock-free Reactor event ring
    reactor.begin();

    // 2. Initialize virtual 1581 drive (loads LittleFS config)
    drive1581.begin();

    // 3. Register non-blocking Wi-Fi Station callbacks
    static WiFiEventHandler gotIpHandler = WiFi.onStationModeGotIP(
        [](const WiFiEventStationModeGotIP& event) {
            (void)event;
            reactor.postEvent(EventType::WIFI_CONNECTED);
        }
    );
    static WiFiEventHandler discHandler = WiFi.onStationModeDisconnected(
        [](const WiFiEventStationModeDisconnected& event) {
            (void)event;
            reactor.postEvent(EventType::WIFI_DISCONNECTED);
        }
    );
    (void)gotIpHandler;
    (void)discHandler;

    // 4. Initialize IEC serial hardware pins/interrupts & bind Drive1581 delegate
    iecBus.begin(&drive1581);

    // 5. Connect to saved Wi-Fi credentials if configured in LittleFS
    // (Drive1581::handleReactorEvent will start NfsClient once WIFI_CONNECTED fires)
    const DriveConfig& cfg = drive1581.config();
    if (strlen(cfg.wifiSsid) > 0) {
        debugLogPrintf("[WIFI] Connecting to saved SSID '%s'...", cfg.wifiSsid);
        WiFi.mode(WIFI_STA);
        WiFi.begin(cfg.wifiSsid, cfg.wifiPass);
        WiFi.setSleepMode(WIFI_NONE_SLEEP);
    } else {
        debugLogPrintln(F("[WIFI] No SSID saved. Send OPEN 15,8,15,\"WIFI:SSID,PASS\" from C64."));
    }
}

void loop() {
    // Tier 1: Non-blocking IEC serial state machine
    // (Automatically enters Tier 2 IRAM critical section during 1581 Burst transfers)
    iecBus.poll();

    // drive1581.poll();

    // Tier 1: Periodic NFSv3 RPC timeout & retry tick
    // nfsClient.tick();

    // Drain lock-free Reactor event queue into the event logger
    reactor.poll(ReactorEventLogger::handleEvent, &eventLogger);

    flushDebugLog();

    // Yield to ESP8266 lwIP background Wi-Fi/network tasks (prevents WDT reset)
    yield();
}

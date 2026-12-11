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
        debugLogPrintf("[REACTOR] type=%u arg1=%lu arg2=%lu",
            static_cast<unsigned>(event.type),
            static_cast<unsigned long>(event.arg1),
            static_cast<unsigned long>(event.arg2));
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

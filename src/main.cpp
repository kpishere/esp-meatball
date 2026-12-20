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
        void onEvent(const ReactorEvent& event) {
            // Optional: skip high-frequency byte logs so Serial TX doesn't stall IEC timing
            if (event.type == EventType::IEC_BYTE_RECEIVED ||
                event.type == EventType::NFS_SECTOR_WRITTEN) {
                return;
            }
    
            debugLogPrintf("[REACTOR] type=%s arg1=%lu arg2=%lu",
                eventTypeName(event.type),
                static_cast<unsigned long>(event.arg1),
                static_cast<unsigned long>(event.arg2));
        }
    
    private:
        static const char* eventTypeName(EventType type) {
            switch (type) {
                case EventType::NONE:                    return "NONE";
                case EventType::IEC_ATN_ASSERTED:        return "IEC_ATN_ASSERTED";
                case EventType::IEC_ATN_RELEASED:        return "IEC_ATN_RELEASED";
                case EventType::IEC_BURST_READ_STARTED:  return "IEC_BURST_READ_STARTED";
                case EventType::IEC_BURST_WRITE_STARTED: return "IEC_BURST_WRITE_STARTED";
                case EventType::IEC_BUS_ERROR:           return "IEC_BUS_ERROR";
                case EventType::IEC_BUS_IDLE:            return "IEC_BUS_IDLE";
                case EventType::IEC_BYTE_RECEIVED:       return "IEC_BYTE_RECEIVED";
                case EventType::IEC_CHANNEL_CLOSED:      return "IEC_CHANNEL_CLOSED";
                case EventType::IEC_CMD_RECEIVED:        return "IEC_CMD_RECEIVED";
                case EventType::IEC_FILE_OPEN:           return "IEC_FILE_OPEN";
                case EventType::IEC_ILLEGAL_TRANSITION:  return "IEC_ILLEGAL_TRANSITION";
                case EventType::IEC_LISTEN_STARTED:      return "IEC_LISTEN_STARTED";
                case EventType::IEC_RESET_ASSERTED:      return "IEC_RESET_ASSERTED";
                case EventType::IEC_TALK_STARTED:        return "IEC_TALK_STARTED";
                case EventType::NFS_DIR_LISTED:          return "NFS_DIR_LISTED";
                case EventType::NFS_ERROR:               return "NFS_ERROR";
                case EventType::NFS_IMAGE_CREATED:       return "NFS_IMAGE_CREATED";
                case EventType::NFS_IO_FAILED:           return "NFS_IO_FAILED";
                case EventType::NFS_MOUNTED:             return "NFS_MOUNTED";
                case EventType::NFS_SECTOR_READY:        return "NFS_SECTOR_READY";
                case EventType::NFS_SECTOR_WRITTEN:      return "NFS_SECTOR_WRITTEN";
                case EventType::WIFI_CONNECTED:          return "WIFI_CONNECTED";
                case EventType::WIFI_DISCONNECTED:       return "WIFI_DISCONNECTED";
            }
            return "UNKNOWN";
        }
};    

static ReactorEventLogger eventLogger;

// ============================================================================
// Central Reactor Event Dispatcher (Logs + Routes by Subsystem)
// ============================================================================
static void dispatchReactorEvent(const ReactorEvent& ev, void* ctx) {
    Drive1581* drive = static_cast<Drive1581*>(ctx);

    // 1. Log all reactor events when DEBUG:ON is active, or always log errors
    bool isErrorEvent = (ev.type == EventType::IEC_BUS_ERROR ||
        ev.type == EventType::IEC_ILLEGAL_TRANSITION ||
        ev.type == EventType::NFS_IO_FAILED ||
        ev.type == EventType::NFS_ERROR);

    if ((drive != nullptr /* && drive->config().debugLogging */) || isErrorEvent) {
        eventLogger.onEvent(ev);
    }
    
    // 2. Route events to the owning subsystem
    switch (ev.type) {
        // --- System & Wi-Fi Lifecycle Events ---
        case EventType::WIFI_CONNECTED:
            debugLogPrintf("[WIFI] Connected! IP: %s", WiFi.localIP().toString().c_str());
            if (drive != nullptr) {
                drive->handleReactorEvent(ev); // Starts NfsClient
            }
            break;

        case EventType::WIFI_DISCONNECTED:
            debugLogPrintln(F("[WIFI] Disconnected."));
            if (drive != nullptr) {
                drive->handleReactorEvent(ev);
            }
            break;

        // --- NFSv3 Storage & Directory Events -> Owned by Drive1581 ---
        case EventType::NFS_MOUNTED:
        case EventType::NFS_IMAGE_CREATED:
        case EventType::NFS_DIR_LISTED:
        case EventType::NFS_SECTOR_READY:
        case EventType::NFS_SECTOR_WRITTEN:
        case EventType::NFS_IO_FAILED:
        case EventType::NFS_ERROR:
            if (drive != nullptr) {
                drive->handleReactorEvent(ev);
            }
            break;

        // --- IEC Bus Telemetry / Diagnostic Events ---
        // (Already logged above; route to Drive1581 only if needed)
        case EventType::IEC_RESET_ASSERTED:
            if (drive != nullptr) {
                drive->handleReactorEvent(ev);
            }
            break;

        case EventType::IEC_ATN_ASSERTED:
        case EventType::IEC_ATN_RELEASED:
        case EventType::IEC_BURST_READ_STARTED:
        case EventType::IEC_BURST_WRITE_STARTED:
        case EventType::IEC_BUS_ERROR:
        case EventType::IEC_BUS_IDLE:
        case EventType::IEC_BYTE_RECEIVED:
        case EventType::IEC_CHANNEL_CLOSED:
        case EventType::IEC_CMD_RECEIVED:
        case EventType::IEC_FILE_OPEN:
        case EventType::IEC_ILLEGAL_TRANSITION:
        case EventType::IEC_LISTEN_STARTED:
        case EventType::IEC_TALK_STARTED:
        case EventType::NONE:
            break;
    }
}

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
    iecBus.poll();

    // Keep network and event queues moving even while IEC timing work is active.
    nfsClient.tick();
    reactor.poll(dispatchReactorEvent, &drive1581);

    if (iecBus.tryBeginBackgroundWork()) {
        // The IEC bus is holding the host off while deferred work runs.
        // Keep the hold active through drive work, Wi-Fi scheduling, and serial logging.
        drive1581.poll();

        flushDebugLog();

        // Yield to ESP8266 lwIP tasks only while IEC is safely holding the host off.
        yield();
        iecBus.endBackgroundWork();
    }
}
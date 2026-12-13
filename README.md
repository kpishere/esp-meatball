# ESP8266 Commodore 1581 IEC + Burst Mode + NFS Reactor Firmware

A scaffolded PlatformIO + Arduino project implementing a **two-tier Reactor kernel** on the ESP8266 to emulate a Commodore 1581 floppy disk drive over the IEC serial bus (including C128/1581 **Burst Mode**), backed by an asynchronous **NFS** file server and configured via **C64 BASIC** commands.

## Project Structure

- `platformio.ini` — PlatformIO configuration (160 MHz CPU clock, LittleFS, `ESPAsyncTCP` & `ESPAsyncUDP`).
- `include/config.h` — Hardware GPIO pin mappings (including IEC `SRQ` for Burst Mode) and buffer constants.
- `include/reactor.h` & `src/reactor.cpp` — Tier 1 Non-blocking Reactor event loop and fixed-size ring queue.
- `include/iec_bus.h` & `src/iec_bus.cpp` — IEC protocol state machine, `ATN` ISR, and Tier 2 cycle-accurate Burst Mode (`SRQ`/`DATA`) critical section.
- `include/drive_1581.h` & `src/drive_1581.cpp` — Commodore 1581 disk geometry (80 tracks, 40 logical sectors/track, 800 KB D81 mapping), sector cache, and C64 BASIC channel 15 command parser.
- `include/nfs_client.h` & `src/nfs_client.cpp` — Asynchronous SunRPC / NFS client state machine hooked into `ESPAsyncUDP` / `ESPAsyncTCP`.
- `src/main.cpp` — Hardware initialization, LittleFS config loading, and Reactor bootstrap.

## Wiring (ESP8266 D1 Mini to 6-Pin IEC DIN)

> **Note:** Use open-collector level shifting (e.g., 7406/7407 or BSS138 MOSFETs) for reliable 5V bus driving, especially for crisp rising edges on `SRQ` during Burst Mode.

| IEC Pin | Signal | ESP8266 GPIO | D1 Mini Pin | Notes |
| :--- | :--- | :--- | :--- | :--- |
| 1 | `SRQ` | `GPIO14` | `D5` | Required for 1581 Burst Mode clock |
| 3 | `ATN` | `GPIO5` | `D1` | Hardware falling-edge interrupt |
| 4 | `CLK` | `GPIO4` | `D2` | IEC Serial Clock |
| 5 | `DATA` | `GPIO12` | `D6` | IEC Serial Data / Burst Data bit |
| 6 | `RESET` | `GPIO13` | `D7` | Optional bus reset sense |
| 2 | `GND` | `GND` | `G` | Common Ground |

## C64 BASIC Configuration Commands (Channel 15)

Once flashed, configure Wi-Fi and NFS directly from your C64 or C128:

```basic
;press SHIFT + C= first if your path has lowercase letters
OPEN 15,8,15:PRINT#15,"WIFI:MySSID,MyPassword":CLOSE15
OPEN 15,8,15,"NFS:192.168.2.X,/exports/c64":CLOSE 15
OPEN 15,8,15,"MOUNT:games.d81":CLOSE 15
OPEN 15,8,15,"NEWD81:work.d81,MYDISK,01":CLOSE 15

LOAD"$:*.D81",8
LIST
LOAD"PROGRAM",8,1

10 OPEN 15,8,15:INPUT#15,E,E$,T,S:PRINT E;E$;T;S:CLOSE 15
RUN

OPEN 15,8,15,"DEBUG:ON" or "DEBUG:OFF":CLOSE15
```


# ESP8266 Commodore 1581 IEC + Burst Mode + NFS Reactor Firmware

A scaffolded PlatformIO + Arduino project implementing a **two-tier Reactor kernel** on the ESP8266 to emulate a Commodore 1581 floppy disk drive over the IEC serial bus (including C128/1581 **Burst Mode**), backed by an asynchronous **NFS** file server and configured via **C64 BASIC** commands.

## Project Structure

- `platformio.ini` — PlatformIO configuration (160 MHz CPU clock, LittleFS, `ESPAsyncTCP` & `ESPAsyncUDP`).
- `include/config.h` — Hardware GPIO pin mappings (including IEC `SRQ` for Burst Mode) and buffer constants.
- `include/reactor.h` & `src/reactor.cpp` — Tier 1 Non-blocking Reactor event loop and fixed-size ring queue.
- `include/iec_bus.h` & `src/iec_bus.cpp` — IEC protocol state machine, `ATN` ISR, and Tier 2 cycle-accurate Burst Mode (`SRQ`/`DATA`) critical section.
- `include/drive_1581.h` & `src/drive_1581.cpp` — D81/D64 image selection, sector mapping, sector cache, and C64 BASIC channel 15 command parser.
- `include/cbm_dos_1581.h` & `src/cbm_dos_1581.cpp` — D81 DOS operations.
- `include/cbm_dos_1541.h` & `src/cbm_dos_1541.cpp` — Read-only 1541 DOS support for D64 directory listings and PRG loads.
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

## C64 / C128 BASIC Command Reference

Channel 15 is the command and error channel. The examples below use device 8.
If a command includes lowercase Wi-Fi credentials or an NFS path, use **SHIFT +
C=** to type lowercase characters on the C64.

### Configure Wi-Fi and NFS

Set Wi-Fi credentials:

```basic
OPEN 15,8,15,"WIFI:MySSID,MyPassword":CLOSE 15
```

Set the NFS server address and exported directory:

```basic
OPEN 15,8,15,"NFS:192.168.10.30,/path/to/export":CLOSE 15
```

The NFS command attempts to mount the configured image. The C64 waits for the
mount and D81 initialization to finish or fail. An NFS status of 13 means the
server denied access; check the server's export and file permissions.

### Browse and mount disk images

List the directory of the currently mounted D81:

```basic
LOAD "$",8
LIST
```

List D81 images in the NFS export:

```basic
LOAD "$:*.D81",8
LIST
```

Alternatively, start an NFS export listing with channel 15, then load it:

```basic
OPEN 15,8,15,"LIST:":CLOSE 15
LOAD "$",8
LIST
```

Switch the active image with either `CD:` or its `MOUNT:` alias:

```basic
OPEN 15,8,15,"CD:GAMES2.D81":CLOSE 15
```

```basic
OPEN 15,8,15,"MOUNT:GAMES2.D81":CLOSE 15
```

Select a D81 or D64 image directly from the NFS export:

```basic
OPEN 15,8,15,"CD:GAME.D64":CLOSE 15
```

After selecting an image, use `LOAD "$",8` to list its directory. For a D64,
`LOAD "*",8,1` loads the first PRG file. D64 support is read-only and currently
covers standard 35- and 40-track images; writing, formatting, and 1581 burst
operations are not available for D64 images. Image selection begins
asynchronously; check the drive status if the image is not ready.

### Create and format an image

Create an 800 KB image, format it, and select it as the active image:

```basic
OPEN 15,8,15,"NEWD81:WORK.D81,MY DISK,81":CLOSE 15
```

The command takes the filename, disk name (up to 16 characters), and
two-character disk ID.

### Standard CBM DOS commands

Reinitialize the current image:

```basic
OPEN 15,8,15,"I0":CLOSE 15
```

Format the current image (**destructive**):

```basic
OPEN 15,8,15,"N0:MY DISK,81":CLOSE 15
```

Scratch files matching a pattern (`*` and `?` are supported):

```basic
OPEN 15,8,15,"S0:OLD*":CLOSE 15
```

Rename a file (new name first, existing name second):

```basic
OPEN 15,8,15,"R0:NEWNAME=OLDNAME":CLOSE 15
```

Rename matching is case-insensitive, and the new directory name preserves case after PETSCII-to-ASCII conversion.

Validate the disk:

```basic
OPEN 15,8,15,"V0":CLOSE 15
```

The firmware also accepts the corresponding forms without the `0` (for
example, `I`, `N:`, `S:`, `R:`, and `V`).

### Load and save files

With a D81 mounted, use normal Commodore file commands:

```basic
LOAD "PROGRAM",8
SAVE "PROGRAM",8
```

### Read drive status

Read the error channel from a numbered BASIC program. Entering `INPUT#`
directly in immediate mode can produce `?ILLEGAL DIRECT ERROR`.

```basic
10 OPEN 15,8,15
20 INPUT#15,E,M$,T,S
30 CLOSE 15
40 PRINT E;M$;T;S
RUN
```

### Debug logging

```basic
OPEN 15,8,15,"DEBUG:ON":CLOSE 15
OPEN 15,8,15,"DEBUG:OFF":CLOSE 15
```

`DEBUG:1` and `DEBUG:0` are aliases. The setting is saved, but current
reactor-event logging may not be controlled by it.

### 1581 Burst Mode

The firmware handles low-level `U0` burst read/write requests. These require a
binary control/parameter sequence and compatible C128/1581 burst software;
they are not ordinary printable BASIC commands.


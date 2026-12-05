# Commodore 1581 NFS Image Browser & Creation Commands

## C64 / C128 BASIC Usage

### 1. Browse `.D81` Images on the NFS Server
Load the NFS export directory directly as a formatted BASIC directory listing:
```basic
LOAD "$:*.D81",8
LIST
```
*(Or trigger an asynchronous directory scan on channel 15 via `OPEN 15,8,15,"LIST:":CLOSE 15`.)*

### 2. Mount / Switch to Another `.D81` Image
```basic
OPEN 15,8,15,"CD:GAMES2.D81":CLOSE 15
LOAD "$",8
LIST
```

### 3. Create and Format a New 800 KB `.D81` Image on the NFS Server
```basic
OPEN 15,8,15,"NEWD81:WORKDISK.D81,MY WORK,81":CLOSE 15
```
This issues `NFSPROC3_CREATE` (`UNCHECKED` mode) on the NFS export, expands the file to 819,200 bytes (3,200 blocks) via `NFSPROC3_WRITE`, formats Track 40 (header `40/0`, dual BAM `40/1`–`40/2`, root directory `40/3`), and saves `WORKDISK.D81` as the active image in LittleFS.

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ============================================================================
// Commodore IEC Serial Bus Hardware Pin Definitions (Wemos D1 Mini / NodeMCU)
// Avoid GPIO16 (D0) as it does not support hardware pin-change interrupts.
// ============================================================================
constexpr uint8_t PIN_IEC_SRQ   = 14; // D5 - Service Request (Burst Mode Clock)
constexpr uint8_t PIN_IEC_ATN   = 5;  // D1 - Attention (Hardware ISR trigger)
constexpr uint8_t PIN_IEC_CLK   = 4;  // D2 - Serial Clock
constexpr uint8_t PIN_IEC_DATA  = 12; // D6 - Serial Data
constexpr uint8_t PIN_IEC_RESET = 13; // D7 - Bus Reset Sense

// ============================================================================
// Commodore 1581 & Network Buffer Constants
// ============================================================================
constexpr uint8_t  DEFAULT_IEC_DEVICE_ID = 8;
constexpr uint16_t C1581_LOGICAL_SECTOR_SIZE  = 256; // Commodore logical block
constexpr uint16_t C1581_PHYSICAL_SECTOR_SIZE = 512; // 1581 physical MFM sector
constexpr uint8_t  C1581_TRACKS = 80;
constexpr uint8_t  C1581_SECTORS_PER_TRACK = 40;     // Logical 256-byte sectors (0..39)
constexpr uint32_t D81_IMAGE_SIZE = 819200UL;        // 80 * 40 * 256 bytes

// Pre-fetch ring buffer holds 4 physical sectors (2 KB) to absorb NFS jitter
constexpr size_t   SECTOR_CACHE_BYTES = 2048;

// Reactor Event Queue capacity (fixed-size to prevent heap fragmentation)
constexpr size_t   REACTOR_QUEUE_SIZE = 32;

// LittleFS configuration path
constexpr const char* CONFIG_FILE_PATH = "/config.txt";

#endif // CONFIG_H

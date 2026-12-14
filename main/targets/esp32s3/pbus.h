/* ESP32-S3 parallel sample bus: 16 data lines and one gated clock, driven by
 * LCD_CAM (i80 mode) through GDMA. The receiver (an ESP32-P4 PARLIO unit)
 * samples one 16-bit word per rising clock edge; the clock only runs while
 * words are transferred, so no valid line is needed. See docs/pbus.md. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* Data bit n of the bus, then the clock. */
#define PBUS_DATA_PINS {14, 13, 12, 11, 10, 9, 46, 3, 8, 18, 17, 16, 15, 7, 6, 5}
#define PBUS_CLK_PIN   4
#define PBUS_PIN_MASK                                                                                        \
    ((1ull << 14) | (1ull << 13) | (1ull << 12) | (1ull << 11) | (1ull << 10) | (1ull << 9) | (1ull << 46) | \
     (1ull << 3) | (1ull << 8) | (1ull << 18) | (1ull << 17) | (1ull << 16) | (1ull << 15) | (1ull << 7) |   \
     (1ull << 6) | (1ull << 5) | (1ull << 4))

/* Longest single transfer, bytes (even). */
#define PBUS_MAX_BYTES 32768u
#define PBUS_CLOCK_MIN 10000u
#define PBUS_CLOCK_MAX 40000000u
#define PBUS_CLOCK_DEFAULT 500000u

/* Allocates the DMA channel and leaves every bus pin high-impedance. */
bool pbus_init(void);
/* Nearest clock not above `hz`; returns the frequency set, 0 if out of range.
 * drive: pad strength 0 (weakest) to 3. */
unsigned pbus_set_clock(unsigned hz, unsigned drive);
unsigned pbus_clock(void);
unsigned pbus_drive(void);
/* Connect the pads to LCD_CAM (true) or release them to high impedance. */
void pbus_enable(bool on);
/* Wiring check: drive the 17 lines as plain GPIO levels (bit 16 = clock). */
void pbus_static(uint32_t levels);
/* Transfers; these run with interrupts masked. Byte counts are even, at most
 * PBUS_MAX_BYTES per transfer, and the data stays valid until pbus_idle()
 * returns true. The bus carries zero filler words before and after the data
 * of every transfer (see pbus.c), so a transfer must start and end where the
 * receiver accepts filler: between frames.
 * pbus_start2() sends two buffers as one transfer. */
bool pbus_idle(void);
/* Send `words` zero filler words, blocking. False on a bus timeout. */
bool pbus_flush(unsigned words);
void pbus_start(const void *data, unsigned bytes);
void pbus_start2(const void *data, unsigned bytes, const void *more, unsigned more_bytes);
/* Handles PBUS / PBUS? / PSET / PTEST. */
bool pbus_command(const char *line);

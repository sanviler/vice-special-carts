/*
 * bbsoc.h - Teensy 3.5 (Kinetis MK64FX512) running the BackBit firmware,
 *           connected to the C64 expansion port.
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 */

#ifndef VICE_BBSOC_H
#define VICE_BBSOC_H

#include <stdint.h>

/* select lines for an access, as seen on the expansion port */
#define BBSOC_SEL_ROML  0x01
#define BBSOC_SEL_ROMH  0x02
#define BBSOC_SEL_IO1   0x04
#define BBSOC_SEL_IO2   0x08

/* output lines (active = 1) */
#define BBSOC_OUT_GAME   0x01
#define BBSOC_OUT_EXROM  0x02
#define BBSOC_OUT_PB10   0x04   /* C64 /RESET (open drain) */
#define BBSOC_OUT_LED    0x08

typedef void (*bbsoc_lines_cb_t)(int lines);

/* load the Intel HEX firmware; returns 0 on success */
int bbsoc_load_firmware(const char *hexfile);
int bbsoc_set_sdcard(const char *imagefile);
int bbsoc_set_eeprom(const char *file);
void bbsoc_set_lines_callback(bbsoc_lines_cb_t cb);
/* ntsc: C64 clock frequency in Hz */
void bbsoc_set_c64_clock(uint32_t hz);

/* power on: restart the microcontroller, clk = current C64 clock */
void bbsoc_power_on(uint64_t clk);
void bbsoc_shutdown(void);

/* C64 accesses; clk is the C64 cycle of the access.
   bus_read returns -1 when the cartridge does not drive the bus. */
int bbsoc_bus_read(uint64_t clk, uint16_t addr, int sel);
void bbsoc_bus_write(uint64_t clk, uint16_t addr, uint8_t value, int sel);
/* let the microcontroller run up to clk */
void bbsoc_advance(uint64_t clk);

/* the menu button (active while pressed) */
void bbsoc_button(int pressed);
int bbsoc_lines(void);

void bbsoc_set_log(int level);
/* replay of recorded bus loop iterations (on by default) */
void bbsoc_set_replay(int on);

/* debugging */
uint32_t bbsoc_pc(void);
uint64_t bbsoc_cycles(void);
void bbsoc_debug_dump_ram(const char *fn);
void bbsoc_debug_profile(uint64_t clk);

#endif

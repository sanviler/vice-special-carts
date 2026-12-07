/*
 * backbit.c - Cartridge handling, BackBit cartridge.
 *
 * Written by
 *  Claude (Anthropic) for the vice-special-carts project
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA
 *  02111-1307  USA.
 *
 */

#include "vice.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "alarm.h"
#include "backbit.h"
#include "backbit/bbsoc.h"
#define CARTRIDGE_INCLUDE_SLOTMAIN_API
#include "c64cartsystem.h"
#undef CARTRIDGE_INCLUDE_SLOTMAIN_API
#include "c64mem.h"
#include "cartio.h"
#include "cartridge.h"
#include "cmdline.h"
#include "export.h"
#include "lib.h"
#include "log.h"
#include "machine.h"
#include "maincpu.h"
#include "monitor.h"
#include "resources.h"
#include "snapshot.h"
#include "util.h"
#include "vicii-phi1.h"

/*
    BackBit (Evie Salomon, https://backbit.io)

    The real cartridge is a Teensy 3.5 (NXP Kinetis MK64FX512, Cortex-M4 at
    120 MHz) wired straight to the expansion port, with a micro SD card.  The
    firmware polls the bus every cycle and drives the data lines, /GAME,
    /EXROM and /RESET in software.

    Emulation: the firmware itself runs on an emulated Teensy (backbit/):
    Cortex-M4 interpreter, the K64 peripherals it uses (GPIO, PIT, SysTick,
    SDHC with an SD card image, FlexRAM EEPROM, RTC) and a model of the
    expansion port, kept in step with the C64 clock.  Every access to
    ROML, ROMH, IO1 and IO2 is passed to the emulated microcontroller.

    The firmware is not part of VICE: attach the Intel HEX file of the
    firmware of your cartridge (for example BackBit-C64-3.4.2.hex).
    The SD card is a disk image file (resource BackBitSDImage).
*/

/* #define DEBUG_BACKBIT */

#ifdef DEBUG_BACKBIT
#define DBG(x)  log_printf x
#else
#define DBG(x)
#endif

#define BB_ADVANCE_CYCLES   2000    /* let the firmware run at least this often */
#define BB_BUTTON_CYCLES    200000  /* how long the menu button is held */

static log_t bb_log = LOG_DEFAULT;

static int bb_attached = 0;
static int bb_running = 0;
static int bb_lines = 0;
static int bb_mode = CMODE_RAM;
static int bb_power_pending = 0;
static int bb_booting = 0;
static CLOCK bb_button_release = 0;

/* maincpu_clk goes back to 6 on every C64 reset, but the microcontroller
   keeps running: it gets a clock that never goes back. */
static CLOCK bb_clk_base = 0;
static CLOCK bb_clk_last = 0;

static CLOCK bb_now(void)
{
    CLOCK now = maincpu_clk + bb_clk_base;

    if (now < bb_clk_last) {
        bb_clk_base = bb_clk_last - maincpu_clk;
        now = bb_clk_last;
    }
    bb_clk_last = now;
    return now;
}

static char *bb_filename = NULL;

/* resources */
static char *bb_sd_image = NULL;
static char *bb_eeprom_file = NULL;
static int bb_log_level = 0;
static int bb_enabled = 0;               /* BackBitCartridgeEnabled */
static char *bb_firmware_file = NULL;    /* BackBitFirmwareFile */

static alarm_t *bb_alarm = NULL;

/* ---------------------------------------------------------------------*/

static void bb_apply_lines(int lines)
{
    int mode = ((lines & BBSOC_OUT_EXROM) ? 0 : 2) | ((lines & BBSOC_OUT_GAME) ? 1 : 0);

    if (mode != bb_mode) {
        DBG(("BackBit: mode %s", cart_config_string((uint8_t)mode)));
        bb_mode = mode;
        cart_config_changed_slotmain((uint8_t)mode, (uint8_t)mode, CMODE_READ);
    }
}

/* called by the emulated microcontroller when its output lines change */
static void bb_lines_changed(int lines)
{
    int old = bb_lines;
    int reset_released = (old & BBSOC_OUT_PB10) && !(lines & BBSOC_OUT_PB10);

    if (bb_log_level) {
        fprintf(stderr, "BackBit: %lu lines %02x\n", (unsigned long)bb_clk_last, (unsigned int)lines);
    }
    bb_lines = lines;

    /* While it starts, the firmware pulses /GAME, /EXROM and /RESET one
       after the other.  On the real machine the C64 may crash there, and
       is then reset by the firmware; in VICE a crash (JAM) stops with a
       dialog, so the lines are only passed on after the first /RESET. */
    if (bb_booting) {
        if (!reset_released) {
            return;
        }
        bb_booting = 0;
    }
    bb_apply_lines(lines);

    /* /RESET released by the firmware: the C64 starts again */
    if (reset_released) {
        DBG(("BackBit: reset from the firmware"));
        machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
    }
}

static int bb_read(uint16_t addr, int sel, uint8_t *value)
{
    int v;

    if (!bb_running) {
        return 0;
    }
    v = bbsoc_bus_read(bb_now(), addr, sel);
    if (bb_log_level > 2) {
        fprintf(stderr, "BackBit: read %lu %04x -> %d\n", (unsigned long)maincpu_clk, addr, v);
    }
    if (v < 0) {
        return 0;
    }
    *value = (uint8_t)v;
    return 1;
}

uint8_t backbit_roml_read(uint16_t addr)
{
    uint8_t v;
    return bb_read(addr, BBSOC_SEL_ROML, &v) ? v : vicii_read_phi1();
}

uint8_t backbit_romh_read(uint16_t addr)
{
    uint8_t v;
    return bb_read(addr, BBSOC_SEL_ROMH, &v) ? v : vicii_read_phi1();
}

void backbit_roml_store(uint16_t addr, uint8_t value)
{
    if (bb_running) {
        bbsoc_bus_write(bb_now(), addr, value, BBSOC_SEL_ROML);
    }
}

void backbit_romh_store(uint16_t addr, uint8_t value)
{
    if (bb_running) {
        bbsoc_bus_write(bb_now(), addr, value, BBSOC_SEL_ROMH);
    }
}

static uint8_t bb_io1_read(uint16_t addr);
static uint8_t bb_io2_read(uint16_t addr);
static void bb_io1_store(uint16_t addr, uint8_t value);
static void bb_io2_store(uint16_t addr, uint8_t value);
static uint8_t bb_io_peek(uint16_t addr);
static int bb_dump(void);

static io_source_t bb_io1_device = {
    CARTRIDGE_NAME_BACKBIT,    /* name of the device */
    IO_DETACH_CART,            /* use cartridge ID to detach the device when involved in a read-collision */
    IO_DETACH_NO_RESOURCE,     /* does not use a resource for detach */
    0xde00, 0xdeff, 0xff,      /* range for the device, regs:$de00-$deff */
    0,                         /* read validity is determined by the device upon a read */
    bb_io1_store,              /* store function */
    NULL,                      /* NO poke function */
    bb_io1_read,               /* read function */
    bb_io_peek,                /* peek function */
    bb_dump,                   /* device state information dump function */
    CARTRIDGE_BACKBIT,         /* cartridge ID */
    IO_PRIO_NORMAL,            /* normal priority, device read needs to be checked for collisions */
    0,                         /* insertion order, gets filled in by the registration function */
    IO_MIRROR_NONE             /* NO mirroring */
};

static io_source_t bb_io2_device = {
    CARTRIDGE_NAME_BACKBIT,    /* name of the device */
    IO_DETACH_CART,            /* use cartridge ID to detach the device when involved in a read-collision */
    IO_DETACH_NO_RESOURCE,     /* does not use a resource for detach */
    0xdf00, 0xdfff, 0xff,      /* range for the device, regs:$df00-$dfff */
    0,                         /* read validity is determined by the device upon a read */
    bb_io2_store,              /* store function */
    NULL,                      /* NO poke function */
    bb_io2_read,               /* read function */
    bb_io_peek,                /* peek function */
    bb_dump,                   /* device state information dump function */
    CARTRIDGE_BACKBIT,         /* cartridge ID */
    IO_PRIO_NORMAL,            /* normal priority, device read needs to be checked for collisions */
    0,                         /* insertion order, gets filled in by the registration function */
    IO_MIRROR_NONE             /* NO mirroring */
};

static io_source_list_t *bb_io1_list_item = NULL;
static io_source_list_t *bb_io2_list_item = NULL;

static const export_resource_t export_res = {
    CARTRIDGE_NAME_BACKBIT, 1, 1, &bb_io1_device, &bb_io2_device, CARTRIDGE_BACKBIT
};

static uint8_t bb_io1_read(uint16_t addr)
{
    uint8_t v = 0;
    bb_io1_device.io_source_valid = bb_read((uint16_t)(0xde00 | (addr & 0xff)), BBSOC_SEL_IO1, &v);
    return v;
}

static uint8_t bb_io2_read(uint16_t addr)
{
    uint8_t v = 0;
    bb_io2_device.io_source_valid = bb_read((uint16_t)(0xdf00 | (addr & 0xff)), BBSOC_SEL_IO2, &v);
    return v;
}

static void bb_io1_store(uint16_t addr, uint8_t value)
{
    if (bb_running) {
        bbsoc_bus_write(bb_now(), (uint16_t)(0xde00 | (addr & 0xff)), value, BBSOC_SEL_IO1);
    }
}

static void bb_io2_store(uint16_t addr, uint8_t value)
{
    if (bb_running) {
        bbsoc_bus_write(bb_now(), (uint16_t)(0xdf00 | (addr & 0xff)), value, BBSOC_SEL_IO2);
    }
}

/* the firmware can not be read without side effects */
static uint8_t bb_io_peek(uint16_t addr)
{
    return 0xff;
}

static int bb_dump(void)
{
    mon_out("Mode: %s, lines: $%02x\n", cart_config_string((uint8_t)bb_mode), (unsigned int)bb_lines);
    mon_out("Firmware: %s\n", bb_filename ? bb_filename : "(none)");
    mon_out("Microcontroller: %s, PC $%08x, cycle %lu\n", bb_running ? "running" : "stopped",
            (unsigned int)bbsoc_pc(), (unsigned long)bbsoc_cycles());
    mon_out("SD card image: %s\n", (bb_sd_image && *bb_sd_image) ? bb_sd_image : "(none)");
    return 0;
}

/* ---------------------------------------------------------------------*/

static void bb_alarm_handler(CLOCK offset, void *data)
{
    CLOCK now = bb_now();

    if (bb_running) {
        bbsoc_advance(now);
        if (bb_button_release && now >= bb_button_release) {
            bbsoc_button(0);
            bb_button_release = 0;
        }
    }
    alarm_set(bb_alarm, maincpu_clk + BB_ADVANCE_CYCLES);
}

static void bb_power_on(void)
{
    if (!bb_attached) {
        return;
    }
    bbsoc_set_c64_clock((uint32_t)machine_get_cycles_per_second());
    bbsoc_set_log(bb_log_level);
    bbsoc_set_lines_callback(bb_lines_changed);
    bbsoc_button(0);
    bb_button_release = 0;
    bb_lines = 0;
    bb_booting = 1;
    bbsoc_power_on(bb_now());
    bb_running = 1;
    bb_power_pending = 0;
    bb_mode = -1;
    bb_apply_lines(0);
    if (bb_alarm) {
        alarm_set(bb_alarm, maincpu_clk + BB_ADVANCE_CYCLES);
    }
    log_message(bb_log, "firmware started.");
}

int backbit_menu_button(void)
{
    if (!bb_attached || !bb_running) {
        return 0;
    }
    bbsoc_button(1);
    bb_button_release = bb_now() + BB_BUTTON_CYCLES;
    return 1;
}

/* ---------------------------------------------------------------------*/

void backbit_config_init(void)
{
    bb_mode = -1;
    bb_apply_lines((bb_running && !bb_booting) ? bbsoc_lines() : 0);
}

/* power up comes before the reset when the machine is switched on, but
   after it for the very first reset of VICE: restart the firmware here */
void backbit_powerup(void)
{
    bb_power_on();
}

/* The firmware keeps running over a C64 reset (it pulls /RESET itself to
   start programs); it restarts on power up. */
void backbit_reset(void)
{
    CLOCK now = bb_now();

    if (bb_log_level) {
        fprintf(stderr, "BackBit: C64 reset at %lu%s\n", (unsigned long)now, bb_power_pending ? " (power up)" : "");
    }
    if (bb_power_pending || !bb_running) {
        bb_power_on();
    } else {
        bb_mode = -1;
        bb_apply_lines(bb_booting ? 0 : bbsoc_lines());
        if (bb_alarm) {
            alarm_set(bb_alarm, maincpu_clk + BB_ADVANCE_CYCLES);
        }
    }
}

void backbit_config_setup(uint8_t *rawcart)
{
    memset(roml_banks, 0xff, 0x2000);
    memset(romh_banks, 0xff, 0x2000);
    bb_mode = CMODE_RAM;
    cart_config_changed_slotmain(CMODE_RAM, CMODE_RAM, CMODE_READ);
}

static int bb_common_attach(const char *filename)
{
    if (export_add(&export_res) < 0) {
        return -1;
    }

    if (bb_log == LOG_DEFAULT) {
        bb_log = log_open("BackBit");
    }

    bb_io1_list_item = io_source_register(&bb_io1_device);
    bb_io2_list_item = io_source_register(&bb_io2_device);

    if (bb_filename != filename) {
        lib_free(bb_filename);
        bb_filename = lib_strdup(filename);
    }

    if (bb_alarm == NULL) {
        bb_alarm = alarm_new(maincpu_alarm_context, "BackBit", bb_alarm_handler, NULL);
    }

    bb_attached = 1;
    bb_running = 0;
    return 0;
}

int backbit_bin_attach(const char *filename, uint8_t *rawcart)
{
    if (bbsoc_load_firmware(filename) < 0) {
        log_error(LOG_DEFAULT, "BackBit: '%s' is not a firmware file (Intel HEX).", filename);
        return -1;
    }
    if (bb_sd_image && *bb_sd_image && bbsoc_set_sdcard(bb_sd_image) < 0) {
        log_error(LOG_DEFAULT, "BackBit: could not open SD card image '%s'.", bb_sd_image);
    }
    bbsoc_set_eeprom(bb_eeprom_file);
    return bb_common_attach(filename);
}

void backbit_detach(void)
{
    if (bb_alarm) {
        alarm_destroy(bb_alarm);
        bb_alarm = NULL;
    }
    bb_running = 0;
    bb_attached = 0;
    bbsoc_set_lines_callback(NULL);
    bbsoc_shutdown();

    export_remove(&export_res);
    io_source_unregister(bb_io1_list_item);
    io_source_unregister(bb_io2_list_item);
    bb_io1_list_item = NULL;
    bb_io2_list_item = NULL;
}

/* ---------------------------------------------------------------------*/
/* Resources and command line */

/* Attach the firmware named by BackBitFirmwareFile, unless it is already
   attached.  Errors are only logged: a missing file must not stop VICE. */
static void bb_attach_firmware(void)
{
    if (bb_firmware_file == NULL || *bb_firmware_file == '\0') {
        log_warning(LOG_DEFAULT, "BackBit: enabled but no firmware set (resource BackBitFirmwareFile).");
        return;
    }
    if (!util_file_exists(bb_firmware_file)) {
        log_error(LOG_DEFAULT, "BackBit: firmware '%s' not found.", bb_firmware_file);
        return;
    }
    if (bb_attached && bb_filename && !strcmp(bb_filename, bb_firmware_file)) {
        return;
    }
    if (cartridge_attach_image(CARTRIDGE_BACKBIT, bb_firmware_file) < 0) {
        log_error(LOG_DEFAULT, "BackBit: could not attach firmware '%s'.", bb_firmware_file);
    }
}

static int set_bb_enabled(int value, void *param)
{
    int val = value ? 1 : 0;

    if (val == bb_enabled) {
        return 0;
    }
    bb_enabled = val;
    if (val) {
        bb_attach_firmware();
    } else if (bb_attached) {
        cartridge_detach_image(CARTRIDGE_BACKBIT);
    }
    return 0;
}

static int set_bb_firmware_file(const char *val, void *param)
{
    if (bb_firmware_file != NULL && val != NULL && !strcmp(bb_firmware_file, val)) {
        return 0;
    }
    util_string_set(&bb_firmware_file, val);
    if (bb_enabled) {
        bb_attach_firmware();
    }
    return 0;
}

static int set_bb_sd_image(const char *val, void *param)
{
    util_string_set(&bb_sd_image, val);
    if (bb_attached) {
        if (bbsoc_set_sdcard(bb_sd_image) < 0) {
            log_error(LOG_DEFAULT, "BackBit: could not open SD card image '%s'.", bb_sd_image);
        }
    }
    return 0;
}

static int set_bb_eeprom(const char *val, void *param)
{
    util_string_set(&bb_eeprom_file, val);
    if (bb_attached) {
        bbsoc_set_eeprom(bb_eeprom_file);
    }
    return 0;
}

static int set_bb_log(int val, void *param)
{
    bb_log_level = val;
    if (bb_attached) {
        bbsoc_set_log(val);
    }
    return 0;
}

static const resource_string_t resources_string[] = {
    { "BackBitFirmwareFile", "", RES_EVENT_NO, NULL,
      &bb_firmware_file, set_bb_firmware_file, NULL },
    { "BackBitSDImage", "", RES_EVENT_NO, NULL,
      &bb_sd_image, set_bb_sd_image, NULL },
    { "BackBitEEPROM", "", RES_EVENT_NO, NULL,
      &bb_eeprom_file, set_bb_eeprom, NULL },
    RESOURCE_STRING_LIST_END
};

static const resource_int_t resources_int[] = {
    { "BackBitCartridgeEnabled", 0, RES_EVENT_NO, NULL,
      &bb_enabled, set_bb_enabled, NULL },
    { "BackBitLog", 0, RES_EVENT_NO, NULL,
      &bb_log_level, set_bb_log, NULL },
    RESOURCE_INT_LIST_END
};

int backbit_resources_init(void)
{
    if (resources_register_string(resources_string) < 0) {
        return -1;
    }
    return resources_register_int(resources_int);
}

void backbit_resources_shutdown(void)
{
    if (bb_attached) {
        bbsoc_shutdown();
    }
    lib_free(bb_sd_image);
    bb_sd_image = NULL;
    lib_free(bb_eeprom_file);
    bb_eeprom_file = NULL;
    lib_free(bb_filename);
    bb_filename = NULL;
    lib_free(bb_firmware_file);
    bb_firmware_file = NULL;
}

static const cmdline_option_t cmdline_options[] =
{
    { "-backbit", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "BackBitCartridgeEnabled", (resource_value_t)1,
      NULL, "Enable the " CARTRIDGE_NAME_BACKBIT " cartridge (firmware from -backbitfirmware)" },
    { "+backbit", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "BackBitCartridgeEnabled", (resource_value_t)0,
      NULL, "Disable the " CARTRIDGE_NAME_BACKBIT " cartridge" },
    { "-backbitfirmware", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "BackBitFirmwareFile", NULL,
      "<Name>", "Set the " CARTRIDGE_NAME_BACKBIT " firmware file (Intel HEX, BackBit-C64-x.y.z.hex)" },
    { "-backbitsd", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "BackBitSDImage", NULL,
      "<Name>", "Set the SD card image used by the " CARTRIDGE_NAME_BACKBIT " cartridge" },
    { "-backbiteeprom", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "BackBitEEPROM", NULL,
      "<Name>", "Set the file that keeps the " CARTRIDGE_NAME_BACKBIT " settings (EEPROM)" },
    { "-backbitlog", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "BackBitLog", NULL,
      "<Level>", "Set the " CARTRIDGE_NAME_BACKBIT " debug log level (0: off)" },
    CMDLINE_LIST_END
};

int backbit_cmdline_options_init(void)
{
    return cmdline_register_options(cmdline_options);
}

/* ---------------------------------------------------------------------*/
/* Snapshots: the microcontroller state is not saved, after loading a
   snapshot the firmware starts again (back to the menu). */

#define CART_DUMP_VER_MAJOR   0
#define CART_DUMP_VER_MINOR   1
#define SNAP_MODULE_NAME  "CARTBACKBIT"

int backbit_snapshot_write_module(snapshot_t *s)
{
    snapshot_module_t *m;

    m = snapshot_module_create(s, SNAP_MODULE_NAME, CART_DUMP_VER_MAJOR, CART_DUMP_VER_MINOR);
    if (m == NULL) {
        return -1;
    }
    if (SMW_STR(m, bb_filename ? bb_filename : "") < 0) {
        snapshot_module_close(m);
        return -1;
    }
    return snapshot_module_close(m);
}

int backbit_snapshot_read_module(snapshot_t *s)
{
    uint8_t vmajor, vminor;
    snapshot_module_t *m;
    char *name = NULL;
    int rc;

    m = snapshot_module_open(s, SNAP_MODULE_NAME, &vmajor, &vminor);
    if (m == NULL) {
        return -1;
    }
    if (snapshot_version_is_bigger(vmajor, vminor, CART_DUMP_VER_MAJOR, CART_DUMP_VER_MINOR)) {
        snapshot_set_error(SNAPSHOT_MODULE_HIGHER_VERSION);
        snapshot_module_close(m);
        return -1;
    }
    if (SMR_STR(m, &name) < 0) {
        snapshot_module_close(m);
        return -1;
    }
    snapshot_module_close(m);

    rc = backbit_bin_attach(name, NULL);
    lib_free(name);
    if (rc < 0) {
        return -1;
    }
    backbit_config_setup(NULL);
    bb_power_on();
    return 0;
}

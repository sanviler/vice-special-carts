/*
 * kff2.c - Cartridge handling, Kung Fu Flash 2 cartridge.
 *
 * Written by
 *  Claude (Anthropic) for the KFF2-on-VICE project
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
#include "archdep.h"
#include "attach.h"
#include "autostart.h"
#define CARTRIDGE_INCLUDE_SLOTMAIN_API
#include "c64cartsystem.h"
#undef CARTRIDGE_INCLUDE_SLOTMAIN_API
#include "c64mem.h"
#include "cartio.h"
#include "cartridge.h"
#include "cmdline.h"
#include "crt.h"
#include "export.h"
#include "kff2.h"
#include "kff2fw/kff2fw.h"
#include "lib.h"
#include "log.h"
#include "machine.h"
#include "maincpu.h"
#include "monitor.h"
#include "resources.h"
#include "snapshot.h"
#include "util.h"
#include "vsync.h"

/*
    Kung Fu Flash 2 (Kim Jorgensen, https://github.com/KimJorgensen/KungFuFlash2)

    The real cartridge is an STM32H7 microcontroller that answers every bus
    cycle in software.  When the menu ("launcher") is active it behaves like:

    - 16KiB ROM (the launcher), $8000-$bfff in 16K mode, ROML at $8000 and
      ROMH at $e000 in Ultimax mode (crt_ptr[addr & 0x3fff])
    - after reset: Ultimax mode, the launcher starts from $fffc

    IO1 ($de00-$deff):
      $de00  data register: read/write the 64KiB data buffer, auto increment
      $de01  command register (firmware -> C64 command / C64 -> firmware reply)
      $de02  control register (write): bit 0 = 1: 16K mode, 0: cartridge off
      $de04-$de05  read pointer into the data buffer (little endian)
      $de06-$de07  write pointer into the data buffer
      $de09  ID register, $2a
      the rest of $de00-$deff is RAM

    Emulation:
    - the portable part of the KFF2 firmware (menu, SD browser, CRT/PRG/D64/T64
      loaders) runs in a host thread (kff2fw/), with a folder on the host as
      SD card (resource KFF2SDDir).
    - when something is started from the menu, the firmware posts a launch
      request.  Instead of emulating the selected cartridge type itself, the
      KFF2 cartridge is detached and VICE attaches the CRT / autostarts the
      program with its own emulation, then resets.
    - "menu button": the cartridge freeze action brings back the KFF2
      cartridge and resets into the menu.

    The launcher ROM is not part of VICE: attach the KungFuLauncher_v2.xx.bin
    (16KiB raw) built from the KFF2 sources, or a .crt made from it.
*/

/* #define DEBUG_KFF2 */

#ifdef DEBUG_KFF2
#define DBG(x)  log_printf x
#else
#define DBG(x)
#endif

#define KFF2_ROM_SIZE           0x4000
#define KFF2_POLL_CYCLES        20000   /* how often the firmware events are checked */

static log_t kff2_log = LOG_DEFAULT;

/* control register state: 0 = off, 1 = 16K, 3 = Ultimax */
static int kff2_mode = CMODE_ULTIMAX;

/* launcher image (also given to the firmware for its EAPI copy) */
static uint8_t kff2_rom[KFF2_ROM_SIZE];

/* filename when attached, kept after detach to bring the cartridge back */
static char *kff2_filename = NULL;
static int kff2_filetype = 0;
static int kff2_attached = 0;

/* something was launched from the menu, "menu button" brings KFF2 back */
static int kff2_session = 0;

/* resources */
static char *kff2_sd_dir = NULL;
static int kff2_log_enabled = 0;
static int kff2_enabled = 0;            /* KFF2CartridgeEnabled */
static char *kff2_launcher_file = NULL; /* KFF2LauncherFile */

static alarm_t *kff2_alarm = NULL;
static CLOCK kff2_alarm_time = CLOCK_MAX;

/* launch request being processed (heap, it is big) */
static kff2fw_launch_t *kff2_launch = NULL;
static char *kff2_tmp_prg = NULL;

/* ---------------------------------------------------------------------*/

static void kff2_set_mode(int mode)
{
    kff2_mode = mode;
    cart_config_changed_slotmain((uint8_t)mode, (uint8_t)mode, CMODE_READ);
    cart_port_config_changed_slotmain();
}

static uint8_t kff2_io1_read(uint16_t addr)
{
    return kff2fw_io1_read((uint8_t)(addr & 0xff));
}

static uint8_t kff2_io1_peek(uint16_t addr)
{
    return kff2fw_io1_peek((uint8_t)(addr & 0xff));
}

static void kff2_io1_store(uint16_t addr, uint8_t value)
{
    if ((addr & 0xff) == 0x02) {
        /* $de02 control register, only bit 0 is used */
        DBG(("KFF2: control %02x", value));
        kff2_set_mode((value & 0x01) ? CMODE_16KGAME : CMODE_RAM);
        return;
    }
    kff2fw_io1_store((uint8_t)(addr & 0xff), value);
}

static int kff2_io1_dump(void)
{
    mon_out("Mode: %s\n", cart_config_string((uint8_t)kff2_mode));
    mon_out("Command: $%02x, read ptr: $%04x, write ptr: $%04x, ID: $%02x\n",
            (unsigned int)kff2fw_io1_peek(1),
            (unsigned int)(kff2fw_io1_peek(4) | (kff2fw_io1_peek(5) << 8)),
            (unsigned int)(kff2fw_io1_peek(6) | (kff2fw_io1_peek(7) << 8)),
            (unsigned int)kff2fw_io1_peek(9));
    mon_out("SD folder: %s\n", (kff2_sd_dir && *kff2_sd_dir) ? kff2_sd_dir : "(not set)");
    return 0;
}

static io_source_t kff2_io1_device = {
    CARTRIDGE_NAME_KFF2,       /* name of the device */
    IO_DETACH_CART,            /* use cartridge ID to detach the device when involved in a read-collision */
    IO_DETACH_NO_RESOURCE,     /* does not use a resource for detach */
    0xde00, 0xdeff, 0xff,      /* range for the device, regs:$de00-$deff */
    1,                         /* read is always valid */
    kff2_io1_store,            /* store function */
    NULL,                      /* NO poke function */
    kff2_io1_read,             /* read function */
    kff2_io1_peek,             /* peek function */
    kff2_io1_dump,             /* device state information dump function */
    CARTRIDGE_KFF2,            /* cartridge ID */
    IO_PRIO_NORMAL,            /* normal priority, device read needs to be checked for collisions */
    0,                         /* insertion order, gets filled in by the registration function */
    IO_MIRROR_NONE             /* NO mirroring */
};

static io_source_list_t *kff2_io1_list_item = NULL;

static const export_resource_t export_res = {
    CARTRIDGE_NAME_KFF2, 1, 1, &kff2_io1_device, NULL, CARTRIDGE_KFF2
};

/* ---------------------------------------------------------------------*/
/* Launching what the user picked in the menu */

static void kff2_remove_tmp_prg(void)
{
    if (kff2_tmp_prg) {
        archdep_remove(kff2_tmp_prg);
        lib_free(kff2_tmp_prg);
        kff2_tmp_prg = NULL;
    }
}

static char *kff2_write_tmp_prg(const uint8_t *data, unsigned int size)
{
    char *tmp = archdep_tmpnam();
    char *name;
    FILE *fd;

    if (tmp == NULL) {
        return NULL;
    }
    name = util_concat(tmp, ".prg", NULL);
    lib_free(tmp);

    fd = fopen(name, MODE_WRITE);
    if (fd == NULL) {
        lib_free(name);
        return NULL;
    }
    if (fwrite(data, 1, size, fd) != size) {
        fclose(fd);
        archdep_remove(name);
        lib_free(name);
        return NULL;
    }
    fclose(fd);
    return name;
}

static int kff2_raw_rom_type(const kff2fw_launch_t *l)
{
    if (l->exrom == 1 && l->game == 0) {
        return CARTRIDGE_ULTIMAX;
    }
    if (l->exrom == 0 && l->game == 0) {
        return CARTRIDGE_GENERIC_16KB;
    }
    return CARTRIDGE_GENERIC_8KB;
}

/* called at vsync, outside the alarm and IO handlers */
static void kff2_do_launch(void *param)
{
    kff2fw_launch_t *l = kff2_launch;
    int rc = 0;

    if (l == NULL) {
        return;
    }
    kff2_launch = NULL;

    log_message(kff2_log, "launch type %d '%s' %s", l->type, l->path, l->name);

    kff2_session = 1;
    kff2_remove_tmp_prg();

    switch (l->type) {
        case KFF2FW_LAUNCH_CRT:
            /* replaces KFF2 in the main slot */
            rc = cartridge_attach_image(CARTRIDGE_CRT, l->path);
            if (rc == 0) {
                machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
            }
            break;

        case KFF2FW_LAUNCH_ROM:
            rc = cartridge_attach_image(kff2_raw_rom_type(l), l->path);
            if (rc == 0) {
                machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
            }
            break;

        case KFF2FW_LAUNCH_PRG:
            cartridge_detach_image(CARTRIDGE_KFF2);
            if (l->prg_mode == 0 || l->prg_mode == 1) {
                /* PRG or P00 file: let VICE autostart the file itself, so its
                   folder is available as drive 8 for multi-load programs */
                rc = autostart_autodetect(l->path, NULL, 0, AUTOSTART_MODE_RUN);
            } else if (l->prg_mode == 2 && l->name[0]) {
                /* PRG in a D64: attach the image and load the file by name */
                rc = autostart_autodetect(l->path, l->name, 0, AUTOSTART_MODE_RUN);
            } else {
                /* PRG from a T64: run the data the firmware extracted */
                kff2_tmp_prg = kff2_write_tmp_prg(l->prg_data, l->prg_size);
                rc = kff2_tmp_prg ? autostart_autodetect(kff2_tmp_prg, NULL, 0, AUTOSTART_MODE_RUN) : -1;
            }
            break;

        case KFF2FW_LAUNCH_DISK:
            cartridge_detach_image(CARTRIDGE_KFF2);
            if (l->name[0]) {
                rc = autostart_disk(l->device, 0, l->path,
                                    strcmp(l->name, "*") == 0 ? NULL : l->name,
                                    0, AUTOSTART_MODE_RUN);
            } else {
                rc = file_system_attach_disk((unsigned int)l->device, 0, l->path);
                machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
            }
            break;

        case KFF2FW_LAUNCH_DIR:
            cartridge_detach_image(CARTRIDGE_KFF2);
            if (l->name[0]) {
                /* a file in the folder: autostart it from the host filesystem */
                rc = autostart_autodetect(l->path, NULL, 0, AUTOSTART_MODE_RUN);
            } else {
                /* mount the folder as drive */
                resources_set_string_sprintf("FSDevice%dDir", l->path, l->device ? l->device : 8);
                resources_set_int_sprintf("FileSystemDevice%d", ATTACH_DEVICE_FS, l->device ? l->device : 8);
                resources_set_int_sprintf("IECDevice%d", 1, l->device ? l->device : 8);
                machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
            }
            break;

        case KFF2FW_LAUNCH_BASIC:
        case KFF2FW_LAUNCH_KILL:
            cartridge_detach_image(CARTRIDGE_KFF2);
            machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
            break;

        default:
            rc = -1;
            break;
    }

    if (rc != 0) {
        log_error(kff2_log, "failed to start '%s', back to the menu.", l->path);
        kff2_session = 0;
        if (!kff2_attached && kff2_filename) {
            char *name = lib_strdup(kff2_filename);
            cartridge_attach_image(kff2_filetype == CARTRIDGE_FILETYPE_CRT ? CARTRIDGE_CRT : CARTRIDGE_KFF2, name);
            lib_free(name);
        }
        machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
    }

    lib_free(l);
}

static void kff2_do_reset(void *param)
{
    if (kff2_attached) {
        machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
    }
}

static void kff2_alarm_handler(CLOCK offset, void *data)
{
    int event;

    alarm_unset(kff2_alarm);
    kff2_alarm_time = CLOCK_MAX;

    if (kff2_launch == NULL) {
        kff2fw_launch_t *l = lib_malloc(sizeof(kff2fw_launch_t));
        event = kff2fw_get_event(l);
        if (event == KFF2FW_EVENT_LAUNCH) {
            kff2_launch = l;
            vsync_on_vsync_do(kff2_do_launch, NULL);
            return; /* firmware has stopped */
        }
        lib_free(l);
        if (event == KFF2FW_EVENT_RESET) {
            vsync_on_vsync_do(kff2_do_reset, NULL);
            return; /* firmware has stopped, restarted by the reset */
        }
    }

    kff2_alarm_time = maincpu_clk + KFF2_POLL_CYCLES;
    alarm_set(kff2_alarm, kff2_alarm_time);
}

static void kff2_start_firmware(void)
{
    if (!kff2_sd_dir || !*kff2_sd_dir) {
        log_warning(kff2_log, "no SD folder set (resource KFF2SDDir, option -kff2sddir).");
    }
    kff2fw_set_log(kff2_log_enabled);
    if (kff2fw_start(kff2_sd_dir ? kff2_sd_dir : "", kff2_rom, KFF2_ROM_SIZE) < 0) {
        log_error(kff2_log, "could not start firmware thread.");
        return;
    }

    if (kff2_alarm) {
        kff2_alarm_time = maincpu_clk + KFF2_POLL_CYCLES;
        alarm_set(kff2_alarm, kff2_alarm_time);
    }
}

/* ---------------------------------------------------------------------*/
/* "Menu button": called from cartridge_trigger_freeze() */

static void kff2_do_menu_button(void *param)
{
    if (!kff2_attached && kff2_filename) {
        char *name = lib_strdup(kff2_filename);
        int type = (kff2_filetype == CARTRIDGE_FILETYPE_CRT) ? CARTRIDGE_CRT : CARTRIDGE_KFF2;
        if (cartridge_attach_image(type, name) < 0) {
            log_error(kff2_log, "could not attach '%s' again.", name);
        }
        lib_free(name);
    }
    kff2_session = 0;
    machine_trigger_reset(MACHINE_RESET_MODE_RESET_CPU);
}

int kff2_menu_button(void)
{
    if (kff2_attached || (kff2_session && kff2_filename)) {
        vsync_on_vsync_do(kff2_do_menu_button, NULL);
        return 1;
    }
    return 0;
}

/* ---------------------------------------------------------------------*/

void kff2_config_init(void)
{
    kff2_set_mode(CMODE_ULTIMAX);
}

void kff2_reset(void)
{
    /* the C64 reset line also restarts the menu firmware */
    kff2_set_mode(CMODE_ULTIMAX);
    kff2_start_firmware();
}

void kff2_config_setup(uint8_t *rawcart)
{
    memcpy(kff2_rom, rawcart, KFF2_ROM_SIZE);
    memcpy(roml_banks, rawcart, 0x2000);
    memcpy(romh_banks, &rawcart[0x2000], 0x2000);
    cart_config_changed_slotmain(CMODE_ULTIMAX, CMODE_ULTIMAX, CMODE_READ);
}

static int kff2_common_attach(const char *filename)
{
    if (export_add(&export_res) < 0) {
        return -1;
    }

    if (kff2_log == LOG_DEFAULT) {
        kff2_log = log_open("KFF2");
    }

    kff2_io1_list_item = io_source_register(&kff2_io1_device);

    if (kff2_filename != filename) {
        lib_free(kff2_filename);
        kff2_filename = lib_strdup(filename);
    }

    if (kff2_alarm == NULL) {
        kff2_alarm = alarm_new(maincpu_alarm_context, "KFF2", kff2_alarm_handler, NULL);
    }

    kff2_attached = 1;
    kff2_session = 0;
    return 0;
}

int kff2_bin_attach(const char *filename, uint8_t *rawcart)
{
    if (util_file_load(filename, rawcart, KFF2_ROM_SIZE, UTIL_FILE_LOAD_SKIP_ADDRESS) < 0) {
        return -1;
    }
    kff2_filetype = CARTRIDGE_FILETYPE_BIN;
    return kff2_common_attach(filename);
}

int kff2_crt_attach(FILE *fd, uint8_t *rawcart, const char *filename)
{
    crt_chip_header_t chip;
    int i;

    memset(rawcart, 0xff, KFF2_ROM_SIZE);

    for (i = 0; i < 2; i++) {
        if (crt_read_chip_header(&chip, fd)) {
            break;
        }
        if (chip.bank != 0 ||
            (chip.start != 0x8000 && chip.start != 0xa000 && chip.start != 0xe000) ||
            chip.size == 0 || chip.size > 0x4000) {
            return -1;
        }
        if (crt_read_chip(rawcart, (chip.start == 0x8000) ? 0 : 0x2000, &chip, fd)) {
            return -1;
        }
    }
    if (i == 0) {
        return -1;
    }

    kff2_filetype = CARTRIDGE_FILETYPE_CRT;
    return kff2_common_attach(filename);
}

void kff2_detach(void)
{
    kff2fw_stop();

    if (kff2_alarm) {
        alarm_destroy(kff2_alarm);
        kff2_alarm = NULL;
        kff2_alarm_time = CLOCK_MAX;
    }

    export_remove(&export_res);
    io_source_unregister(kff2_io1_list_item);
    kff2_io1_list_item = NULL;
    kff2_attached = 0;
    /* kff2_filename is kept for the "menu button" */
}

/* ---------------------------------------------------------------------*/
/* Resources and command line */

static int set_kff2_sd_dir(const char *val, void *param)
{
    util_string_set(&kff2_sd_dir, val);
    return 0;
}

static int set_kff2_log(int val, void *param)
{
    kff2_log_enabled = val ? 1 : 0;
    kff2fw_set_log(kff2_log_enabled);
    return 0;
}

/* Attach the launcher image named by KFF2LauncherFile (raw 16KiB .bin or
   .crt), unless it is already the attached KFF2 image.  Errors are only
   logged: a missing or wrong file must not stop VICE from starting. */
static void kff2_attach_launcher(void)
{
    int type;

    if (kff2_launcher_file == NULL || *kff2_launcher_file == '\0') {
        log_warning(LOG_DEFAULT, "KFF2: enabled but no launcher image set (resource KFF2LauncherFile).");
        return;
    }
    if (!util_file_exists(kff2_launcher_file)) {
        log_error(LOG_DEFAULT, "KFF2: launcher image '%s' not found.", kff2_launcher_file);
        return;
    }
    if (kff2_attached && kff2_filename && !strcmp(kff2_filename, kff2_launcher_file)) {
        return;
    }
    type = (crt_getid(kff2_launcher_file) >= 0) ? CARTRIDGE_CRT : CARTRIDGE_KFF2;
    if (cartridge_attach_image(type, kff2_launcher_file) < 0) {
        log_error(LOG_DEFAULT, "KFF2: could not attach launcher image '%s'.", kff2_launcher_file);
    }
}

static int set_kff2_enabled(int value, void *param)
{
    int val = value ? 1 : 0;

    if (val == kff2_enabled) {
        return 0;
    }
    kff2_enabled = val;

    if (val) {
        kff2_attach_launcher();
    } else {
        /* no way back to the menu once disabled */
        kff2_session = 0;
        if (kff2_attached) {
            cartridge_detach_image(CARTRIDGE_KFF2);
        }
    }
    return 0;
}

static int set_kff2_launcher_file(const char *val, void *param)
{
    if (kff2_launcher_file != NULL && val != NULL && !strcmp(kff2_launcher_file, val)) {
        return 0;
    }
    util_string_set(&kff2_launcher_file, val);
    if (kff2_enabled) {
        kff2_attach_launcher();
    }
    return 0;
}

/* the launcher file is registered first, so that at startup it is known
   when KFF2CartridgeEnabled gets set */
static const resource_string_t resources_string[] = {
    { "KFF2LauncherFile", "", RES_EVENT_NO, NULL,
      &kff2_launcher_file, set_kff2_launcher_file, NULL },
    { "KFF2SDDir", "", RES_EVENT_NO, NULL,
      &kff2_sd_dir, set_kff2_sd_dir, NULL },
    RESOURCE_STRING_LIST_END
};

static const resource_int_t resources_int[] = {
    { "KFF2Log", 0, RES_EVENT_NO, NULL,
      &kff2_log_enabled, set_kff2_log, NULL },
    { "KFF2CartridgeEnabled", 0, RES_EVENT_STRICT, (resource_value_t)0,
      &kff2_enabled, set_kff2_enabled, NULL },
    RESOURCE_INT_LIST_END
};

int kff2_resources_init(void)
{
    if (resources_register_string(resources_string) < 0) {
        return -1;
    }
    return resources_register_int(resources_int);
}

void kff2_resources_shutdown(void)
{
    kff2fw_stop();
    kff2_remove_tmp_prg();
    lib_free(kff2_sd_dir);
    kff2_sd_dir = NULL;
    lib_free(kff2_launcher_file);
    kff2_launcher_file = NULL;
    lib_free(kff2_filename);
    kff2_filename = NULL;
}

static const cmdline_option_t cmdline_options[] =
{
    { "-kff2", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "KFF2CartridgeEnabled", (resource_value_t)1,
      NULL, "Enable the " CARTRIDGE_NAME_KFF2 " cartridge (launcher from -kff2launcher)" },
    { "+kff2", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "KFF2CartridgeEnabled", (resource_value_t)0,
      NULL, "Disable the " CARTRIDGE_NAME_KFF2 " cartridge" },
    { "-kff2launcher", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "KFF2LauncherFile", NULL,
      "<Name>", "Set the " CARTRIDGE_NAME_KFF2 " launcher image (raw 16KiB .bin or .crt)" },
    { "-kff2sddir", SET_RESOURCE, CMDLINE_ATTRIB_NEED_ARGS,
      NULL, NULL, "KFF2SDDir", NULL,
      "<Name>", "Set the folder used as SD card by the " CARTRIDGE_NAME_KFF2 " cartridge" },
    { "-kff2log", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "KFF2Log", (resource_value_t)1,
      NULL, "Enable " CARTRIDGE_NAME_KFF2 " firmware log on stderr" },
    { "+kff2log", SET_RESOURCE, CMDLINE_ATTRIB_NONE,
      NULL, NULL, "KFF2Log", (resource_value_t)0,
      NULL, "Disable " CARTRIDGE_NAME_KFF2 " firmware log" },
    CMDLINE_LIST_END
};

int kff2_cmdline_options_init(void)
{
    return cmdline_register_options(cmdline_options);
}

/* ---------------------------------------------------------------------*/
/* Snapshots: only the ROM and the mode are saved.  The firmware state (menu
   position, data buffer) is not, after loading the menu restarts. */

#define CART_DUMP_VER_MAJOR   0
#define CART_DUMP_VER_MINOR   1
#define SNAP_MODULE_NAME  "CARTKFF2"

int kff2_snapshot_write_module(snapshot_t *s)
{
    snapshot_module_t *m;

    m = snapshot_module_create(s, SNAP_MODULE_NAME, CART_DUMP_VER_MAJOR, CART_DUMP_VER_MINOR);
    if (m == NULL) {
        return -1;
    }

    if (0
        || (SMW_B(m, (uint8_t)kff2_mode) < 0)
        || (SMW_BA(m, kff2_rom, KFF2_ROM_SIZE) < 0)) {
        snapshot_module_close(m);
        return -1;
    }

    return snapshot_module_close(m);
}

int kff2_snapshot_read_module(snapshot_t *s)
{
    uint8_t vmajor, vminor, mode;
    snapshot_module_t *m;

    m = snapshot_module_open(s, SNAP_MODULE_NAME, &vmajor, &vminor);
    if (m == NULL) {
        return -1;
    }

    if (snapshot_version_is_bigger(vmajor, vminor, CART_DUMP_VER_MAJOR, CART_DUMP_VER_MINOR)) {
        snapshot_set_error(SNAPSHOT_MODULE_HIGHER_VERSION);
        goto fail;
    }

    if (0
        || (SMR_B(m, &mode) < 0)
        || (SMR_BA(m, kff2_rom, KFF2_ROM_SIZE) < 0)) {
        goto fail;
    }

    snapshot_module_close(m);

    memcpy(roml_banks, kff2_rom, 0x2000);
    memcpy(romh_banks, &kff2_rom[0x2000], 0x2000);

    if (kff2_common_attach(kff2_filename ? kff2_filename : "dummy") < 0) {
        return -1;
    }
    kff2_set_mode(mode);
    kff2_start_firmware();
    return 0;

fail:
    snapshot_module_close(m);
    return -1;
}

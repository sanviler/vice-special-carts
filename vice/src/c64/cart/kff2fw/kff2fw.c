/*
 * kff2fw.c - Host port of the Kung Fu Flash 2 firmware (menu side).
 *
 * Single translation unit, like firmware/main.c: the unmodified portable
 * firmware sources in ./firmware are included, the STM32 specific parts are
 * replaced by the files in ./host.
 *
 * The firmware (menu, SD browser, loaders) is
 *   Copyright (c) 2019-2024 Kim Jorgensen, zlib style license, see
 *   firmware/LICENSE.KFF2.  Those files are unmodified copies.
 *
 * Host glue: part of the KFF2 host port for VICE (GPL v2 or later,
 * see kff2fw.h).
 */

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <setjmp.h>
#include <time.h>
#include <pthread.h>

#include "kff2fw.h"
#include "kff2fw_os.h"

/* Firmware log level (see firmware/print.h).  Output only goes to stderr
   when enabled with kff2fw_set_log(). */
#ifndef VERB
#define VERB 3  /* warnings */
#endif

/* The firmware sources are used unmodified; silence what they trigger with
   VICE's warning flags (helpers not used on the host, shadowing etc.) */
#if defined(__GNUC__)
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wsign-compare"
#pragma GCC diagnostic ignored "-Wmissing-prototypes"
#pragma GCC diagnostic ignored "-Wformat-truncation"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif

#include "firmware/common.h"
#include "host/ff_host.h"
#include "firmware/commands.h"
#include "firmware/file_types.h"
/* Drop the STM32 linker sections of the big buffers so they end up in .bss */
#define __section__(x) __unused__
#include "firmware/memory.c"
#undef __section__
#include "host/hal_host.c"
#include "firmware/print.c"
#include "firmware/filesystem.c"
#include "firmware/file_types.c"
#include "host/cartridge_host.c"
#include "firmware/commands.c"
#include "firmware/disk_drive.h"
#include "firmware/menu.c"
#include "host/ff_host.c"

/* ------------------------------------------------------------------------- */
/* Events to the emulator */

static pthread_mutex_t host_event_mutex = PTHREAD_MUTEX_INITIALIZER;
static int host_event = KFF2FW_EVENT_NONE;
static kff2fw_launch_t host_launch;

static void host_post_event(int event)
{
    pthread_mutex_lock(&host_event_mutex);
    host_event = event;
    pthread_mutex_unlock(&host_event_mutex);
}

/* ------------------------------------------------------------------------- */
/* Firmware main loop on the host */

/* Text reader requested: show it after the next restart (the real firmware
   does it right after resetting the C64 into the launcher). */
static bool host_pending_txt;

static bool host_file_path(char *out, const char *file)
{
    char path[KFF2FW_PATH_MAX];

    if (file && file[0]) {
        if (strcmp(cfg_file.path, "/") == 0 || !cfg_file.path[0]) {
            snprintf(path, sizeof(path), "/%s", file);
        } else {
            snprintf(path, sizeof(path), "%s/%s", cfg_file.path, file);
        }
    } else {
        snprintf(path, sizeof(path), "%s", cfg_file.path[0] ? cfg_file.path : "/");
    }

    return ff_host_path(path, out, KFF2FW_PATH_MAX);
}

static void host_launch_basic(int type)
{
    memset(&host_launch, 0, sizeof(host_launch));
    host_launch.type = type;
}

static bool host_prepare_crt(void)
{
    if (!crt_is_supported(cfg_file.crt.type) || !cfg_file.file[0]) {
        return false;
    }

    memset(&host_launch, 0, sizeof(host_launch));
    if (!host_file_path(host_launch.path, cfg_file.file)) {
        return false;
    }

    host_launch.type = (cfg_file.crt.flags & CRT_FLAG_ROM) ? KFF2FW_LAUNCH_ROM : KFF2FW_LAUNCH_CRT;
    host_launch.crt_type = cfg_file.crt.type;
    host_launch.exrom = cfg_file.crt.exrom;
    host_launch.game = cfg_file.crt.game;
    host_launch.c128 = (cfg_file.crt.type & CRT_C128_CARTRIDGE) ? 1 : 0;
    return true;
}

static bool host_prepare_prg(void)
{
    char name[64];
    u16 size;

    memset(&host_launch, 0, sizeof(host_launch));
    size = load_prg(name);     /* loads into dat_buf, like the real firmware */
    if (!size) {
        return false;
    }

    host_launch.type = KFF2FW_LAUNCH_PRG;
    memcpy(host_launch.prg_data, dat_buf, size);
    host_launch.prg_size = size;
    host_launch.prg_mode = cfg_file.img.mode;
    snprintf(host_launch.name, sizeof(host_launch.name), "%s", name);
    host_file_path(host_launch.path, cfg_file.file);
    return true;
}

/* Mirrors load_disk() in firmware/loader.c, but produces a launch request
   instead of BASIC commands for the KFF disk emulation. */
static bool host_prepare_disk(void)
{
    memset(&host_launch, 0, sizeof(host_launch));
    host_launch.device = device_number_d64();

    if (!chdir_last()) {
        return false;
    }

    if (cfg_file.img.mode == DISK_MODE_D64) {
        D64_STATE *state = d64_open_image(cfg_file.file);
        if (!state) {
            return false;
        }

        host_launch.type = KFF2FW_LAUNCH_DISK;
        host_file_path(host_launch.path, cfg_file.file);

        if (cfg_file.img.element == ELEMENT_NOT_SELECTED) {
            if (autostart_d64()) {
                strcpy(host_launch.name, "*");
            }
        } else if (cfg_file.img.element < 2) {
            strcpy(host_launch.name, "*");
        } else {
            D64_DIR_ENTRY *entry = d64_find_element(state, cfg_file.img.element);
            if (!entry) {
                return false;
            }
            d64_sanitize_filename(scratch_buf, entry);
            snprintf(host_launch.name, sizeof(host_launch.name), "%s", scratch_buf);
        }
        d64_close(&state->image);
    } else if (cfg_file.file[0]) {  /* DISK_MODE_FS */
        FILINFO file_info;
        if (!file_stat(cfg_file.file, &file_info)) {
            return false;
        }

        host_launch.type = KFF2FW_LAUNCH_DIR;
        if (get_file_type(&file_info) == FILE_DIR) {
            host_file_path(host_launch.path, cfg_file.file);
        } else {
            /* Path of the file itself; the emulator autostarts it and
               uses its folder as disk drive */
            host_file_path(host_launch.path, cfg_file.file);
            snprintf(host_launch.name, sizeof(host_launch.name), "%s",
                     basic_get_filename(&file_info));
        }
    } else {
        host_launch.type = KFF2FW_LAUNCH_DIR;
        host_file_path(host_launch.path, NULL);
    }

    return true;
}

/* Replaces c64_set_mode() and the rest of main() after menu_loop() */
NO_RETURN host_boot(void)
{
    bool ok = false;

    // Disable VIC-II output (the launcher blanks the screen and waits for reset)
    c64_interface_sync();
    c64_send_command(CMD_WAIT_RESET);

    switch (cfg_file.boot_type) {
        case CFG_CRT:
            ok = host_prepare_crt();
            break;

        case CFG_PRG:
            ok = host_prepare_prg();
            break;

        case CFG_DISK:
            ok = host_prepare_disk();
            break;

        case CFG_TXT:
            host_pending_txt = true;
            system_restart();
            break;

        case CFG_BASIC:
        case CFG_BASIC_C128:
            host_launch_basic(KFF2FW_LAUNCH_BASIC);
            host_launch.c128 = cfg_file.boot_type == CFG_BASIC_C128;
            ok = true;
            break;

        case CFG_KILL:
            host_launch_basic(KFF2FW_LAUNCH_KILL);
            ok = true;
            break;

        default:    /* CFG_USB, CFG_DIAG, CFG_NONE: not available on host */
            break;
    }

    if (!ok) {
        wrn("Boot type %u failed", cfg_file.boot_type);
        restart_to_menu();
    }

    log("Launch type %d: %s", host_launch.type, host_launch.path);
    host_post_event(KFF2FW_EVENT_LAUNCH);
    host_exit();
}

static void host_main(void)
{
    if (!mount_sd_card()) {
        c64_send_message("SD card folder not found.\r\n\r\n"
                         "Set the KFF2 SD folder in the\r\n"
                         "emulator settings and reset.");
        while (true) {
            delay_ms(100);  /* until the emulator stops us */
        }
    }

    load_cfg();

    if (host_pending_txt) {
        host_pending_txt = false;
        if (load_txt()) {
            start_text_reader();
        }
        restart_to_menu();
    }

    /* The host always starts in the menu (no auto boot of the last selection) */
    invalidate_menu_signature();
    menu_button_enable();

    menu_loop();
    host_boot();
}

/* ------------------------------------------------------------------------- */
/* Thread handling */

static pthread_t host_thread;
static bool host_thread_running;

static void *host_thread_main(void *arg)
{
    if (setjmp(host_exit_jmp) == 0) {
        host_main();
    }
    return NULL;
}

int kff2fw_start(const char *sd_root, const uint8_t *launcher, unsigned int launcher_size)
{
    kff2fw_stop();

    if (launcher && launcher_size) {
        if (launcher_size > 16 * 1024) {
            launcher_size = 16 * 1024;
        }
        memset(CRT_LAUNCHER, 0xff, 16 * 1024);
        memcpy(CRT_LAUNCHER, launcher, launcher_size);
    }
    crt_ptr = CRT_LAUNCHER;

    ff_set_root(sd_root ? sd_root : "");

    pthread_mutex_lock(&host_event_mutex);
    host_event = KFF2FW_EVENT_NONE;
    pthread_mutex_unlock(&host_event_mutex);

    /* c64_launcher_mode(): registers are valid before the C64 leaves reset */
    kff_init();

    host_stop_request = 0;
    host_interface_active = true;
    if (pthread_create(&host_thread, NULL, host_thread_main, NULL) != 0) {
        return -1;
    }
    host_thread_running = true;
    return 0;
}

void kff2fw_stop(void)
{
    if (host_thread_running) {
        host_stop_request = 1;
        pthread_join(host_thread, NULL);
        host_thread_running = false;
    }
}

int kff2fw_get_event(kff2fw_launch_t *launch)
{
    int event;

    pthread_mutex_lock(&host_event_mutex);
    event = host_event;
    host_event = KFF2FW_EVENT_NONE;
    pthread_mutex_unlock(&host_event_mutex);

    if (event == KFF2FW_EVENT_LAUNCH) {
        /* The firmware thread has finished; wait for it so the launch data is stable */
        kff2fw_stop();
        if (launch) {
            memcpy(launch, &host_launch, sizeof(host_launch));
        }
    } else if (event == KFF2FW_EVENT_RESET) {
        kff2fw_stop();
    }
    return event;
}

void kff2fw_set_log(int enable)
{
    host_log_enabled = enable;
}

/* ------------------------------------------------------------------------- */
/* IO1 bus access (from kff_read_handler()/kff_write_handler() in kff.c) */

uint8_t kff2fw_io1_read(uint8_t reg)
{
    uint8_t value;

    if (reg == 0x00) {  // $de00 Data register
        value = KFF_BUF[KFF_READ_PTR];
        KFF_READ_PTR = (u16)(KFF_READ_PTR + 1);
    } else {            // RAM at rest of $de00-$deff
        value = KFF_RAM[reg];
    }
    __sync_synchronize();
    return value;
}

uint8_t kff2fw_io1_peek(uint8_t reg)
{
    if (reg == 0x00) {
        return KFF_BUF[KFF_READ_PTR];
    }
    return KFF_RAM[reg];
}

void kff2fw_io1_store(uint8_t reg, uint8_t value)
{
    if (reg == 0x00) {          // $de00 Data register
        KFF_BUF[KFF_WRITE_PTR] = value;
        KFF_WRITE_PTR = (u16)(KFF_WRITE_PTR + 1);
    } else if (reg != 0x02) {   // RAM at rest of $de00-$deff ($de02 is control)
        KFF_RAM[reg] = value;
    }
    __sync_synchronize();
}

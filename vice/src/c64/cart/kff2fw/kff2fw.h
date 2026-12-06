/*
 * kff2fw.h - Host port of the Kung Fu Flash 2 firmware (menu side).
 *
 * Written by
 *  Claude (Anthropic) for the KFF2-on-VICE project
 *
 * The Kung Fu Flash 2 firmware normally runs on an STM32H7 that sits on the
 * cartridge port.  This module runs the portable part of that firmware
 * (menu, SD card browser, CRT/PRG/D64/T64 loaders) in a host thread and lets
 * the emulator talk to it through the same IO1 registers the real cartridge
 * exposes.  The "SD card" is a folder on the host computer.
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

#ifndef VICE_KFF2FW_H
#define VICE_KFF2FW_H

#include <stdint.h>

/* Event codes returned by kff2fw_get_event() */
#define KFF2FW_EVENT_NONE    0  /* nothing to do */
#define KFF2FW_EVENT_RESET   1  /* reset the C64 and restart the firmware (KFF2 stays in) */
#define KFF2FW_EVENT_LAUNCH  2  /* the user picked something to run, see kff2fw_launch_t */

/* Launch types */
#define KFF2FW_LAUNCH_CRT    1  /* attach .crt file (path) */
#define KFF2FW_LAUNCH_ROM    2  /* attach raw ROM (path), mode from exrom/game */
#define KFF2FW_LAUNCH_PRG    3  /* run PRG data loaded by the firmware (prg_data/prg_size) */
#define KFF2FW_LAUNCH_DISK   4  /* attach disk image (path) to device, optional autostart of name */
#define KFF2FW_LAUNCH_DIR    5  /* use host directory (path) as filesystem device, optional autostart */
#define KFF2FW_LAUNCH_BASIC  6  /* remove cartridge, reset to BASIC */
#define KFF2FW_LAUNCH_KILL   7  /* remove cartridge completely, reset */

#define KFF2FW_PATH_MAX 1280

typedef struct kff2fw_launch_s {
    int type;                       /* KFF2FW_LAUNCH_xxx */
    char path[KFF2FW_PATH_MAX];     /* absolute host path (CRT, ROM, PRG source, D64, dir) */
    char name[64];                  /* program name for autostart (PETSCII-ish, as KFF would type it), "" = none */
    int crt_type;                   /* CRT hardware type (from header) */
    int exrom;                      /* EXROM line for raw ROM */
    int game;                       /* GAME line for raw ROM */
    int device;                     /* drive number for disk launches (8-11) */
    int c128;                       /* C128 cartridge / mode requested */
    int prg_mode;                   /* PRG source: 0 PRG, 1 P00, 2 D64, 3 T64 (firmware CFG_PRG_MODE) */
    uint8_t prg_data[65536];        /* PRG incl. load address */
    unsigned int prg_size;
} kff2fw_launch_t;

/* (Re)start the firmware thread.  sd_root is the host folder used as SD card,
   launcher points to the 16KiB launcher image (used for the EAPI copy).
   Initialises the KFF registers ($de09 ID etc.) before returning.
   Returns 0 on success. */
extern int kff2fw_start(const char *sd_root, const uint8_t *launcher, unsigned int launcher_size);

/* Stop the firmware thread (blocks until it has exited). */
extern void kff2fw_stop(void);

/* IO1 access ($de00-$deff), reg = address & 0xff.  $de02 (control) is
   handled by the emulator side, the firmware never sees it. */
extern uint8_t kff2fw_io1_read(uint8_t reg);
extern uint8_t kff2fw_io1_peek(uint8_t reg);
extern void kff2fw_io1_store(uint8_t reg, uint8_t value);

/* Fetch a pending event (non blocking).  For KFF2FW_EVENT_LAUNCH the
   details are copied to *launch.  Must be called from the emulation thread. */
extern int kff2fw_get_event(kff2fw_launch_t *launch);

/* Enable/disable firmware log output on stderr. */
extern void kff2fw_set_log(int enable);

#endif

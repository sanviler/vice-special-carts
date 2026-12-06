/*
 * kff2.h - Cartridge handling, Kung Fu Flash 2 cartridge.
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

#ifndef VICE_KFF2_H
#define VICE_KFF2_H

#include <stdio.h>

#include "types.h"

struct snapshot_s;

extern int kff2_resources_init(void);
extern void kff2_resources_shutdown(void);
extern int kff2_cmdline_options_init(void);

extern void kff2_config_init(void);
extern void kff2_config_setup(uint8_t *rawcart);
extern void kff2_reset(void);
extern int kff2_bin_attach(const char *filename, uint8_t *rawcart);
extern int kff2_crt_attach(FILE *fd, uint8_t *rawcart, const char *filename);
extern void kff2_detach(void);

/* "menu button": returns 1 if handled (KFF2 attached or something was
   launched from its menu), 0 to let the normal freeze happen */
extern int kff2_menu_button(void);

extern int kff2_snapshot_write_module(struct snapshot_s *s);
extern int kff2_snapshot_read_module(struct snapshot_s *s);

#endif

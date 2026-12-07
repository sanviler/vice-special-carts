/*
 * backbit.h - Cartridge handling, BackBit cartridge.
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

#ifndef VICE_BACKBIT_H
#define VICE_BACKBIT_H

#include "types.h"

struct snapshot_s;

extern int backbit_resources_init(void);
extern void backbit_resources_shutdown(void);
extern int backbit_cmdline_options_init(void);

extern void backbit_config_init(void);
extern void backbit_config_setup(uint8_t *rawcart);
extern void backbit_reset(void);
extern void backbit_powerup(void);
extern int backbit_bin_attach(const char *filename, uint8_t *rawcart);
extern void backbit_detach(void);

extern uint8_t backbit_roml_read(uint16_t addr);
extern uint8_t backbit_romh_read(uint16_t addr);
extern void backbit_roml_store(uint16_t addr, uint8_t value);
extern void backbit_romh_store(uint16_t addr, uint8_t value);

/* menu button: returns 1 if handled */
extern int backbit_menu_button(void);

extern int backbit_snapshot_write_module(struct snapshot_s *s);
extern int backbit_snapshot_read_module(struct snapshot_s *s);

#endif

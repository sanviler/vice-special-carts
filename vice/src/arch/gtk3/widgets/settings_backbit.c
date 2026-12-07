/** \file   settings_backbit.c
 * \brief   Settings widget to control BackBit resources
 */

/*
 * $VICERES BackBitCartridgeEnabled x64 x64sc xscpu64 x128
 * $VICERES BackBitFirmwareFile     x64 x64sc xscpu64 x128
 * $VICERES BackBitSDImage          x64 x64sc xscpu64 x128
 * $VICERES BackBitEEPROM           x64 x64sc xscpu64 x128
 * $VICERES BackBitLog              x64 x64sc xscpu64 x128
 */

/*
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

#include <gtk/gtk.h>

#include "cartridge.h"
#include "vice_gtk3.h"

#include "settings_backbit.h"


/** \brief  File name patterns for the firmware */
static const char *firmware_patterns[] = { "*.hex", NULL };

/** \brief  File name patterns for the SD card image */
static const char *sd_patterns[] = { "*.img", "*.ima", "*.bin", NULL };


/** \brief  Add a label and a resource file chooser to \a grid
 *
 * \param[in]   grid        grid
 * \param[in]   row         row in \a grid
 * \param[in]   text        label text
 * \param[in]   resource    resource name
 * \param[in]   action      file chooser action
 * \param[in]   title       dialog title
 * \param[in]   filter      filter name (NULL: no filter)
 * \param[in]   patterns    filter patterns
 */
static void add_file_row(GtkWidget *grid, int row, const char *text,
                         const char *resource, GtkFileChooserAction action,
                         const char *title, const char *filter,
                         const char **patterns)
{
    GtkWidget *label;
    GtkWidget *chooser;

    label = gtk_label_new(text);
    gtk_widget_set_halign(label, GTK_ALIGN_START);
    chooser = vice_gtk3_resource_filechooser_new(resource, action);
    vice_gtk3_resource_filechooser_set_custom_title(chooser, title);
    if (filter != NULL) {
        vice_gtk3_resource_filechooser_set_filter(chooser, filter, patterns, TRUE);
    }
    gtk_widget_set_hexpand(chooser, TRUE);
    gtk_grid_attach(GTK_GRID(grid), label, 0, row, 1, 1);
    gtk_grid_attach(GTK_GRID(grid), chooser, 1, row, 1, 1);
}


/** \brief  Create BackBit widget
 *
 * Enable checkbox and firmware file, SD card image, EEPROM file and
 * firmware log level.
 *
 * \param[in]   parent  parent widget (unused)
 *
 * \return  GtkGrid
 */
GtkWidget *settings_backbit_widget_create(GtkWidget *parent)
{
    GtkWidget *grid;
    GtkWidget *header;
    GtkWidget *enable;
    GtkWidget *label;
    GtkWidget *loglevel;
    GtkWidget *help;
    int        row = 0;

    grid = gtk_grid_new();
    gtk_grid_set_column_spacing(GTK_GRID(grid), 8);
    gtk_grid_set_row_spacing(GTK_GRID(grid), 8);

    header = gtk_label_new(NULL);
    gtk_label_set_markup(GTK_LABEL(header), "<b>" CARTRIDGE_NAME_BACKBIT "</b>");
    gtk_widget_set_halign(header, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), header, 0, row++, 2, 1);

    enable = vice_gtk3_resource_check_button_new("BackBitCartridgeEnabled",
                                                 "Enable " CARTRIDGE_NAME_BACKBIT " cartridge");
    gtk_grid_attach(GTK_GRID(grid), enable, 0, row++, 2, 1);

    add_file_row(grid, row++, "Firmware", "BackBitFirmwareFile",
                 GTK_FILE_CHOOSER_ACTION_OPEN,
                 "Select the BackBit firmware (BackBit-C64-x.y.z.hex)",
                 "BackBit firmware (Intel HEX)", firmware_patterns);
    add_file_row(grid, row++, "SD card image", "BackBitSDImage",
                 GTK_FILE_CHOOSER_ACTION_OPEN,
                 "Select the SD card image (FAT32)",
                 "SD card image", sd_patterns);
    add_file_row(grid, row++, "Settings (EEPROM) file", "BackBitEEPROM",
                 GTK_FILE_CHOOSER_ACTION_SAVE,
                 "Select the file that keeps the BackBit settings",
                 NULL, NULL);

    label = gtk_label_new("Firmware log level");
    gtk_widget_set_halign(label, GTK_ALIGN_START);
    loglevel = vice_gtk3_resource_spin_int_new("BackBitLog", 0, 3, 1);
    gtk_widget_set_halign(loglevel, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), label, 0, row, 1, 1);
    gtk_grid_attach(GTK_GRID(grid), loglevel, 1, row++, 1, 1);

    help = gtk_label_new(
            "Enabling the cartridge (or choosing a firmware while it is enabled)\n"
            "attaches it and resets the C64. Save the settings to have it\n"
            "attached at every start.\n"
            "The firmware is not included with VICE: use the .hex file from\n"
            "the BackBit firmware update package.\n"
            "Use \"Cartridge freeze\" as the BackBit menu button.");
    gtk_widget_set_halign(help, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), help, 0, row++, 2, 1);

    gtk_widget_show_all(grid);
    return grid;
}

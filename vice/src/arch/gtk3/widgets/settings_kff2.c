/** \file   settings_kff2.c
 * \brief   Settings widget to control Kung Fu Flash 2 resources
 */

/*
 * $VICERES KFF2CartridgeEnabled    x64 x64sc xscpu64 x128
 * $VICERES KFF2LauncherFile        x64 x64sc xscpu64 x128
 * $VICERES KFF2SDDir               x64 x64sc xscpu64 x128
 * $VICERES KFF2Log                 x64 x64sc xscpu64 x128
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

#include "settings_kff2.h"


/** \brief  File name patterns for the launcher image */
static const char *launcher_patterns[] = { "*.bin", "*.crt", "*.rom", NULL };


/** \brief  Create Kung Fu Flash 2 widget
 *
 * Enable checkbox and launcher image (persistent: resources
 * KFF2CartridgeEnabled and KFF2LauncherFile), SD card folder and firmware log.
 *
 * \param[in]   parent  parent widget (unused)
 *
 * \return  GtkGrid
 */
GtkWidget *settings_kff2_widget_create(GtkWidget *parent)
{
    GtkWidget *grid;
    GtkWidget *header;
    GtkWidget *enable;
    GtkWidget *label;
    GtkWidget *launcher;
    GtkWidget *sddir;
    GtkWidget *logcheck;
    GtkWidget *help;
    int        row = 0;

    grid = gtk_grid_new();
    gtk_grid_set_column_spacing(GTK_GRID(grid), 8);
    gtk_grid_set_row_spacing(GTK_GRID(grid), 8);

    header = gtk_label_new(NULL);
    gtk_label_set_markup(GTK_LABEL(header), "<b>" CARTRIDGE_NAME_KFF2 "</b>");
    gtk_widget_set_halign(header, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), header, 0, row++, 2, 1);

    enable = vice_gtk3_resource_check_button_new("KFF2CartridgeEnabled",
                                                 "Enable " CARTRIDGE_NAME_KFF2 " cartridge");
    gtk_grid_attach(GTK_GRID(grid), enable, 0, row++, 2, 1);

    label = gtk_label_new("Launcher image");
    gtk_widget_set_halign(label, GTK_ALIGN_START);
    launcher = vice_gtk3_resource_filechooser_new("KFF2LauncherFile",
                                                  GTK_FILE_CHOOSER_ACTION_OPEN);
    vice_gtk3_resource_filechooser_set_custom_title(launcher,
            "Select the KFF2 launcher image (16KiB .bin or .crt)");
    vice_gtk3_resource_filechooser_set_filter(launcher,
                                              "KFF2 launcher image",
                                              launcher_patterns,
                                              TRUE);
    gtk_widget_set_hexpand(launcher, TRUE);
    gtk_grid_attach(GTK_GRID(grid), label, 0, row, 1, 1);
    gtk_grid_attach(GTK_GRID(grid), launcher, 1, row++, 1, 1);

    label = gtk_label_new("SD card folder");
    gtk_widget_set_halign(label, GTK_ALIGN_START);
    sddir = vice_gtk3_resource_filechooser_new("KFF2SDDir",
                                               GTK_FILE_CHOOSER_ACTION_SELECT_FOLDER);
    vice_gtk3_resource_filechooser_set_custom_title(sddir,
            "Select the folder used as KFF2 SD card");
    gtk_widget_set_hexpand(sddir, TRUE);
    gtk_grid_attach(GTK_GRID(grid), label, 0, row, 1, 1);
    gtk_grid_attach(GTK_GRID(grid), sddir, 1, row++, 1, 1);

    logcheck = vice_gtk3_resource_check_button_new("KFF2Log",
                                                   "Firmware log on stderr");
    gtk_grid_attach(GTK_GRID(grid), logcheck, 0, row++, 2, 1);

    help = gtk_label_new(
            "Enabling the cartridge (or choosing a launcher image while it is\n"
            "enabled) attaches it and resets the C64. Save the settings to have\n"
            "it attached at every start.\n"
            "The SD card folder is read when the C64 is reset.\n"
            "Use \"Cartridge freeze\" as the KFF2 menu button.");
    gtk_widget_set_halign(help, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), help, 0, row++, 2, 1);

    gtk_widget_show_all(grid);
    return grid;
}

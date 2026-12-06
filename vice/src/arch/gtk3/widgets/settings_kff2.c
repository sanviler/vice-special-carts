/** \file   settings_kff2.c
 * \brief   Settings widget to control Kung Fu Flash 2 resources
 */

/*
 * $VICERES KFF2SDDir       x64 x64sc xscpu64 x128
 * $VICERES KFF2Log         x64 x64sc xscpu64 x128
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


/** \brief  Create Kung Fu Flash 2 widget
 *
 * Launcher image (attach/detach), SD card folder and firmware log.
 *
 * \param[in]   parent  parent widget (unused)
 *
 * \return  GtkGrid
 */
GtkWidget *settings_kff2_widget_create(GtkWidget *parent)
{
    GtkWidget *grid;
    GtkWidget *image;
    GtkWidget *label;
    GtkWidget *sddir;
    GtkWidget *logcheck;
    GtkWidget *help;

    grid = gtk_grid_new();
    gtk_grid_set_column_spacing(GTK_GRID(grid), 8);
    gtk_grid_set_row_spacing(GTK_GRID(grid), 8);

    image = cart_image_widget_new(CARTRIDGE_KFF2,
                                  CARTRIDGE_NAME_KFF2,
                                  CART_IMAGE_PRIMARY,
                                  "launcher",
                                  NULL,
                                  FALSE,
                                  FALSE);
    gtk_grid_attach(GTK_GRID(grid), image, 0, 0, 2, 1);

    label = gtk_label_new("SD card folder");
    gtk_widget_set_halign(label, GTK_ALIGN_START);
    sddir = vice_gtk3_resource_filechooser_new("KFF2SDDir",
                                               GTK_FILE_CHOOSER_ACTION_SELECT_FOLDER);
    vice_gtk3_resource_filechooser_set_custom_title(sddir,
                                                    "Select the folder used as KFF2 SD card");
    gtk_widget_set_hexpand(sddir, TRUE);
    gtk_grid_attach(GTK_GRID(grid), label, 0, 1, 1, 1);
    gtk_grid_attach(GTK_GRID(grid), sddir, 1, 1, 1, 1);

    logcheck = vice_gtk3_resource_check_button_new("KFF2Log",
                                                   "Firmware log on stderr");
    gtk_grid_attach(GTK_GRID(grid), logcheck, 0, 2, 2, 1);

    help = gtk_label_new("The SD card folder is read when the C64 is reset.\n"
                         "Use \"Cartridge freeze\" as the KFF2 menu button.");
    gtk_widget_set_halign(help, GTK_ALIGN_START);
    gtk_grid_attach(GTK_GRID(grid), help, 0, 3, 2, 1);

    gtk_widget_show_all(grid);
    return grid;
}

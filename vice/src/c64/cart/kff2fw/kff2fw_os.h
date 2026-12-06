/*
 * kff2fw_os.h - OS helpers for the KFF2 host port (kept out of the firmware
 *               translation unit to avoid name clashes, e.g. POSIX DIR).
 *
 * Part of the KFF2 host port for VICE (GPL v2 or later, see kff2fw.h).
 */

#ifndef VICE_KFF2FW_OS_H
#define VICE_KFF2FW_OS_H

#include <stdint.h>
#include <stdio.h>

typedef struct kff2fw_dirent_s {
    char *name;
    uint32_t size;
    int is_dir;
    int hidden;
    unsigned short fdate;
    unsigned short ftime;
} kff2fw_dirent_t;

/* List a directory, sorted (directories first, then case-insensitive by name).
   "." and ".." are left out.  Returns number of entries or -1 on error. */
extern int kff2fw_os_list(const char *path, kff2fw_dirent_t **entries);
extern void kff2fw_os_free_list(kff2fw_dirent_t *entries, int count);

/* 0 = ok, -1 = not found */
extern int kff2fw_os_stat(const char *path, kff2fw_dirent_t *info);

extern int kff2fw_os_truncate(FILE *fp);
extern void kff2fw_os_sleep_us(unsigned int us);

#endif

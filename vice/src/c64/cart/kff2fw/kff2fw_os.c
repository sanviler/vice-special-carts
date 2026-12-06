/*
 * kff2fw_os.c - OS helpers for the KFF2 host port.
 *
 * Part of the KFF2 host port for VICE (GPL v2 or later, see kff2fw.h).
 */

#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <dirent.h>
#include <time.h>

#ifdef _WIN32
#include <windows.h>
#include <io.h>
#else
#include <unistd.h>
#endif

#include "kff2fw_os.h"

static int ci_cmp(const char *a, const char *b)
{
    while (*a && *b) {
        int ca = (unsigned char)*a, cb = (unsigned char)*b;
        if (ca >= 'A' && ca <= 'Z') {
            ca += 32;
        }
        if (cb >= 'A' && cb <= 'Z') {
            cb += 32;
        }
        if (ca != cb) {
            return ca - cb;
        }
        a++;
        b++;
    }
    return (unsigned char)*a - (unsigned char)*b;
}

static int entry_cmp(const void *pa, const void *pb)
{
    const kff2fw_dirent_t *a = pa, *b = pb;

    if (a->is_dir != b->is_dir) {
        return b->is_dir - a->is_dir;
    }
    return ci_cmp(a->name, b->name);
}

static void fill_time(kff2fw_dirent_t *e, time_t t)
{
    struct tm *tm = localtime(&t);
    if (tm && tm->tm_year >= 80) {
        e->fdate = (unsigned short)(((tm->tm_year - 80) << 9) | ((tm->tm_mon + 1) << 5) | tm->tm_mday);
        e->ftime = (unsigned short)((tm->tm_hour << 11) | (tm->tm_min << 5) | (tm->tm_sec / 2));
    } else {
        e->fdate = 0;
        e->ftime = 0;
    }
}

int kff2fw_os_stat(const char *path, kff2fw_dirent_t *info)
{
    struct stat st;

    if (stat(path, &st) != 0) {
        return -1;
    }
    info->is_dir = S_ISDIR(st.st_mode) ? 1 : 0;
    info->size = info->is_dir ? 0 : (uint32_t)st.st_size;
    info->hidden = 0;
#ifdef _WIN32
    {
        DWORD attr = GetFileAttributesA(path);
        if (attr != INVALID_FILE_ATTRIBUTES && (attr & (FILE_ATTRIBUTE_HIDDEN|FILE_ATTRIBUTE_SYSTEM))) {
            info->hidden = 1;
        }
    }
#endif
    fill_time(info, st.st_mtime);
    return 0;
}

int kff2fw_os_list(const char *path, kff2fw_dirent_t **entries)
{
    DIR *d;
    struct dirent *de;
    int count = 0, alloc = 64;
    kff2fw_dirent_t *list;
    size_t plen = strlen(path);

    d = opendir(path);
    if (d == NULL) {
        *entries = NULL;
        return -1;
    }

    list = malloc(sizeof(kff2fw_dirent_t) * alloc);
    while ((de = readdir(d)) != NULL) {
        char *full;
        kff2fw_dirent_t e;

        if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) {
            continue;
        }

        full = malloc(plen + strlen(de->d_name) + 2);
        strcpy(full, path);
        if (plen && path[plen - 1] != '/' && path[plen - 1] != '\\') {
            strcat(full, "/");
        }
        strcat(full, de->d_name);
        if (kff2fw_os_stat(full, &e) != 0) {
            free(full);
            continue;
        }
        free(full);

        if (count == alloc) {
            alloc *= 2;
            list = realloc(list, sizeof(kff2fw_dirent_t) * alloc);
        }
        e.name = strdup(de->d_name);
        list[count++] = e;
    }
    closedir(d);

    qsort(list, count, sizeof(kff2fw_dirent_t), entry_cmp);
    *entries = list;
    return count;
}

void kff2fw_os_free_list(kff2fw_dirent_t *entries, int count)
{
    int i;

    if (entries == NULL) {
        return;
    }
    for (i = 0; i < count; i++) {
        free(entries[i].name);
    }
    free(entries);
}

int kff2fw_os_truncate(FILE *fp)
{
    long pos;

    fflush(fp);
    pos = ftell(fp);
    if (pos < 0) {
        return -1;
    }
#ifdef _WIN32
    return _chsize(_fileno(fp), pos);
#else
    return ftruncate(fileno(fp), (off_t)pos);
#endif
}

void kff2fw_os_sleep_us(unsigned int us)
{
#ifdef _WIN32
    Sleep(us < 1000 ? 1 : us / 1000);
#else
    struct timespec ts;
    ts.tv_sec = us / 1000000;
    ts.tv_nsec = (long)(us % 1000000) * 1000;
    nanosleep(&ts, NULL);
#endif
}

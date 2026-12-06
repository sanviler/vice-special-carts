/*
 * ff_host.h - Minimal FatFS compatible API on top of a host folder.
 *
 * Only the subset of FatFS used by the Kung Fu Flash 2 firmware is provided.
 * Paths seen by the firmware are FatFS style ("/dir/file", relative paths
 * resolved against the current directory); they are mapped below the folder
 * that acts as SD card.
 *
 * Part of the KFF2 host port for VICE (GPL v2 or later, see kff2fw.h).
 */

#ifndef KFF2_FF_HOST_H
#define KFF2_FF_HOST_H

#include <stdio.h>

typedef unsigned int UINT;
typedef unsigned char BYTE;
typedef unsigned short WORD;
typedef uint32_t DWORD;
typedef uint32_t FSIZE_t;
typedef uint32_t LBA_t;
typedef char TCHAR;

#define FF_LFN_BUF  255
#define FF_SFN_BUF  12

typedef enum {
    FR_OK = 0,
    FR_DISK_ERR,
    FR_INT_ERR,
    FR_NOT_READY,
    FR_NO_FILE,
    FR_NO_PATH,
    FR_INVALID_NAME,
    FR_DENIED,
    FR_EXIST,
    FR_INVALID_OBJECT,
    FR_WRITE_PROTECTED,
    FR_INVALID_DRIVE,
    FR_NOT_ENABLED,
    FR_NO_FILESYSTEM,
    FR_MKFS_ABORTED,
    FR_TIMEOUT,
    FR_LOCKED,
    FR_NOT_ENOUGH_CORE,
    FR_TOO_MANY_OPEN_FILES,
    FR_INVALID_PARAMETER
} FRESULT;

/* File access mode and open method flags (same values as FatFS) */
#define FA_READ             0x01
#define FA_WRITE            0x02
#define FA_OPEN_EXISTING    0x00
#define FA_CREATE_NEW       0x04
#define FA_CREATE_ALWAYS    0x08
#define FA_OPEN_ALWAYS      0x10
#define FA_OPEN_APPEND      0x30

/* File attribute bits */
#define AM_RDO  0x01
#define AM_HID  0x02
#define AM_SYS  0x04
#define AM_DIR  0x10
#define AM_ARC  0x20

typedef struct {
    WORD csize;         /* "cluster" size in sectors (always 1 here) */
} FATFS;

typedef struct {
    FILE *fp;
    FSIZE_t size;
} FIL;

/* A directory object is a position in a cached, sorted listing.  The
   firmware copies DIR objects by value to remember page starts, so it must
   not own any resources. */
typedef struct {
    const TCHAR *pat;   /* search pattern, set by the firmware */
    unsigned int gen;   /* listing generation */
    unsigned int pos;   /* next entry to read */
} DIR;

typedef struct {
    FSIZE_t fsize;
    WORD fdate;
    WORD ftime;
    BYTE fattrib;
    TCHAR altname[FF_SFN_BUF + 1];
    TCHAR fname[FF_LFN_BUF + 1];
} FILINFO;

static FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode);
static FRESULT f_close(FIL *fp);
static FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br);
static FRESULT f_write(FIL *fp, const void *buff, UINT btw, UINT *bw);
static FRESULT f_lseek(FIL *fp, FSIZE_t ofs);
static FRESULT f_truncate(FIL *fp);
static FRESULT f_sync(FIL *fp);
static FRESULT f_opendir(DIR *dp, const TCHAR *path);
static FRESULT f_closedir(DIR *dp);
static FRESULT f_findnext(DIR *dp, FILINFO *fno);
static FRESULT f_stat(const TCHAR *path, FILINFO *fno);
static FRESULT f_unlink(const TCHAR *path);
static FRESULT f_chdir(const TCHAR *path);
static FRESULT f_getcwd(TCHAR *buff, UINT len);
static FRESULT f_getfree(const TCHAR *path, DWORD *nclst, FATFS **fatfs);
static FRESULT f_getlabel(const TCHAR *path, TCHAR *label, DWORD *vsn);
static FRESULT f_mount(FATFS *fs, const TCHAR *path, BYTE opt);
static FRESULT f_unmount_host(const TCHAR *path);
#define f_unmount(path) f_unmount_host(path)

static FSIZE_t f_tell_host(FIL *fp);
#define f_size(fp) ((fp)->size)
#define f_tell(fp) f_tell_host(fp)
#define f_eof(fp) (f_tell_host(fp) >= (fp)->size)

static WORD ff_wtoupper(DWORD chr);

#endif

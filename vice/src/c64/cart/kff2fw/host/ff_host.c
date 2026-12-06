/*
 * ff_host.c - Minimal FatFS compatible API on top of a host folder.
 *
 * Part of the KFF2 host port for VICE (GPL v2 or later, see kff2fw.h).
 */

static char ff_root[KFF2FW_PATH_MAX];       /* host folder used as SD card */
static char ff_cwd[KFF2FW_PATH_MAX] = "/";  /* FatFS style current directory */

/* Cached listing of the last opened directory */
static kff2fw_dirent_t *ff_list;
static int ff_list_count;
static unsigned int ff_list_gen;

static void ff_set_root(const char *root)
{
    size_t len;

    strncpy(ff_root, root, sizeof(ff_root) - 1);
    ff_root[sizeof(ff_root) - 1] = 0;

    /* Strip trailing separators */
    len = strlen(ff_root);
    while (len > 1 && (ff_root[len - 1] == '/' || ff_root[len - 1] == '\\')) {
        ff_root[--len] = 0;
    }
    strcpy(ff_cwd, "/");
}

/* Resolve a FatFS path to a normalised absolute FatFS path ("/a/b") */
static bool ff_normalize(const char *path, char *out, size_t out_size)
{
    char tmp[KFF2FW_PATH_MAX * 2];
    char *seg[256];
    int nseg = 0;
    char *p, *save;

    if (path[0] == '/' || path[0] == '\\') {
        snprintf(tmp, sizeof(tmp), "%s", path);
    } else {
        snprintf(tmp, sizeof(tmp), "%s/%s", ff_cwd, path);
    }

    for (p = tmp; *p; p++) {
        if (*p == '\\') {
            *p = '/';
        }
    }

    p = tmp;
    while (*p) {
        while (*p == '/') {
            p++;
        }
        if (!*p) {
            break;
        }
        save = p;
        while (*p && *p != '/') {
            p++;
        }
        if (*p) {
            *p++ = 0;
        }

        if (strcmp(save, ".") == 0) {
            continue;
        }
        if (strcmp(save, "..") == 0) {
            if (nseg) {
                nseg--;
            }
            continue;
        }
        if (nseg < 256) {
            seg[nseg++] = save;
        }
    }

    out[0] = 0;
    if (nseg == 0) {
        snprintf(out, out_size, "/");
        return true;
    }

    for (int i = 0; i < nseg; i++) {
        size_t len = strlen(out);
        if (len + strlen(seg[i]) + 2 > out_size) {
            return false;
        }
        strcat(out, "/");
        strcat(out, seg[i]);
    }
    return true;
}

/* FatFS path -> host path */
static bool ff_host_path(const char *path, char *out, size_t out_size)
{
    char norm[KFF2FW_PATH_MAX];

    if (!ff_normalize(path, norm, sizeof(norm))) {
        return false;
    }

    if (strcmp(norm, "/") == 0) {
        snprintf(out, out_size, "%s", ff_root);
    } else {
        snprintf(out, out_size, "%s%s", ff_root, norm);
    }
    return true;
}

static void ff_fill_info(FILINFO *fno, const char *name, const kff2fw_dirent_t *e)
{
    fno->fsize = e->size;
    fno->fdate = e->fdate;
    fno->ftime = e->ftime;
    fno->fattrib = (BYTE)((e->is_dir ? AM_DIR : AM_ARC) | (e->hidden ? AM_HID : 0));
    fno->altname[0] = 0;    /* no 8.3 names on the host */
    strncpy(fno->fname, name, FF_LFN_BUF);
    fno->fname[FF_LFN_BUF] = 0;
}

static FRESULT f_mount(FATFS *fs, const TCHAR *path, BYTE opt)
{
    kff2fw_dirent_t e;

    fs->csize = 1;
    if (kff2fw_os_stat(ff_root, &e) != 0 || !e.is_dir) {
        return FR_NOT_READY;
    }
    return FR_OK;
}

static FRESULT f_unmount_host(const TCHAR *path)
{
    return FR_OK;
}

static FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode)
{
    char host[KFF2FW_PATH_MAX];
    kff2fw_dirent_t e;
    const char *fmode;
    bool exists;

    fp->fp = NULL;
    fp->size = 0;

    if (!ff_host_path(path, host, sizeof(host))) {
        return FR_INVALID_NAME;
    }

    exists = kff2fw_os_stat(host, &e) == 0;
    if (exists && e.is_dir) {
        return FR_DENIED;
    }

    if (mode & FA_CREATE_ALWAYS) {
        fmode = "w+b";
    } else if (mode & FA_CREATE_NEW) {
        if (exists) {
            return FR_EXIST;
        }
        fmode = "w+b";
    } else if (mode & FA_OPEN_ALWAYS) {
        fmode = exists ? "r+b" : "w+b";
    } else if (mode & FA_WRITE) {
        if (!exists) {
            return FR_NO_FILE;
        }
        fmode = "r+b";
    } else {
        if (!exists) {
            return FR_NO_FILE;
        }
        fmode = "rb";
    }

    fp->fp = fopen(host, fmode);
    if (fp->fp == NULL) {
        return FR_DENIED;
    }

    fseek(fp->fp, 0, SEEK_END);
    fp->size = (FSIZE_t)ftell(fp->fp);
    if ((mode & FA_OPEN_APPEND) != FA_OPEN_APPEND) {
        fseek(fp->fp, 0, SEEK_SET);
    }
    return FR_OK;
}

static FRESULT f_close(FIL *fp)
{
    if (fp->fp) {
        fclose(fp->fp);
        fp->fp = NULL;
    }
    return FR_OK;
}

static FSIZE_t f_tell_host(FIL *fp)
{
    if (!fp->fp) {
        return 0;
    }
    return (FSIZE_t)ftell(fp->fp);
}

static FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br)
{
    if (!fp->fp) {
        *br = 0;
        return FR_INVALID_OBJECT;
    }
    *br = (UINT)fread(buff, 1, btr, fp->fp);
    return FR_OK;
}

static FRESULT f_write(FIL *fp, const void *buff, UINT btw, UINT *bw)
{
    FSIZE_t pos;

    if (!fp->fp) {
        *bw = 0;
        return FR_INVALID_OBJECT;
    }
    *bw = (UINT)fwrite(buff, 1, btw, fp->fp);
    pos = (FSIZE_t)ftell(fp->fp);
    if (pos > fp->size) {
        fp->size = pos;
    }
    return *bw == btw ? FR_OK : FR_DISK_ERR;
}

static FRESULT f_lseek(FIL *fp, FSIZE_t ofs)
{
    if (!fp->fp) {
        return FR_INVALID_OBJECT;
    }
    return fseek(fp->fp, (long)ofs, SEEK_SET) == 0 ? FR_OK : FR_DISK_ERR;
}

static FRESULT f_truncate(FIL *fp)
{
    if (!fp->fp) {
        return FR_INVALID_OBJECT;
    }
    if (kff2fw_os_truncate(fp->fp) != 0) {
        return FR_DISK_ERR;
    }
    fp->size = (FSIZE_t)ftell(fp->fp);
    return FR_OK;
}

static FRESULT f_sync(FIL *fp)
{
    if (fp->fp) {
        fflush(fp->fp);
    }
    return FR_OK;
}

static FRESULT f_stat(const TCHAR *path, FILINFO *fno)
{
    char norm[KFF2FW_PATH_MAX];
    char host[KFF2FW_PATH_MAX];
    kff2fw_dirent_t e;
    const char *name;

    if (!ff_normalize(path, norm, sizeof(norm)) ||
        !ff_host_path(norm, host, sizeof(host))) {
        return FR_INVALID_NAME;
    }

    if (kff2fw_os_stat(host, &e) != 0) {
        return FR_NO_FILE;
    }

    name = strrchr(norm, '/');
    name = name ? name + 1 : norm;
    ff_fill_info(fno, name, &e);
    return FR_OK;
}

static FRESULT f_unlink(const TCHAR *path)
{
    char host[KFF2FW_PATH_MAX];

    if (!ff_host_path(path, host, sizeof(host))) {
        return FR_INVALID_NAME;
    }
    return remove(host) == 0 ? FR_OK : FR_DENIED;
}

static FRESULT f_chdir(const TCHAR *path)
{
    char norm[KFF2FW_PATH_MAX];
    char host[KFF2FW_PATH_MAX];
    kff2fw_dirent_t e;

    if (!ff_normalize(path, norm, sizeof(norm)) ||
        !ff_host_path(norm, host, sizeof(host))) {
        return FR_INVALID_NAME;
    }

    if (kff2fw_os_stat(host, &e) != 0 || !e.is_dir) {
        return FR_NO_PATH;
    }

    strcpy(ff_cwd, norm);
    return FR_OK;
}

static FRESULT f_getcwd(TCHAR *buff, UINT len)
{
    if (strlen(ff_cwd) + 1 > len) {
        return FR_NOT_ENOUGH_CORE;
    }
    strcpy(buff, ff_cwd);
    return FR_OK;
}

static FRESULT f_getfree(const TCHAR *path, DWORD *nclst, FATFS **fatfs)
{
    /* Report plenty of free space: 1 GiB in 512 byte sectors */
    *nclst = 2 * 1024 * 1024;
    if (fatfs && *fatfs) {
        (*fatfs)->csize = 1;
    }
    return FR_OK;
}

static FRESULT f_getlabel(const TCHAR *path, TCHAR *label, DWORD *vsn)
{
    strcpy(label, "KFF2 HOST");
    if (vsn) {
        *vsn = 0;
    }
    return FR_OK;
}

static FRESULT f_opendir(DIR *dp, const TCHAR *path)
{
    char host[KFF2FW_PATH_MAX];
    int count;

    if (!ff_host_path(path, host, sizeof(host))) {
        return FR_INVALID_NAME;
    }

    kff2fw_os_free_list(ff_list, ff_list_count);
    ff_list = NULL;
    ff_list_count = 0;

    count = kff2fw_os_list(host, &ff_list);
    if (count < 0) {
        return FR_NO_PATH;
    }

    ff_list_count = count;
    ff_list_gen++;
    dp->gen = ff_list_gen;
    dp->pos = 0;
    return FR_OK;
}

static FRESULT f_closedir(DIR *dp)
{
    return FR_OK;
}

/* Case-insensitive wildcard match ('*' and '?'), like FatFS pattern_match */
static bool ff_pattern_match(const char *pat, const char *name)
{
    while (*pat) {
        if (*pat == '*') {
            while (*pat == '*') {
                pat++;
            }
            if (!*pat) {
                return true;
            }
            for (; *name; name++) {
                if (ff_pattern_match(pat, name)) {
                    return true;
                }
            }
            return false;
        }

        if (!*name) {
            return false;
        }

        if (*pat != '?' && ff_wtoupper((BYTE)*pat) != ff_wtoupper((BYTE)*name)) {
            return false;
        }
        pat++;
        name++;
    }
    return *name == 0;
}

static FRESULT f_findnext(DIR *dp, FILINFO *fno)
{
    fno->fname[0] = 0;

    if (dp->gen != ff_list_gen) {
        /* Listing was replaced, reload the current directory but keep position */
        unsigned int pos = dp->pos;
        const TCHAR *pat = dp->pat;
        if (f_opendir(dp, "") != FR_OK) {
            return FR_DISK_ERR;
        }
        dp->pos = pos;
        dp->pat = pat;
    }

    while (dp->pos < (unsigned int)ff_list_count) {
        kff2fw_dirent_t *e = &ff_list[dp->pos++];
        if (!dp->pat || ff_pattern_match(dp->pat, e->name)) {
            ff_fill_info(fno, e->name, e);
            return FR_OK;
        }
    }

    return FR_OK;
}

static WORD ff_wtoupper(DWORD chr)
{
    if (chr >= 'a' && chr <= 'z') {
        chr -= 0x20;
    }
    return (WORD)chr;
}

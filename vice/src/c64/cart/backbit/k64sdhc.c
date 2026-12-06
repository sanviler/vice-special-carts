/*
 * k64sdhc.c - Kinetis K64 SDHC controller with an SD card (SDHC) behind it,
 *             the card is an image file.
 *
 * Written by
 *  Claude (Anthropic) for the vice-special-carts project
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 *
 *  Written from the K64 Sub-Family Reference Manual (SDHC chapter) and the
 *  SD Physical Layer Simplified Specification.  Commands complete at once.
 */

#include <stdio.h>
#include <string.h>

#include "k64sdhc.h"

int k64sdhc_log = 0;

#define R_DSADDR    0x00
#define R_BLKATTR   0x04
#define R_CMDARG    0x08
#define R_XFERTYP   0x0c
#define R_CMDRSP0   0x10
#define R_DATPORT   0x20
#define R_PRSSTAT   0x24
#define R_PROCTL    0x28
#define R_SYSCTL    0x2c
#define R_IRQSTAT   0x30
#define R_IRQSTATEN 0x34
#define R_IRQSIGEN  0x38
#define R_AC12ERR   0x3c
#define R_HTCAPBLT  0x40
#define R_WML       0x44
#define R_ADMAES    0x54
#define R_ADSADDR   0x58
#define R_VENDOR    0xc0
#define R_HOSTVER   0xfc

#define IRQ_CC      0x00000001
#define IRQ_TC      0x00000002
#define IRQ_BWR     0x00000010
#define IRQ_BRR     0x00000020
#define IRQ_CTOE    0x00010000
#define IRQ_DTOE    0x00100000

static void set_irq(k64sdhc_t *s, uint32_t bits)
{
    s->reg[R_IRQSTAT >> 2] |= bits & s->reg[R_IRQSTATEN >> 2];
}

int k64sdhc_irq_line(k64sdhc_t *s)
{
    return (s->reg[R_IRQSTAT >> 2] & s->reg[R_IRQSIGEN >> 2]) != 0;
}

void k64sdhc_reset(k64sdhc_t *s)
{
    memset(s->reg, 0, sizeof(s->reg));
    s->reg[R_SYSCTL >> 2] = 0x00008008;
    s->reg[R_PROCTL >> 2] = 0x00000020;
    s->reg[R_IRQSTATEN >> 2] = 0x117f013f;
    s->reg[R_HTCAPBLT >> 2] = 0x07f30000;
    s->reg[R_WML >> 2] = 0x00100010;
    s->reg[R_VENDOR >> 2] = 0x00000001;
    s->reg[R_HOSTVER >> 2] = 0x00001201;
    s->card_state = 0;
    s->rca = 0;
    s->app_cmd = 0;
    s->xfer_dir = 0;
    s->blocks_left = 0;
}

void k64sdhc_init(k64sdhc_t *s)
{
    memset(s, 0, sizeof(*s));
    k64sdhc_reset(s);
}

/* card registers ------------------------------------------------------- */

static void make_cid(k64sdhc_t *s, uint8_t *cid)
{
    memset(cid, 0, 16);
    cid[0] = 0x03;                      /* manufacturer */
    cid[1] = 'V'; cid[2] = 'I';
    memcpy(&cid[3], "VICE0", 5);
    cid[8] = 0x10;                      /* revision */
    cid[9] = 0x12; cid[10] = 0x34; cid[11] = 0x56; cid[12] = 0x78;
    cid[13] = 0x01; cid[14] = 0x6c;     /* 2022 */
    cid[15] = 0x01;
    (void)s;
}

static void make_csd(k64sdhc_t *s, uint8_t *csd)
{
    uint32_t c_size = (uint32_t)(s->blocks / 1024);
    if (c_size) {
        c_size--;
    }
    memset(csd, 0, 16);
    csd[0] = 0x40;          /* CSD version 2.0 */
    csd[1] = 0x0e;          /* TAAC */
    csd[2] = 0x00;          /* NSAC */
    csd[3] = 0x32;          /* TRAN_SPEED 25MHz */
    csd[4] = 0x5b;          /* CCC */
    csd[5] = 0x59;          /* CCC, READ_BL_LEN=9 */
    csd[6] = 0x00;
    csd[7] = (uint8_t)((c_size >> 16) & 0x3f);
    csd[8] = (uint8_t)(c_size >> 8);
    csd[9] = (uint8_t)c_size;
    csd[10] = 0x7f;
    csd[11] = 0x80;
    csd[12] = 0x0a;
    csd[13] = 0x40;
    csd[14] = 0x00;
    csd[15] = 0x01;
}

/* R2: CMDRSP0-3 hold bits 127:8 of the register */
static void set_r2(k64sdhc_t *s, const uint8_t *b)
{
    int i;
    for (i = 0; i < 3; i++) {
        int base = 11 - 4 * i;  /* CMDRSP0 = bits 39:8 = bytes 11..14 */
        s->reg[(R_CMDRSP0 >> 2) + i] = ((uint32_t)b[base] << 24) | ((uint32_t)b[base + 1] << 16)
                                       | ((uint32_t)b[base + 2] << 8) | b[base + 3];
    }
    s->reg[(R_CMDRSP0 >> 2) + 3] = ((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2];
}

static uint32_t card_status(k64sdhc_t *s)
{
    return ((uint32_t)s->card_state << 9) | 0x100 | (s->app_cmd ? 0x20 : 0);
}

/* data transfer -------------------------------------------------------- */

static int blk_read(k64sdhc_t *s, uint32_t lba, uint8_t *buf)
{
    if (!s->img || lba >= s->blocks) {
        memset(buf, 0, 512);
        return -1;
    }
    fseek(s->img, (long)lba * 512, SEEK_SET);
    if (fread(buf, 1, 512, s->img) != 512) {
        memset(buf, 0, 512);
        return -1;
    }
    return 0;
}

static int blk_write(k64sdhc_t *s, uint32_t lba, const uint8_t *buf)
{
    if (!s->img || lba >= s->blocks || s->read_only) {
        return -1;
    }
    fseek(s->img, (long)lba * 512, SEEK_SET);
    if (fwrite(buf, 1, 512, s->img) != 512) {
        return -1;
    }
    fflush(s->img);
    return 0;
}

/* DMA: simple (DSADDR) or ADMA2 (descriptors at ADSADDR) */
static void dma_copy(k64sdhc_t *s, uint8_t *data, uint32_t len, int to_mem)
{
    int mode = (s->reg[R_PROCTL >> 2] >> 8) & 3;
    uint32_t i;

    if (mode == 2) {
        uint32_t desc = s->reg[R_ADSADDR >> 2] + s->adma_pos;
        uint32_t done = 0;
        while (done < len) {
            uint32_t attr = s->mem_read(s->ctx, desc, 4);
            uint32_t addr = s->mem_read(s->ctx, desc + 4, 4);
            uint32_t dlen = attr >> 16;
            uint32_t n;
            if (dlen == 0) {
                dlen = 65536;
            }
            if (!(attr & 1)) {
                break;
            }
            if ((attr & 0x30) == 0x20) {
                /* tran */
                n = dlen - s->adma_off;
                if (n > len - done) {
                    n = len - done;
                }
                for (i = 0; i < n; i++) {
                    if (to_mem) {
                        s->mem_write(s->ctx, addr + s->adma_off + i, data[done + i], 1);
                    } else {
                        data[done + i] = (uint8_t)s->mem_read(s->ctx, addr + s->adma_off + i, 1);
                    }
                }
                done += n;
                s->adma_off += n;
                if (s->adma_off >= dlen) {
                    s->adma_off = 0;
                    if (attr & 2) {
                        break;
                    }
                    desc += 8;
                    s->adma_pos += 8;
                }
            } else if ((attr & 0x30) == 0x30) {
                /* link */
                s->reg[R_ADSADDR >> 2] = addr;
                s->adma_pos = 0;
                desc = addr;
            } else {
                desc += 8;
                s->adma_pos += 8;
            }
        }
        return;
    }
    /* simple DMA */
    for (i = 0; i < len; i++) {
        if (to_mem) {
            s->mem_write(s->ctx, s->reg[R_DSADDR >> 2] + i, data[i], 1);
        } else {
            data[i] = (uint8_t)s->mem_read(s->ctx, s->reg[R_DSADDR >> 2] + i, 1);
        }
    }
    s->reg[R_DSADDR >> 2] += len;
}

static void start_data(k64sdhc_t *s, uint32_t xfertyp, uint32_t lba, int nblocks)
{
    int dma = xfertyp & 1;
    int read = (xfertyp >> 4) & 1;
    uint32_t bsize = s->reg[R_BLKATTR >> 2] & 0x1fff;

    if (bsize == 0) {
        bsize = 512;
    }
    s->adma_pos = 0;
    s->adma_off = 0;
    s->lba = lba;
    s->blocks_left = nblocks;
    s->xfer_dir = read ? 1 : 2;
    s->buf_pos = 0;
    s->bsize = bsize;

    if (dma) {
        while (s->blocks_left > 0) {
            if (read) {
                if (s->special_len) {
                    memcpy(s->buf, s->special, s->special_len);
                } else {
                    blk_read(s, s->lba, s->buf);
                }
                dma_copy(s, s->buf, bsize, 1);
            } else {
                dma_copy(s, s->buf, bsize, 0);
                blk_write(s, s->lba, s->buf);
            }
            s->lba++;
            s->blocks_left--;
        }
        s->special_len = 0;
        s->xfer_dir = 0;
        set_irq(s, IRQ_TC);
        return;
    }
    /* FIFO mode: prepare the first block */
    if (read) {
        if (s->special_len) {
            memcpy(s->buf, s->special, s->special_len);
        } else {
            blk_read(s, s->lba, s->buf);
        }
        set_irq(s, IRQ_BRR);
    } else {
        set_irq(s, IRQ_BWR);
    }
}

/* commands ------------------------------------------------------------- */

static void do_command(k64sdhc_t *s, uint32_t xfertyp)
{
    int cmd = (xfertyp >> 24) & 0x3f;
    uint32_t arg = s->reg[R_CMDARG >> 2];
    int app = s->app_cmd;
    uint32_t r1;
    int data = (xfertyp >> 21) & 1;
    int nblocks = 1;

    s->app_cmd = 0;
    if (k64sdhc_log) {
        fprintf(stderr, "SD %sCMD%d arg %08x xfer %08x blk %08x\n", app ? "A" : "", cmd, arg, xfertyp, s->reg[R_BLKATTR >> 2]);
    }
    if (!s->img) {
        set_irq(s, IRQ_CTOE | IRQ_CC);
        return;
    }
    if (xfertyp & 2) {
        nblocks = (s->reg[R_BLKATTR >> 2] >> 16) & 0xffff;
    }

    r1 = card_status(s);
    if (app) {
        switch (cmd) {
            case 6:     /* bus width */
            case 23:    /* set wr blk erase count */
            case 42:
                break;
            case 13:    /* SD status, 64 bytes */
                memset(s->special, 0, 64);
                s->special[0] = 0x80;
                s->special_len = 64;
                break;
            case 41:    /* SD_SEND_OP_COND */
                s->reg[R_CMDRSP0 >> 2] = 0xc0ff8000;    /* ready, CCS (SDHC) */
                if (s->card_state == 0) {
                    s->card_state = 1;                  /* ready */
                }
                set_irq(s, IRQ_CC);
                return;
            case 51:    /* SCR, 8 bytes */
                memset(s->special, 0, 8);
                s->special[0] = 0x02;
                s->special[1] = 0x35;
                s->special[2] = 0x80;
                s->special_len = 8;
                break;
            default:
                break;
        }
        s->reg[R_CMDRSP0 >> 2] = r1;
        set_irq(s, IRQ_CC);
        if (data) {
            start_data(s, xfertyp, 0, 1);
        }
        return;
    }

    switch (cmd) {
        case 0:
            s->card_state = 0;
            s->rca = 0;
            break;
        case 2:
            {
                uint8_t cid[16];
                make_cid(s, cid);
                set_r2(s, cid);
                s->card_state = 2;
                set_irq(s, IRQ_CC);
                return;
            }
        case 3:
            s->rca = 0x0001;
            s->card_state = 3;
            s->reg[R_CMDRSP0 >> 2] = ((uint32_t)s->rca << 16) | 0x0500;
            set_irq(s, IRQ_CC);
            return;
        case 6:     /* SWITCH_FUNC, 64 bytes */
            memset(s->special, 0, 64);
            s->special[0] = 0x00;
            s->special[1] = 0x64;
            s->special[12] = 0x80;
            s->special[13] = 0x03;
            s->special[16] = (arg & 0x80000000) ? (uint8_t)(arg & 0xf) : 0x01;
            s->special_len = 64;
            break;
        case 7:
            s->card_state = ((arg >> 16) == s->rca) ? 4 : 3;
            break;
        case 8:
            s->reg[R_CMDRSP0 >> 2] = arg & 0xfff;
            set_irq(s, IRQ_CC);
            return;
        case 9:
            {
                uint8_t csd[16];
                make_csd(s, csd);
                set_r2(s, csd);
                set_irq(s, IRQ_CC);
                return;
            }
        case 10:
            {
                uint8_t cid[16];
                make_cid(s, cid);
                set_r2(s, cid);
                set_irq(s, IRQ_CC);
                return;
            }
        case 12:
            s->blocks_left = 0;
            s->xfer_dir = 0;
            s->card_state = 4;
            break;
        case 13:
            break;
        case 16:
            break;
        case 17: case 18:
            s->card_state = 5;
            s->reg[R_CMDRSP0 >> 2] = r1;
            set_irq(s, IRQ_CC);
            start_data(s, xfertyp, arg, cmd == 17 ? 1 : nblocks);
            s->card_state = 4;
            return;
        case 24: case 25:
            s->card_state = 6;
            s->reg[R_CMDRSP0 >> 2] = r1;
            set_irq(s, IRQ_CC);
            start_data(s, xfertyp, arg, cmd == 24 ? 1 : nblocks);
            s->card_state = 4;
            return;
        case 32: case 33: case 38:
            break;
        case 55:
            s->app_cmd = 1;
            r1 = card_status(s);
            break;
        default:
            break;
    }
    s->reg[R_CMDRSP0 >> 2] = r1;
    set_irq(s, IRQ_CC);
    if (data) {
        start_data(s, xfertyp, 0, 1);
    }
}

/* register access ------------------------------------------------------ */

uint32_t k64sdhc_read(k64sdhc_t *s, uint32_t off)
{
    off &= 0xfc;
    switch (off) {
        case R_PRSSTAT:
            {
                uint32_t v = 0x00800000 | 0x08 | 0x80;     /* DLSL0, SDSTB, SDOFF=0 */
                if (s->img) {
                    v |= 0x00010000;                        /* CINS */
                }
                if (s->xfer_dir == 1) {
                    v |= 0x800 | 0x200 | 0x4 | 0x2;         /* BREN, RTA, DLA, CDIHB */
                } else if (s->xfer_dir == 2) {
                    v |= 0x400 | 0x100 | 0x4 | 0x2;         /* BWEN, WTA */
                }
                return v;
            }
        case R_DATPORT:
            {
                uint32_t v = 0;
                if (s->xfer_dir == 1) {
                    v = s->buf[s->buf_pos] | (s->buf[s->buf_pos + 1] << 8)
                        | (s->buf[s->buf_pos + 2] << 16) | ((uint32_t)s->buf[s->buf_pos + 3] << 24);
                    s->buf_pos += 4;
                    if (s->buf_pos >= s->bsize) {
                        s->buf_pos = 0;
                        s->lba++;
                        if (--s->blocks_left > 0) {
                            blk_read(s, s->lba, s->buf);
                            set_irq(s, IRQ_BRR);
                        } else {
                            s->xfer_dir = 0;
                            s->special_len = 0;
                            set_irq(s, IRQ_TC);
                        }
                    }
                }
                return v;
            }
        default:
            return s->reg[off >> 2];
    }
}

void k64sdhc_write(k64sdhc_t *s, uint32_t off, uint32_t v)
{
    off &= 0xfc;
    switch (off) {
        case R_XFERTYP:
            s->reg[off >> 2] = v;
            do_command(s, v);
            break;
        case R_SYSCTL:
            if (v & 0x01000000) {
                k64sdhc_reset(s);
                v &= ~0x01000000u;
            }
            s->reg[off >> 2] = v & ~0x0f000000u;  /* resets and INITA self clear */
            break;
        case R_IRQSTAT:
            s->reg[off >> 2] &= ~v;
            break;
        case R_DATPORT:
            if (s->xfer_dir == 2) {
                s->buf[s->buf_pos] = (uint8_t)v;
                s->buf[s->buf_pos + 1] = (uint8_t)(v >> 8);
                s->buf[s->buf_pos + 2] = (uint8_t)(v >> 16);
                s->buf[s->buf_pos + 3] = (uint8_t)(v >> 24);
                s->buf_pos += 4;
                if (s->buf_pos >= s->bsize) {
                    blk_write(s, s->lba, s->buf);
                    s->buf_pos = 0;
                    s->lba++;
                    if (--s->blocks_left > 0) {
                        set_irq(s, IRQ_BWR);
                    } else {
                        s->xfer_dir = 0;
                        set_irq(s, IRQ_TC);
                    }
                }
            }
            break;
        case R_PRSSTAT: case R_HOSTVER: case R_HTCAPBLT:
            break;
        default:
            s->reg[off >> 2] = v;
            break;
    }
}

int k64sdhc_open(k64sdhc_t *s, const char *path)
{
    long size;
    if (s->img) {
        fclose(s->img);
        s->img = NULL;
    }
    s->read_only = 0;
    s->img = fopen(path, "r+b");
    if (!s->img) {
        s->img = fopen(path, "rb");
        s->read_only = 1;
    }
    if (!s->img) {
        return -1;
    }
    fseek(s->img, 0, SEEK_END);
    size = ftell(s->img);
    s->blocks = (uint32_t)(size / 512);
    return 0;
}

void k64sdhc_close(k64sdhc_t *s)
{
    if (s->img) {
        fclose(s->img);
        s->img = NULL;
    }
}

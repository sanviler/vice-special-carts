/*
 * k64sdhc.h - Kinetis K64 SDHC controller with an SD card image.
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 */

#ifndef VICE_K64SDHC_H
#define VICE_K64SDHC_H

#include <stdint.h>
#include <stdio.h>

typedef struct k64sdhc_s {
    uint32_t reg[64];
    FILE *img;
    int read_only;
    uint32_t blocks;
    int card_state;
    uint16_t rca;
    int app_cmd;
    int xfer_dir;           /* 0 none, 1 read, 2 write (FIFO mode) */
    int blocks_left;
    uint32_t lba;
    uint32_t buf_pos, bsize;
    uint32_t adma_pos, adma_off;
    uint8_t buf[512];
    uint8_t special[64];    /* SCR, SD status, switch status */
    uint32_t special_len;
    void *ctx;
    uint32_t (*mem_read)(void *ctx, uint32_t addr, int size);
    void (*mem_write)(void *ctx, uint32_t addr, uint32_t value, int size);
} k64sdhc_t;

void k64sdhc_init(k64sdhc_t *s);
void k64sdhc_reset(k64sdhc_t *s);
int k64sdhc_open(k64sdhc_t *s, const char *path);
void k64sdhc_close(k64sdhc_t *s);
uint32_t k64sdhc_read(k64sdhc_t *s, uint32_t off);
void k64sdhc_write(k64sdhc_t *s, uint32_t off, uint32_t value);
int k64sdhc_irq_line(k64sdhc_t *s);

#endif

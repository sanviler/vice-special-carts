/*
 * bbsoc.c - Teensy 3.5 (Kinetis MK64FX512) running the BackBit firmware,
 *           connected to the C64 expansion port.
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
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *  GNU General Public License for more details.
 *
 *  How the firmware sees the C64 (found by reading the firmware):
 *    PD0-7     data bus
 *    PC0-4, PA5, PC6-11, PA12-15   address bus A0-A15
 *    PA16      /IO1        PA17      /IO2
 *    PB0       PHI2        PB2       R/W
 *    PB3       cartridge select strobe (active low, during PHI2 high)
 *    PE24      /GAME (open drain)      PE25   /EXROM (open drain)
 *    PE26      menu button (active low, pull-up)
 *    PB10      C64 /RESET (open drain)
 *
 *  Time: the microcontroller runs one instruction per cycle at 120 MHz and
 *  is kept in step with the C64 clock.  It is never run past the C64 cycle
 *  that is being executed, so every GPIO read sees the right bus state.
 *  Busy waits on PHI2 are skipped.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "armm4.h"
#include "k64sdhc.h"
#include "bbsoc.h"

#define FLASH_SIZE   0x80000
#define RAM_BASE     0x1fff0000
#define RAM_SIZE     0x40000
#define FLEXRAM_SIZE 0x1000
#define CPU_HZ       144000000u  /* effective: one instruction per cycle is faster than the real chip */

static armm4_t cpu;
static k64sdhc_t sd;
static uint8_t *flash = NULL;
static uint8_t *ram = NULL;
static uint8_t flexram[FLEXRAM_SIZE];
static uint32_t *regs = NULL;           /* plain register store, 0x40000000-0x400fffff */
static char *eeprom_file = NULL;
static int log_level = 0;
static bbsoc_lines_cb_t lines_cb = NULL;
static int fw_loaded = 0;

/* time */
static uint64_t clk0;                   /* C64 clock at power on */
static uint64_t r16 = (uint64_t)CPU_HZ * 65536 / 985248;  /* ARM cycles per C64 cycle, 16.16 */

/* bus state */
static uint64_t acc_cycle = (uint64_t)-1;   /* C64 cycle (relative) of the current access */
static uint16_t acc_addr;
static int acc_write;
static int acc_sel;
static uint8_t bus_data = 0xff;         /* last value on the data bus */
static int button = 0;
static int out_lines = 0;

/* PHI2 busy wait skipping */
static uint32_t last_pb_pc = 0;
static uint64_t last_pb_cycles = 0;
static uint32_t last_pb_val = 0;
static uint64_t run_target = 0;

/* idle bus cycles fast forward: register file at the start of the last
   idle cycle seen by a bus loop */
static uint32_t idle_regs[15];
static uint32_t idle_flags;
static uint32_t idle_pc = 0;
static uint64_t idle_k = (uint64_t)-1;

/* PIT */
static uint64_t pit_base[4];

/* ------------------------------------------------------------------------- */

static inline uint32_t *reg(uint32_t a)
{
    return &regs[(a & 0xffffc) >> 2];
}

static inline uint64_t c64_to_arm(uint64_t rel)
{
    return (rel * r16) >> 16;
}

#ifdef __SIZEOF_INT128__
static uint64_t r16_inv = 0;    /* 2^64 / r16, to avoid a slow division */
#endif

static inline uint64_t arm_to_c64(uint64_t t, int *high)
{
    uint64_t x = t << 16;
#ifdef __SIZEOF_INT128__
    uint64_t k = (uint64_t)(((unsigned __int128)x * r16_inv) >> 64);
    while (k * r16 > x) {
        k--;
    }
    while ((k + 1) * r16 <= x) {
        k++;
    }
#else
    uint64_t k = x / r16;
#endif
    if (high) {
        *high = (x - k * r16) >= (r16 >> 1);
    }
    return k;
}

static void update_lines(void)
{
    uint32_t pe_dor = *reg(0x400ff100), pe_ddr = *reg(0x400ff114);
    uint32_t pb_dor = *reg(0x400ff040), pb_ddr = *reg(0x400ff054);
    int l = 0;
    if ((pe_ddr & (1u << 24)) && !(pe_dor & (1u << 24))) {
        l |= BBSOC_OUT_GAME;
    }
    if ((pe_ddr & (1u << 25)) && !(pe_dor & (1u << 25))) {
        l |= BBSOC_OUT_EXROM;
    }
    if ((pb_ddr & (1u << 10)) && !(pb_dor & (1u << 10))) {
        l |= BBSOC_OUT_PB10;
    }
    if ((pb_ddr & 2) && (pb_dor & 2)) {
        l |= BBSOC_OUT_LED;
    }
    if (l != out_lines) {
        if (log_level) {
            fprintf(stderr, "bbsoc: lines %02x -> %02x\n", (unsigned int)out_lines, (unsigned int)l);
        }
        out_lines = l;
        if (lines_cb) {
            lines_cb(l);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* GPIO */

static uint32_t gpio_input(int port)
{
    int high;
    uint64_t k = arm_to_c64(cpu.cycles, &high);
    int cur = (k == acc_cycle);
    uint16_t a = cur ? acc_addr : 0x0000;
    int sel = (cur && high) ? acc_sel : 0;
    uint32_t v = 0;

    switch (port) {
        case 0: /* A */
            v = (a & 0xf020) | (1u << 16) | (1u << 17);
            if (sel & BBSOC_SEL_IO1) {
                v &= ~(1u << 16);
            }
            if (sel & BBSOC_SEL_IO2) {
                v &= ~(1u << 17);
            }
            break;
        case 1: /* B */
            v = (1u << 11) | (1u << 16) | (1u << 18);
            if (high) {
                v |= 1;
            }
            if (!(cur && acc_write)) {
                v |= 4;
            }
            if (!sel) {
                v |= 8;
            }
            break;
        case 2: /* C */
            v = a & 0x0fdf;
            break;
        case 3: /* D */
            v = bus_data;
            break;
        default: /* E */
            v = button ? 0 : (1u << 26);
            break;
    }
    return v;
}

/* skip a busy wait on PHI2 / the select strobe: jump to the next half cycle */
static void skip_wait(void)
{
    uint64_t x = cpu.cycles << 16;
    uint64_t half = r16 >> 1;
    uint64_t next = ((x / half) + 1) * half;
    uint64_t t = (next + 0xffff) >> 16;
    if (t > run_target) {
        t = run_target;
        cpu.skip_capped++;
    }
    if (t > cpu.cycles) {
        cpu.cycles = t;
    }
}

/* A bus loop (interrupts off) has just seen PHI2 go low: a new C64 cycle.
   When the C64 does not access the cartridge, every cycle looks the same
   to the loop.  If the registers are the same as at the start of the
   previous cycle, the loop is in a steady state: jump to the cycle just
   before the next access (or the end of the run), same phase. */
static void idle_skip(void)
{
    int high;
    uint64_t k = arm_to_c64(cpu.cycles, &high);
    uint32_t flags = (uint32_t)(cpu.n | (cpu.z << 1) | (cpu.c << 2) | (cpu.v << 3)) | ((uint32_t)cpu.it << 8);
    uint64_t last_k, m, t;

    if (high || k == acc_cycle) {
        idle_k = (uint64_t)-1;
        return;
    }
    if (idle_k == k - 1 && idle_pc == cpu.r[15] && idle_flags == flags
        && memcmp(idle_regs, cpu.r, sizeof(idle_regs)) == 0) {
        last_k = arm_to_c64(run_target, &high);
        if (last_k > k + 1) {
            m = last_k - 1 - k;
            t = cpu.cycles + (c64_to_arm(k + m) - c64_to_arm(k));
            if (t < run_target) {
                cpu.cycles = t;
                k += m;
            }
        }
    }
    memcpy(idle_regs, cpu.r, sizeof(idle_regs));
    idle_flags = flags;
    idle_pc = cpu.r[15];
    idle_k = k;
}


/* ------------------------------------------------------------------------- */
/* Replay of bus loop iterations

   One iteration of a bus loop, from the moment it sees PHI2 go low until it
   polls PHI2 again, depends only on its registers, the GPIO registers, RAM
   and the bus inputs of that C64 cycle.  The first time an iteration runs,
   its effects are recorded (end registers, time taken, GPIO writes); when
   the same iteration comes again with the same inputs, the effects are
   applied without interpreting its instructions (about 2x faster when the
   C64 runs from the cartridge ROM, as in the BackBit menu).

   An iteration is not recorded if it writes RAM, uses any other peripheral,
   reads the bus close to a PHI2 edge (then its result could depend on the
   exact phase, which moves by a few cycles from one C64 cycle to the next),
   or ends with a register that looks like a CYCCNT time stamp.  Any RAM
   write throws away all recorded iterations. */

#define RP_SIZE     32768   /* entries, power of 2 */
#define RP_MAXIO    4
#define RP_WAYS     4       /* set associative */
#define RP_KEYLEN   (1 + 15 + 3 + 10 + 3)

typedef struct {
    uint32_t a, v;
    int size;
} rp_io_t;

typedef struct {
    /* key: RP_KEYLEN words */
    uint32_t start_pc;
    uint32_t regs[15];
    uint32_t flags[3];      /* n z c v q, ge, it */
    uint32_t gpio[10];      /* PDOR, PDDR of ports A-E */
    uint32_t bus[3];        /* access (addr | sel << 16 | write << 20 | valid << 21), data, button */
    /* result */
    int valid;
    uint32_t gen;           /* cpu.ram_gen when recorded: valid only while RAM is unchanged */
    uint32_t end_pc;
    uint32_t end_regs[15];
    uint32_t end_flags[3];
    uint32_t delta;
    int nio;
    rp_io_t io[RP_MAXIO];
    uint32_t pb_pc, pb_val, pb_dcycles;
} rp_entry_t;

static rp_entry_t *rp_table = NULL;
static uint32_t rp_gen = 0;          /* current cpu.ram_gen */
static int rp_enabled = 1;

static uint32_t rp_poll_pc;          /* the PHI2 poll instruction */
static int rp_recording = 0;
static int rp_abort = 0;
static rp_entry_t rp_cur;
static uint64_t rp_start_cycles;
static uint32_t rp_start_gen, rp_start_ppb, rp_start_capped;
static uint32_t rp_start_cyccnt;
static uint32_t rp_mindist;          /* closest bus input read to a PHI2 edge */

static void io_write(void *ctx, uint32_t a, uint32_t value, int size);

static inline uint32_t rp_flags(void)
{
    return (uint32_t)(cpu.n | (cpu.z << 1) | (cpu.c << 2) | (cpu.v << 3) | (cpu.q << 4));
}

static void rp_stop(void)
{
    rp_recording = 0;
    cpu.watch_pc = 0xffffffff;
}

static void rp_make_key(rp_entry_t *e)
{
    int i;
    uint64_t k = arm_to_c64(cpu.cycles, NULL);

    e->start_pc = cpu.r[15];
    memcpy(e->regs, cpu.r, sizeof(e->regs));
    e->flags[0] = rp_flags();
    e->flags[1] = cpu.ge;
    e->flags[2] = cpu.it;
    for (i = 0; i < 5; i++) {
        e->gpio[i * 2] = *reg(0x400ff000 + i * 0x40);
        e->gpio[i * 2 + 1] = *reg(0x400ff014 + i * 0x40);
    }
    e->bus[0] = (k == acc_cycle) ? (acc_addr | ((uint32_t)acc_sel << 16) | ((uint32_t)acc_write << 20) | (1u << 21)) : 0;
    e->bus[1] = bus_data;
    e->bus[2] = (uint32_t)button;
}

static inline uint32_t rp_hash(const rp_entry_t *e)
{
    uint32_t h = 2166136261u;
    const uint32_t *p = &e->start_pc;
    int i;
    for (i = 0; i < RP_KEYLEN; i++) {
        h = (h ^ p[i]) * 16777619u;
    }
    return ((h ^ (h >> 15)) & (RP_SIZE / RP_WAYS - 1)) * RP_WAYS;
}

/* watch_cb: at the start of an iteration (replay or record) or at its end */
static void rp_watch(armm4_t *c)
{
    rp_entry_t *e;
    int i;

    if (!rp_recording) {
        /* start of an iteration */
        cpu.watch_pc = 0xffffffff;
        rp_gen = cpu.ram_gen;
        rp_make_key(&rp_cur);
        e = &rp_table[rp_hash(&rp_cur)];
        for (i = 0; i < RP_WAYS; i++, e++) {
            if (e->valid && e->gen == rp_gen && e->regs[7] == rp_cur.regs[7] && e->bus[0] == rp_cur.bus[0]
                && memcmp(&e->start_pc, &rp_cur.start_pc, sizeof(uint32_t) * RP_KEYLEN) == 0) {
                break;
            }
        }
        if (i < RP_WAYS) {
            if (cpu.cycles + e->delta >= run_target) {
                return;     /* would end past this run: interpret it */
            }
            for (i = 0; i < e->nio; i++) {
                io_write(NULL, e->io[i].a, e->io[i].v, e->io[i].size);
            }
            memcpy(cpu.r, e->end_regs, sizeof(e->end_regs));
            cpu.n = e->end_flags[0] & 1;
            cpu.z = (e->end_flags[0] >> 1) & 1;
            cpu.c = (e->end_flags[0] >> 2) & 1;
            cpu.v = (e->end_flags[0] >> 3) & 1;
            cpu.q = (e->end_flags[0] >> 4) & 1;
            cpu.ge = e->end_flags[1];
            cpu.it = e->end_flags[2];
            cpu.r[15] = e->end_pc;
            cpu.cycles += e->delta;
            last_pb_pc = e->pb_pc;
            last_pb_val = e->pb_val;
            last_pb_cycles = cpu.cycles - e->pb_dcycles;
            return;
        }
        /* record it */
        rp_recording = 1;
        rp_abort = 0;
        rp_cur.nio = 0;
        rp_start_cycles = cpu.cycles;
        rp_start_gen = cpu.ram_gen;
        rp_start_capped = cpu.skip_capped;
        rp_start_ppb = cpu.ppb_other;
        rp_start_cyccnt = armm4_read(&cpu, 0xe0001004, 4);
        cpu.ppb_other = rp_start_ppb;   /* that read does not count */
        rp_mindist = 0xffffffffu;
        cpu.watch_pc = rp_poll_pc;
        return;
    }

    /* end of the iteration being recorded: back at the PHI2 poll */
    rp_stop();
    if (rp_abort || rp_mindist <= 8 || cpu.ram_gen != rp_start_gen || cpu.ppb_other != rp_start_ppb
        || cpu.skip_capped != rp_start_capped || cpu.ipsr != 0) {
        return;
    }
    for (i = 0; i < 15; i++) {
        if (cpu.r[i] - rp_start_cyccnt < (uint32_t)(cpu.cycles - rp_start_cycles) + 0x1000) {
            return;     /* looks like a time stamp */
        }
    }
    rp_cur.end_pc = cpu.r[15];
    memcpy(rp_cur.end_regs, cpu.r, sizeof(rp_cur.end_regs));
    rp_cur.end_flags[0] = rp_flags();
    rp_cur.end_flags[1] = cpu.ge;
    rp_cur.end_flags[2] = cpu.it;
    rp_cur.delta = (uint32_t)(cpu.cycles - rp_start_cycles);
    rp_cur.pb_pc = last_pb_pc;
    rp_cur.pb_val = last_pb_val;
    rp_cur.pb_dcycles = (uint32_t)(cpu.cycles - last_pb_cycles);
    rp_cur.valid = 1;
    rp_cur.gen = rp_gen;
    {
        /* free way of the set, or the next one in turn */
        static unsigned int victim = 0;
        rp_entry_t *set = &rp_table[rp_hash(&rp_cur)];
        for (i = 0; i < RP_WAYS && set[i].valid && set[i].gen == rp_gen; i++) {
        }
        if (i == RP_WAYS) {
            i = (int)(victim++ % RP_WAYS);
        }
        set[i] = rp_cur;
    }
}

/* a bus loop poll at instruction address pc has seen PHI2 go low */
static void rp_edge(uint32_t pc)
{
    uint32_t hw;

    if (!rp_enabled || !rp_table || rp_recording) {
        return;
    }
    hw = armm4_read(&cpu, pc, 2);
    rp_poll_pc = pc;
    cpu.watch_pc = pc + (((hw & 0xe000) == 0xe000 && (hw & 0x1800)) ? 4 : 2);
    cpu.watch_cb = rp_watch;
}

/* peripheral access by the iteration being recorded */
static inline void rp_check_io(uint32_t a, int is_write, uint32_t v, int size)
{
    if (!rp_recording) {
        return;
    }
    if (a - 0x400ff000u >= 0x140u) {
        rp_abort = 1;
        return;
    }
    if (!is_write && (a & 0x3f) == 0x10 && a < 0x400ff100) {
        /* bus input (ports A-D; E is only the button): how close to a PHI2 edge? */
        uint64_t half = r16 >> 1;
        uint64_t rem = (cpu.cycles << 16) % half;
        uint32_t d = (uint32_t)((rem < half - rem ? rem : half - rem) >> 16);
        if (d < rp_mindist) {
            rp_mindist = d;
        }
    }
    if (is_write) {
        if (rp_cur.nio >= RP_MAXIO) {
            rp_abort = 1;
            return;
        }
        rp_cur.io[rp_cur.nio].a = a;
        rp_cur.io[rp_cur.nio].v = v;
        rp_cur.io[rp_cur.nio].size = size;
        rp_cur.nio++;
    }
}

/* ------------------------------------------------------------------------- */
/* peripherals */

static uint32_t mcg_s(void)
{
    uint8_t c1 = *reg(0x40064000) & 0xff, c6 = (*reg(0x40064004) >> 8) & 0xff;
    uint32_t s = 0x02 | 0x40;
    int clks = c1 >> 6;
    if (c1 & 4) {
        s |= 0x10;
    }
    if (c6 & 0x40) {
        s |= 0x20;
    }
    if (clks == 0) {
        s |= (c6 & 0x40) ? 0x0c : 0;
    } else {
        s |= clks << 2;
    }
    return s;
}

/* PIT runs from the bus clock, CPU / 2 */
static uint32_t pit_cval(int ch)
{
    uint32_t ld = *reg(0x40037100 + ch * 16) + 1;
    uint64_t el = (cpu.cycles - pit_base[ch]) / 2;
    return (uint32_t)(ld - 1 - (el % ld));
}

static void pit_update(void)
{
    int ch;
    if (*reg(0x40037000) & 2) {
        return; /* MDIS */
    }
    for (ch = 0; ch < 4; ch++) {
        uint32_t tctrl = *reg(0x40037108 + ch * 16);
        uint64_t ld = (uint64_t)*reg(0x40037100 + ch * 16) + 1;
        if (!(tctrl & 1)) {
            continue;
        }
        if ((cpu.cycles - pit_base[ch]) / 2 >= ld) {
            pit_base[ch] += ((cpu.cycles - pit_base[ch]) / 2 / ld) * ld * 2;
            *reg(0x4003710c + ch * 16) |= 1;
        }
        if ((tctrl & 2) && (*reg(0x4003710c + ch * 16) & 1)) {
            armm4_set_pending(&cpu, ARMM4_EXC_IRQ(52 + ch), 1);
        }
    }
}

/* The RTC runs on the coin cell: it keeps UTC (the firmware applies its
   own time zone setting), plus what the firmware set. */
static int64_t rtc_offset = 0;

static int64_t host_utc_time(void)
{
    return (int64_t)time(NULL);
}

static uint32_t rtc_seconds(void)
{
    return (uint32_t)(host_utc_time() + rtc_offset);
}

static uint32_t io_read(void *ctx, uint32_t a, int size)
{
    uint32_t v, sh = (a & 3) * 8, w = a & ~3u;

    rp_check_io(a, 0, 0, size);

    /* GPIO first: the bus loops read it all the time */
    if (w - 0x400ff000u < 0x140u) {
        int port = (w - 0x400ff000) >> 6, r = w & 0x3f;
        if (r == 0x10) {
            v = gpio_input(port);
            if (log_level > 2 && acc_cycle != (uint64_t)-1) {
                int hh; uint64_t kk = arm_to_c64(cpu.cycles, &hh);
                fprintf(stderr, "  rd P%c=%08x pc=%05x t=%llu k=%llu acc=%llu h=%d\n", 'A' + port, v, cpu.r[15],
                        (unsigned long long)(cpu.cycles - c64_to_arm(acc_cycle)), (unsigned long long)kk, (unsigned long long)acc_cycle, hh);
            }
            if (port == 1) {
                /* busy wait on PB0/PB3: the same read in a tight loop that
                   still sees the same value.  A changed value is an edge
                   the loop was waiting for, it must not be skipped. */
                if (cpu.r[15] == last_pb_pc && cpu.cycles - last_pb_cycles < 24 && v == last_pb_val) {
                    skip_wait();
                    v = gpio_input(port);
                }
                if (!(v & 1) && (last_pb_val & 1) && cpu.r[15] == last_pb_pc && cpu.primask) {
                    idle_skip();
                    rp_edge(cpu.r[15] - 4);
                }
                last_pb_pc = cpu.r[15];
                last_pb_cycles = cpu.cycles;
                last_pb_val = v;
            }
        } else {
            v = *reg(w);
        }
        v >>= sh;
        return size == 4 ? v : v & ((1u << (size * 8)) - 1);
    }
    if (a >= 0x14000000 && a < 0x14000000 + FLEXRAM_SIZE) {
        uint32_t o = a & (FLEXRAM_SIZE - 1);
        v = flexram[o];
        if (size > 1) {
            v |= flexram[(o + 1) & (FLEXRAM_SIZE - 1)] << 8;
        }
        if (size > 2) {
            v |= (flexram[(o + 2) & (FLEXRAM_SIZE - 1)] << 16) | ((uint32_t)flexram[(o + 3) & (FLEXRAM_SIZE - 1)] << 24);
        }
        return v;
    }
    if (a < 0x40000000 || a >= 0x40100000) {
        return 0;
    }
    if (w >= 0x400b1000 && w < 0x400b1100) {
        v = k64sdhc_read(&sd, w & 0xff);
        armm4_set_pending(&cpu, ARMM4_EXC_IRQ(81), k64sdhc_irq_line(&sd));
    } else if (w == 0x40020000) {
        v = (*reg(w) & 0xffff0000) | 0x80 | (0x03 << 8);  /* CCIF, RAMRDY|EEERDY */
    } else if (w == 0x40064004) {
        v = (*reg(w) & 0xff00ffff) | (mcg_s() << 16);
    } else if (w == 0x4007e000) {
        uint32_t pm = (*reg(w) >> 8) & 0xff;
        v = (*reg(w) & 0x00ffffff) | ((((pm >> 5) & 3) == 3 ? 0x80u : 0x01u) << 24);
    } else if (w == 0x4007d000) {
        v = *reg(w) | 0x04000000;
    } else if (w >= 0x40037100 && w < 0x40037140) {
        int ch = (w - 0x40037100) >> 4;
        pit_update();
        v = ((w & 15) == 4) ? pit_cval(ch) : *reg(w);
    } else if (w == 0x4003d000) {
        v = (*reg(0x4003d014) & 0x10) ? rtc_seconds() : *reg(w);
    } else if (w == 0x4003b000 || w == 0x400bb000) {
        v = *reg(w) | 0x80;     /* ADC: conversion complete */
    } else {
        v = *reg(w);
    }
    v >>= sh;
    return size == 4 ? v : v & ((1u << (size * 8)) - 1);
}

static void io_write(void *ctx, uint32_t a, uint32_t value, int size)
{
    uint32_t sh = (a & 3) * 8, w = a & ~3u, m, *p;

    rp_check_io(a, 1, value, size);

    if (w == 0x4003d000 && size == 4) {
        /* RTC_TSR: the firmware sets the clock */
        rtc_offset = (int64_t)value - host_utc_time();
    }
    if (a >= 0x14000000 && a < 0x14000000 + FLEXRAM_SIZE) {
        int i;
        for (i = 0; i < size; i++) {
            flexram[(a + i) & (FLEXRAM_SIZE - 1)] = (uint8_t)(value >> (8 * i));
        }
        if (eeprom_file) {
            FILE *f = fopen(eeprom_file, "wb");
            if (f) {
                fwrite(flexram, 1, FLEXRAM_SIZE, f);
                fclose(f);
            }
        }
        return;
    }
    if (a < 0x40000000 || a >= 0x40100000) {
        return;
    }
    m = (size == 4) ? 0xffffffff : (((1u << (size * 8)) - 1) << sh);
    value = (value << sh) & m;
    p = reg(w);

    if (w >= 0x400ff000 && w < 0x400ff140) {
        int port = (w - 0x400ff000) >> 6, r = w & 0x3f;
        uint32_t *pdor = reg(0x400ff000 + port * 0x40);
        switch (r) {
            case 0x04: *pdor |= value; break;
            case 0x08: *pdor &= ~value; break;
            case 0x0c: *pdor ^= value; break;
            case 0x10: break;
            default: *p = (*p & ~m) | value; break;
        }
        if (log_level > 2 && acc_cycle != (uint64_t)-1) {
            fprintf(stderr, "  wr P%c+%02x=%08x pc=%05x t=%llu\n", 'A' + port, (unsigned int)r, value, cpu.r[15], (unsigned long long)(cpu.cycles - c64_to_arm(acc_cycle)));
        }
        if (port == 1 || port == 4) {
            update_lines();
        }
        return;
    }
    if (w >= 0x400b1000 && w < 0x400b1100) {
        if (size != 4) {
            value = (k64sdhc_read(&sd, w & 0xff) & ~m) | value;
        }
        k64sdhc_write(&sd, w & 0xff, value);
        armm4_set_pending(&cpu, ARMM4_EXC_IRQ(81), k64sdhc_irq_line(&sd));
        return;
    }
    if (w >= 0x40037100 && w < 0x40037140) {
        int ch = (w - 0x40037100) >> 4;
        pit_update();
        if ((w & 15) == 0xc) {
            *p &= ~value;   /* TFLG: write 1 to clear */
            armm4_set_pending(&cpu, ARMM4_EXC_IRQ(52 + ch), 0);
            return;
        }
        if ((w & 15) == 8 && (value & 1) && !(*p & 1)) {
            pit_base[ch] = cpu.cycles;
        }
        if ((w & 15) == 0) {
            pit_base[ch] = cpu.cycles;
        }
    }
    if (w == 0x40020000) {
        /* FSTAT: write 1 to clear errors; commands complete at once */
        *p = (*p & ~m) | (value & ~0xffu & m);
        return;
    }
    *p = (*p & ~m) | value;
}

/* ------------------------------------------------------------------------- */
/* running */

static void run_until(uint64_t target)
{
    run_target = target;
    cpu.skip_limit = target;
    while (cpu.cycles < target && !cpu.fault) {
        uint64_t n = target - cpu.cycles;
        if (n > 2000) {
            n = 2000;
        }
        if (cpu.wfi) {
            cpu.cycles += n;
            cpu.wfi = 0;
        } else {
            armm4_run(&cpu, (int)n);
        }
        pit_update();
    }
    if (cpu.watch_pc != 0xffffffff) {
        rp_stop();      /* an iteration is not followed across runs */
    }
    if (cpu.fault && log_level) {
        fprintf(stderr, "bbsoc: cpu fault %u at %08x\n", cpu.fault, cpu.fault_pc);
    }
}

void bbsoc_advance(uint64_t clk)
{
    if (!fw_loaded || clk < clk0) {
        return;
    }
    run_until(c64_to_arm(clk - clk0));
}

int bbsoc_bus_read(uint64_t clk, uint16_t addr, int sel)
{
    uint64_t rel;
    if (!fw_loaded || clk < clk0) {
        return -1;
    }
    rel = clk - clk0;
    run_until(c64_to_arm(rel));
    acc_cycle = rel;
    acc_addr = addr;
    acc_write = 0;
    acc_sel = sel;
    run_until(c64_to_arm(rel + 1));
    acc_cycle = (uint64_t)-1;
    if (*reg(0x400ff0d4) & 0xff) {
        bus_data = (uint8_t)*reg(0x400ff0c0);
        return bus_data;
    }
    return -1;
}

void bbsoc_bus_write(uint64_t clk, uint16_t addr, uint8_t value, int sel)
{
    uint64_t rel;
    if (!fw_loaded || clk < clk0) {
        return;
    }
    rel = clk - clk0;
    run_until(c64_to_arm(rel));
    acc_cycle = rel;
    acc_addr = addr;
    acc_write = 1;
    acc_sel = sel;
    bus_data = value;
    run_until(c64_to_arm(rel + 1));
    acc_cycle = (uint64_t)-1;
}

/* ------------------------------------------------------------------------- */

static int load_hex(const char *fn)
{
    FILE *f = fopen(fn, "r");
    char line[600];
    uint32_t ext = 0;
    int n = 0;

    if (!f) {
        return -1;
    }
    memset(flash, 0xff, FLASH_SIZE);
    while (fgets(line, sizeof line, f)) {
        unsigned cnt, addr, type, i, b;
        if (line[0] != ':' || sscanf(line + 1, "%2x%4x%2x", &cnt, &addr, &type) != 3) {
            continue;
        }
        if (type == 0) {
            for (i = 0; i < cnt; i++) {
                if (sscanf(line + 9 + 2 * i, "%2x", &b) != 1) {
                    break;
                }
                if (ext + addr + i < FLASH_SIZE) {
                    flash[ext + addr + i] = (uint8_t)b;
                    n++;
                }
            }
        } else if (type == 2) {
            sscanf(line + 9, "%4x", &addr);
            ext = addr << 4;
        } else if (type == 4) {
            sscanf(line + 9, "%4x", &addr);
            ext = addr << 16;
        } else if (type == 1) {
            break;
        }
    }
    fclose(f);
    return n > 0x1000 ? 0 : -1;
}

static uint32_t sd_mem_read(void *c, uint32_t a, int s)
{
    return armm4_read(&cpu, a, s);
}

static void sd_mem_write(void *c, uint32_t a, uint32_t v, int s)
{
    armm4_write(&cpu, a, v, s);
}

static int alloc_mem(void)
{
    if (!flash) {
        flash = malloc(FLASH_SIZE);
        ram = malloc(RAM_SIZE);
        regs = malloc(0x100000);
        if (!flash || !ram || !regs) {
            return -1;
        }
        rp_table = calloc(RP_SIZE, sizeof(rp_entry_t));
        k64sdhc_init(&sd);
        sd.mem_read = sd_mem_read;
        sd.mem_write = sd_mem_write;
    }
    return 0;
}

int bbsoc_load_firmware(const char *hexfile)
{
    if (alloc_mem() < 0) {
        return -1;
    }
    fw_loaded = (load_hex(hexfile) == 0);
    return fw_loaded ? 0 : -1;
}

int bbsoc_set_sdcard(const char *imagefile)
{
    if (alloc_mem() < 0) {
        return -1;
    }
    if (!imagefile || !*imagefile) {
        k64sdhc_close(&sd);
        return 0;
    }
    return k64sdhc_open(&sd, imagefile);
}

int bbsoc_set_eeprom(const char *file)
{
    FILE *f;
    free(eeprom_file);
    eeprom_file = NULL;
    memset(flexram, 0xff, sizeof(flexram));
    if (!file || !*file) {
        return 0;
    }
    eeprom_file = malloc(strlen(file) + 1);
    strcpy(eeprom_file, file);
    f = fopen(file, "rb");
    if (f) {
        if (fread(flexram, 1, sizeof(flexram), f) != sizeof(flexram)) {
            /* short file: keep the rest erased */
        }
        fclose(f);
    }
    return 0;
}

void bbsoc_set_lines_callback(bbsoc_lines_cb_t cb)
{
    lines_cb = cb;
}

void bbsoc_set_c64_clock(uint32_t hz)
{
    r16 = (uint64_t)CPU_HZ * 65536 / hz;
#ifdef __SIZEOF_INT128__
    r16_inv = (uint64_t)(((unsigned __int128)1 << 64) / r16);
#endif
}

void bbsoc_power_on(uint64_t clk)
{
    if (!fw_loaded) {
        return;
    }
    clk0 = clk;
#ifdef __SIZEOF_INT128__
    r16_inv = (uint64_t)(((unsigned __int128)1 << 64) / r16);
#endif
    memset(ram, 0, RAM_SIZE);
    memset(regs, 0, 0x100000);
    /* the RTC has its own battery: oscillator on, counter running */
    *reg(0x4003d010) = 0x1500;  /* RTC_CR */
    *reg(0x4003d014) = 0x10;    /* RTC_SR: time counter enabled, time valid */
    memset(pit_base, 0, sizeof(pit_base));
    armm4_init(&cpu);
    cpu.flash = flash;
    cpu.flash_size = FLASH_SIZE;
    cpu.ram = ram;
    cpu.ram_base = RAM_BASE;
    cpu.ram_size = RAM_SIZE;
    cpu.io_read = io_read;
    cpu.io_write = io_write;
    armm4_reset(&cpu);
    k64sdhc_reset(&sd);
    acc_cycle = (uint64_t)-1;
    out_lines = 0;
    last_pb_pc = 0;
    idle_k = (uint64_t)-1;
    rp_stop();
    if (rp_table) {
        memset(rp_table, 0, sizeof(rp_entry_t) * RP_SIZE);
    }
    rp_gen = cpu.ram_gen;
    update_lines();
}

void bbsoc_shutdown(void)
{
    k64sdhc_close(&sd);
    free(flash);
    free(rp_table);
    rp_table = NULL;
    free(ram);
    free(regs);
    free(eeprom_file);
    flash = ram = NULL;
    regs = NULL;
    eeprom_file = NULL;
    fw_loaded = 0;
}

void bbsoc_button(int pressed)
{
    button = pressed;
}

int bbsoc_lines(void)
{
    return out_lines;
}

void bbsoc_set_replay(int on)
{
    rp_enabled = on;
    rp_stop();
}

void bbsoc_set_log(int level)
{
    extern int k64sdhc_log;
    log_level = level;
    k64sdhc_log = level > 1;
}

/* debugging */
void bbsoc_debug_dump_ram(const char *fn)
{
    FILE *f = fopen(fn, "wb");
    if (f) {
        fwrite(ram, 1, RAM_SIZE, f);
        fclose(f);
    }
}

void bbsoc_debug_profile(uint64_t clk)
{
    static uint32_t hist[0x40000 / 2];
    uint64_t target = c64_to_arm(clk - clk0);
    uint64_t steps = 0;
    int i;
    run_target = target;
    cpu.skip_limit = target;
    while (cpu.cycles < target) {
        if (cpu.r[15] < 0x40000) {
            hist[cpu.r[15] >> 1]++;
        }
        armm4_step(&cpu);
        steps++;
        if ((steps & 1023) == 0) {
            pit_update();
        }
    }
    fprintf(stderr, "steps %llu\n", (unsigned long long)steps);
    for (i = 0; i < 0x20000; i++) {
        if (hist[i] > steps / 50) {
            fprintf(stderr, "  %05x %u\n", (unsigned int)(i * 2), hist[i]);
        }
    }
}
uint32_t bbsoc_pc(void)
{
    return cpu.r[15];
}

uint64_t bbsoc_cycles(void)
{
    return cpu.cycles;
}

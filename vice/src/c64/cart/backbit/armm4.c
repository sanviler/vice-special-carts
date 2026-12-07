/*
 * armm4.c - Small ARM Cortex-M4 (ARMv7E-M, Thumb-2, single precision FPU)
 *           interpreter, used to run cartridge firmware (BackBit).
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
 *  Notes:
 *  - written from the ARMv7-M Architecture Reference Manual (DDI 0403E).
 *  - one instruction = one cycle; the cycle counter is only used for
 *    SysTick and DWT_CYCCNT, exact Cortex-M4 timing is not modelled.
 *  - NVIC, SCB, SysTick and DWT_CYCCNT are handled here, everything else
 *    outside flash and RAM goes to the io callbacks.
 */

#include <math.h>
#include <string.h>
#include <stdio.h>

#include "armm4.h"

/* ------------------------------------------------------------------------- */
/* system registers handled by the core */

static uint32_t nvic_enabled[4];
static uint32_t active[4];
static uint32_t systick_csr, systick_rvr;
static uint64_t systick_base;       /* cycle count at which the counter was (re)loaded */
static uint32_t cyccnt_offset;
static uint32_t dwt_ctrl;
static uint32_t scb_ccr = 0x200, scb_aircr = 0xfa050000, scb_scr;
static uint32_t fpccr = 0xc0000000, fpcar;
static int irq_dirty = 1;   /* interrupt state changed since the last check */

#define BIT_SET(a, n)   ((a)[(n) >> 5] |= (1u << ((n) & 31)))
#define BIT_CLR(a, n)   ((a)[(n) >> 5] &= ~(1u << ((n) & 31)))
#define BIT_TST(a, n)   (((a)[(n) >> 5] >> ((n) & 31)) & 1)

#define CONTROL_SPSEL   2
#define CONTROL_FPCA    4

/* ------------------------------------------------------------------------- */
/* memory */

static uint32_t ppb_read(armm4_t *cpu, uint32_t addr);
static void ppb_write(armm4_t *cpu, uint32_t addr, uint32_t value);

static inline int in_ram(armm4_t *cpu, uint32_t addr, int size)
{
    return (addr - cpu->ram_base) <= cpu->ram_size - (uint32_t)size;
}

static uint32_t raw_read(armm4_t *cpu, uint32_t addr, int size)
{
    const uint8_t *p;

    if (addr < cpu->flash_size) {
        if (addr + (uint32_t)size > cpu->flash_size) {
            return 0xffffffff;
        }
        p = cpu->flash + addr;
    } else if (in_ram(cpu, addr, size)) {
        p = cpu->ram + (addr - cpu->ram_base);
    } else if (addr >= 0xe0000000) {
        return ppb_read(cpu, addr & ~3u) >> ((addr & 3) * 8);
    } else {
        return cpu->io_read(cpu->ctx, addr, size);
    }
    switch (size) {
        case 1: return p[0];
        case 2: return p[0] | (p[1] << 8);
        default: return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
    }
}

static void raw_write(armm4_t *cpu, uint32_t addr, uint32_t value, int size)
{
    uint8_t *p;

    if (in_ram(cpu, addr, size)) {
        cpu->ram_gen++;
        p = cpu->ram + (addr - cpu->ram_base);
        p[0] = (uint8_t)value;
        if (size > 1) {
            p[1] = (uint8_t)(value >> 8);
            if (size > 2) {
                p[2] = (uint8_t)(value >> 16);
                p[3] = (uint8_t)(value >> 24);
            }
        }
    } else if (addr < cpu->flash_size) {
        /* writes to flash are ignored (the flash controller is in the SoC) */
    } else if (addr >= 0xe0000000) {
        ppb_write(cpu, addr & ~3u, value);
    } else {
        cpu->io_write(cpu->ctx, addr, value, size);
    }
}

/* bit-band regions: 0x22000000 -> 0x20000000, 0x42000000 -> 0x40000000 */
static inline int is_bitband(uint32_t addr)
{
    uint32_t t = addr & 0xfe000000;
    return t == 0x22000000 || t == 0x42000000;
}

static inline uint32_t bb_target(uint32_t addr, int *bit)
{
    uint32_t off = addr & 0x01ffffff;
    *bit = (off >> 2) & 7;
    return (addr & 0xf0000000) + (off >> 5);
}

uint32_t armm4_read(armm4_t *cpu, uint32_t addr, int size)
{
    /* fast path: aligned access to flash or RAM */
    if (!(addr & (size - 1))) {
        const uint8_t *p = NULL;
        if (addr < cpu->flash_size) {
            p = cpu->flash + addr;
        } else if (in_ram(cpu, addr, size)) {
            p = cpu->ram + (addr - cpu->ram_base);
        }
        if (p) {
            switch (size) {
                case 1: return p[0];
                case 2: return p[0] | (p[1] << 8);
                default: return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
            }
        }
        /* peripherals (not the bit-band alias) */
        if (addr - 0x40000000u < 0x02000000u) {
            return cpu->io_read(cpu->ctx, addr, size);
        }
    }
    if (is_bitband(addr)) {
        int bit;
        uint32_t t = bb_target(addr, &bit);
        return (raw_read(cpu, t, 1) >> bit) & 1;
    }
    if (addr & (size - 1)) {
        /* unaligned access, done byte by byte */
        uint32_t v = 0;
        int i;
        for (i = 0; i < size; i++) {
            v |= raw_read(cpu, addr + i, 1) << (8 * i);
        }
        return v;
    }
    return raw_read(cpu, addr, size);
}

void armm4_write(armm4_t *cpu, uint32_t addr, uint32_t value, int size)
{
    if (is_bitband(addr)) {
        int bit;
        uint32_t t = bb_target(addr, &bit);
        uint32_t v = raw_read(cpu, t, 1);
        v = (value & 1) ? (v | (1u << bit)) : (v & ~(1u << bit));
        raw_write(cpu, t, v, 1);
        return;
    }
    if (addr & (size - 1)) {
        int i;
        for (i = 0; i < size; i++) {
            raw_write(cpu, addr + i, value >> (8 * i), 1);
        }
        return;
    }
    raw_write(cpu, addr, value, size);
}

#define RD8(a)      armm4_read(cpu, (a), 1)
#define RD16(a)     armm4_read(cpu, (a), 2)

/* instruction fetch: code runs from flash (or RAM) */
static inline uint32_t fetch16(armm4_t *cpu, uint32_t a)
{
    if (a < cpu->flash_size - 1 && !(a & 1)) {
        return cpu->flash[a] | (cpu->flash[a + 1] << 8);
    }
    return armm4_read(cpu, a, 2);
}
#define RD32(a)     armm4_read(cpu, (a), 4)
#define WR8(a, v)   armm4_write(cpu, (a), (v), 1)
#define WR16(a, v)  armm4_write(cpu, (a), (v), 2)
#define WR32(a, v)  armm4_write(cpu, (a), (v), 4)

/* ------------------------------------------------------------------------- */
/* SysTick, NVIC, SCB */

static uint32_t systick_cvr(armm4_t *cpu)
{
    uint64_t el;
    uint32_t reload = (systick_rvr & 0xffffff) + 1;
    if (!(systick_csr & 1)) {
        return 0;
    }
    el = cpu->cycles - systick_base;
    return (uint32_t)(reload - 1 - (el % reload));
}

static void systick_update(armm4_t *cpu)
{
    uint32_t reload;
    if (!(systick_csr & 1)) {
        return;
    }
    reload = (systick_rvr & 0xffffff) + 1;
    if (cpu->cycles - systick_base >= reload) {
        systick_base += ((cpu->cycles - systick_base) / reload) * reload;
        systick_csr |= 0x10000;
        if (systick_csr & 2) {
            BIT_SET(cpu->pending, ARMM4_EXC_SYSTICK);
            irq_dirty = 1;
        }
    }
}

static uint32_t ppb_read(armm4_t *cpu, uint32_t addr)
{
    int i;
    uint32_t v;

    if (addr != 0xe0001004) {
        cpu->ppb_other++;
    }

    if (addr >= 0xe000e100 && addr < 0xe000e110) {
        return nvic_enabled[(addr - 0xe000e100) >> 2];
    }
    if (addr >= 0xe000e180 && addr < 0xe000e190) {
        return nvic_enabled[(addr - 0xe000e180) >> 2];
    }
    if (addr >= 0xe000e200 && addr < 0xe000e210) {
        i = (addr - 0xe000e200) >> 2;
        return (cpu->pending[i] >> 16) | (i < 3 ? cpu->pending[i + 1] << 16 : 0);
    }
    if (addr >= 0xe000e280 && addr < 0xe000e290) {
        i = (addr - 0xe000e280) >> 2;
        return (cpu->pending[i] >> 16) | (i < 3 ? cpu->pending[i + 1] << 16 : 0);
    }
    if (addr >= 0xe000e400 && addr < 0xe000e470) {
        i = 16 + (addr - 0xe000e400);
        return cpu->prio[i] | (cpu->prio[i + 1] << 8) | (cpu->prio[i + 2] << 16) | ((uint32_t)cpu->prio[i + 3] << 24);
    }
    switch (addr) {
        case 0xe0001000: return dwt_ctrl;
        case 0xe0001004: return (uint32_t)cpu->cycles + cyccnt_offset;
        case 0xe000e010:
            systick_update(cpu);
            v = systick_csr;
            systick_csr &= ~0x10000;
            return v;
        case 0xe000e014: return systick_rvr;
        case 0xe000e018:
            {
                /* polling the SysTick counter (micros(), delay()): when the
                   same instruction polls again soon, let time pass up to the
                   next SysTick wrap */
                static uint32_t last_pc;
                static uint64_t last_cyc;
                uint32_t pc = cpu->r[15];
                if (pc == last_pc && cpu->cycles - last_cyc < 64 && (systick_csr & 1)) {
                    uint64_t to = cpu->cycles + systick_cvr(cpu);
                    if (to > cpu->skip_limit) {
                        to = cpu->skip_limit;
                    }
                    if (to > cpu->cycles) {
                        cpu->cycles = to;
                        systick_update(cpu);
                    }
                }
                last_pc = pc;
                last_cyc = cpu->cycles;
                return systick_cvr(cpu);
            }
        case 0xe000ed00: return 0x410fc241;     /* CPUID: Cortex-M4 r0p1 */
        case 0xe000ed04:
            v = cpu->ipsr & 0x1ff;
            if (BIT_TST(cpu->pending, ARMM4_EXC_PENDSV)) {
                v |= 1u << 28;
            }
            if (BIT_TST(cpu->pending, ARMM4_EXC_SYSTICK)) {
                v |= 1u << 26;
            }
            return v;
        case 0xe000ed08: return cpu->vtor;
        case 0xe000ed0c: return scb_aircr;
        case 0xe000ed10: return scb_scr;
        case 0xe000ed14: return scb_ccr;
        case 0xe000ed18: return cpu->prio[4] | (cpu->prio[5] << 8) | (cpu->prio[6] << 16) | ((uint32_t)cpu->prio[7] << 24);
        case 0xe000ed1c: return cpu->prio[8] | (cpu->prio[9] << 8) | (cpu->prio[10] << 16) | ((uint32_t)cpu->prio[11] << 24);
        case 0xe000ed20: return cpu->prio[12] | (cpu->prio[13] << 8) | (cpu->prio[14] << 16) | ((uint32_t)cpu->prio[15] << 24);
        case 0xe000ed88: return cpu->cpacr;
        case 0xe000edf0: return 0x03000000;     /* DHCSR: no debugger */
        case 0xe000edfc: return 0;              /* DEMCR */
        case 0xe000ef34: return fpccr;
        case 0xe000ef38: return fpcar;
        default:
            break;
    }
    return 0;
}

static void ppb_write(armm4_t *cpu, uint32_t addr, uint32_t value)
{
    int i;

    irq_dirty = 1;
    cpu->ppb_other++;

    if (addr >= 0xe000e100 && addr < 0xe000e110) {
        nvic_enabled[(addr - 0xe000e100) >> 2] |= value;
        return;
    }
    if (addr >= 0xe000e180 && addr < 0xe000e190) {
        nvic_enabled[(addr - 0xe000e180) >> 2] &= ~value;
        return;
    }
    if (addr >= 0xe000e200 && addr < 0xe000e210) {
        i = (addr - 0xe000e200) >> 2;
        cpu->pending[i] |= value << 16;
        if (i < 3) {
            cpu->pending[i + 1] |= value >> 16;
        }
        return;
    }
    if (addr >= 0xe000e280 && addr < 0xe000e290) {
        i = (addr - 0xe000e280) >> 2;
        cpu->pending[i] &= ~(value << 16);
        if (i < 3) {
            cpu->pending[i + 1] &= ~(value >> 16);
        }
        return;
    }
    if (addr >= 0xe000e400 && addr < 0xe000e470) {
        i = 16 + (addr - 0xe000e400);
        cpu->prio[i] = (uint8_t)value;
        cpu->prio[i + 1] = (uint8_t)(value >> 8);
        cpu->prio[i + 2] = (uint8_t)(value >> 16);
        cpu->prio[i + 3] = (uint8_t)(value >> 24);
        return;
    }
    switch (addr) {
        case 0xe0001000: dwt_ctrl = value; break;
        case 0xe0001004: cyccnt_offset = value - (uint32_t)cpu->cycles; break;
        case 0xe000e010:
            if ((value & 1) && !(systick_csr & 1)) {
                systick_base = cpu->cycles;
            }
            systick_csr = (systick_csr & 0x10000) | (value & 7);
            break;
        case 0xe000e014: systick_rvr = value & 0xffffff; break;
        case 0xe000e018:
            systick_base = cpu->cycles;
            systick_csr &= ~0x10000;
            break;
        case 0xe000ed04:
            if (value & (1u << 28)) {
                BIT_SET(cpu->pending, ARMM4_EXC_PENDSV);
            }
            if (value & (1u << 27)) {
                BIT_CLR(cpu->pending, ARMM4_EXC_PENDSV);
            }
            if (value & (1u << 26)) {
                BIT_SET(cpu->pending, ARMM4_EXC_SYSTICK);
            }
            if (value & (1u << 25)) {
                BIT_CLR(cpu->pending, ARMM4_EXC_SYSTICK);
            }
            if (value & (1u << 31)) {
                BIT_SET(cpu->pending, ARMM4_EXC_NMI);
            }
            break;
        case 0xe000ed08: cpu->vtor = value & 0xffffff80; break;
        case 0xe000ed0c:
            if ((value >> 16) == 0x05fa) {
                scb_aircr = 0xfa050000 | (value & 0x700);
                if (value & 4) {
                    /* SYSRESETREQ */
                    armm4_reset(cpu);
                }
            }
            break;
        case 0xe000ed10: scb_scr = value; break;
        case 0xe000ed14: scb_ccr = value; break;
        case 0xe000ed18: case 0xe000ed1c: case 0xe000ed20:
            i = 4 + (addr - 0xe000ed18);
            cpu->prio[i] = (uint8_t)value;
            cpu->prio[i + 1] = (uint8_t)(value >> 8);
            cpu->prio[i + 2] = (uint8_t)(value >> 16);
            cpu->prio[i + 3] = (uint8_t)(value >> 24);
            break;
        case 0xe000ed88: cpu->cpacr = value; break;
        case 0xe000ef34: fpccr = value; break;
        case 0xe000ef38: fpcar = value; break;
        default:
            break;
    }
}

void armm4_set_pending(armm4_t *cpu, int exc, int on)
{
    irq_dirty = 1;
    if (on) {
        BIT_SET(cpu->pending, exc);
    } else {
        BIT_CLR(cpu->pending, exc);
    }
}

/* ------------------------------------------------------------------------- */
/* registers, flags */

static uint32_t next_pc;

static inline uint32_t get_xpsr(armm4_t *cpu)
{
    uint32_t it = cpu->it;
    return ((uint32_t)cpu->n << 31) | ((uint32_t)cpu->z << 30) | ((uint32_t)cpu->c << 29)
           | ((uint32_t)cpu->v << 28) | ((uint32_t)cpu->q << 27) | ((it & 3) << 25)
           | (1u << 24) | ((cpu->ge & 15) << 16) | (((it >> 2) & 0x3f) << 10) | (cpu->ipsr & 0x1ff);
}

static inline void set_apsr(armm4_t *cpu, uint32_t v)
{
    cpu->n = (v >> 31) & 1;
    cpu->z = (v >> 30) & 1;
    cpu->c = (v >> 29) & 1;
    cpu->v = (v >> 28) & 1;
    cpu->q = (v >> 27) & 1;
}

static inline void set_nz(armm4_t *cpu, uint32_t r)
{
    cpu->n = r >> 31;
    cpu->z = (r == 0);
}

static inline uint32_t add_with_carry(armm4_t *cpu, uint32_t x, uint32_t y, int cin, int setflags)
{
    uint64_t us = (uint64_t)x + y + cin;
    int64_t ss = (int64_t)(int32_t)x + (int32_t)y + cin;
    uint32_t r = (uint32_t)us;
    if (setflags) {
        set_nz(cpu, r);
        cpu->c = (us >> 32) & 1;
        cpu->v = ((int64_t)(int32_t)r != ss);
    }
    return r;
}

/* shift types */
enum { SR_LSL, SR_LSR, SR_ASR, SR_ROR, SR_RRX };

static inline uint32_t shift_c(uint32_t v, int type, int n, int cin, int *cout)
{
    uint32_t r;
    if (type == SR_RRX) {
        *cout = v & 1;
        return (v >> 1) | ((uint32_t)cin << 31);
    }
    if (n == 0) {
        *cout = cin;
        return v;
    }
    switch (type) {
        case SR_LSL:
            if (n > 32) {
                *cout = 0;
                return 0;
            }
            *cout = (n == 32) ? (v & 1) : ((v >> (32 - n)) & 1);
            return (n == 32) ? 0 : v << n;
        case SR_LSR:
            if (n > 32) {
                *cout = 0;
                return 0;
            }
            *cout = (v >> (n - 1)) & 1;
            return (n == 32) ? 0 : v >> n;
        case SR_ASR:
            if (n >= 32) {
                *cout = v >> 31;
                return (v & 0x80000000) ? 0xffffffff : 0;
            }
            *cout = (v >> (n - 1)) & 1;
            return (uint32_t)((int32_t)v >> n);
        default: /* ROR */
            n &= 31;
            r = n ? ((v >> n) | (v << (32 - n))) : v;
            *cout = r >> 31;
            return r;
    }
}

static inline void decode_imm_shift(int type, int imm5, int *st, int *sn)
{
    switch (type) {
        case 0: *st = SR_LSL; *sn = imm5; break;
        case 1: *st = SR_LSR; *sn = imm5 ? imm5 : 32; break;
        case 2: *st = SR_ASR; *sn = imm5 ? imm5 : 32; break;
        default:
            if (imm5 == 0) {
                *st = SR_RRX;
                *sn = 1;
            } else {
                *st = SR_ROR;
                *sn = imm5;
            }
            break;
    }
}

static inline uint32_t thumb_expand_imm_c(uint32_t imm12, int cin, int *cout)
{
    uint32_t v = imm12 & 0xff;
    if ((imm12 & 0xc00) == 0) {
        *cout = cin;
        switch ((imm12 >> 8) & 3) {
            case 0: return v;
            case 1: return v | (v << 16);
            case 2: return (v << 8) | (v << 24);
            default: return v | (v << 8) | (v << 16) | (v << 24);
        }
    } else {
        uint32_t u = 0x80 | (imm12 & 0x7f);
        int rot = (imm12 >> 7) & 0x1f;
        uint32_t r = (u >> rot) | (u << (32 - rot));
        *cout = r >> 31;
        return r;
    }
}

static inline int cond_pass(armm4_t *cpu, int cond)
{
    int r;
    switch (cond >> 1) {
        case 0: r = cpu->z; break;
        case 1: r = cpu->c; break;
        case 2: r = cpu->n; break;
        case 3: r = cpu->v; break;
        case 4: r = cpu->c && !cpu->z; break;
        case 5: r = (cpu->n == cpu->v); break;
        case 6: r = (cpu->n == cpu->v) && !cpu->z; break;
        default: r = 1; break;
    }
    if ((cond & 1) && cond != 15) {
        r = !r;
    }
    return r;
}

static inline int in_it(armm4_t *cpu)
{
    return (cpu->it & 0xf) != 0;
}

static inline int last_in_it(armm4_t *cpu)
{
    return (cpu->it & 0xf) == 8;
}

static inline void it_advance(armm4_t *cpu)
{
    if ((cpu->it & 7) == 0) {
        cpu->it = 0;
    } else {
        cpu->it = (cpu->it & 0xe0) | ((cpu->it << 1) & 0x1f);
    }
}

/* ------------------------------------------------------------------------- */
/* exceptions */

static int exec_priority(armm4_t *cpu)
{
    int p = 256, i;
    for (i = 1; i < 128; i++) {
        if (!active[i >> 5]) {
            i |= 31;
            continue;
        }
        if (BIT_TST(active, i)) {
            int ep = (i == ARMM4_EXC_HARDFAULT) ? -1 : (i == ARMM4_EXC_NMI ? -2 : cpu->prio[i]);
            if (ep < p) {
                p = ep;
            }
        }
    }
    if (cpu->basepri && (int)cpu->basepri < p) {
        p = cpu->basepri;
    }
    if (cpu->primask & 1) {
        p = 0 < p ? 0 : p;
        if (p == 0) {
            p = -0x10; /* only NMI / HardFault, keep below every configurable priority */
        }
    }
    if (cpu->faultmask & 1) {
        p = -1;
    }
    return p;
}

static void switch_sp(armm4_t *cpu, int to_psp)
{
    int cur_psp = (cpu->ipsr == 0) && (cpu->control & CONTROL_SPSEL);
    if (cur_psp == to_psp) {
        return;
    }
    if (cur_psp) {
        cpu->psp = cpu->r[13];
        cpu->r[13] = cpu->msp;
    } else {
        cpu->msp = cpu->r[13];
        cpu->r[13] = cpu->psp;
    }
}

static void exception_entry(armm4_t *cpu, int exc, uint32_t ret_addr)
{
    irq_dirty = 1;
    uint32_t sp = cpu->r[13], frame, xpsr = get_xpsr(cpu);
    int fp = (cpu->control & CONTROL_FPCA) != 0;
    int framesize = fp ? 0x68 : 0x20;
    int thread_psp = (cpu->ipsr == 0) && (cpu->control & CONTROL_SPSEL);
    int i;

    frame = (sp - framesize);
    if (frame & 4) {
        frame &= ~7u;
        xpsr |= 1u << 9;
    } else {
        xpsr &= ~(1u << 9);
    }
    WR32(frame + 0, cpu->r[0]);
    WR32(frame + 4, cpu->r[1]);
    WR32(frame + 8, cpu->r[2]);
    WR32(frame + 12, cpu->r[3]);
    WR32(frame + 16, cpu->r[12]);
    WR32(frame + 20, cpu->r[14]);
    WR32(frame + 24, ret_addr);
    WR32(frame + 28, xpsr);
    if (fp) {
        for (i = 0; i < 16; i++) {
            WR32(frame + 32 + 4 * i, cpu->s.u[i]);
        }
        WR32(frame + 96, cpu->fpscr);
    }
    cpu->r[13] = frame;

    if (cpu->ipsr != 0) {
        cpu->r[14] = 0xfffffff1;
    } else {
        cpu->r[14] = thread_psp ? 0xfffffffd : 0xfffffff9;
    }
    if (fp) {
        cpu->r[14] &= ~0x10u;
    }
    /* now on the main stack, handler mode */
    if (thread_psp) {
        cpu->psp = cpu->r[13];
        cpu->r[13] = cpu->msp;
    }
    cpu->ipsr = (uint32_t)exc;
    cpu->control &= ~CONTROL_FPCA;
    cpu->it = 0;
    BIT_CLR(cpu->pending, exc);
    BIT_SET(active, exc);
    next_pc = RD32(cpu->vtor + 4 * exc) & ~1u;
    cpu->r[15] = next_pc;
    cpu->wfi = 0;
}

static void exception_return(armm4_t *cpu, uint32_t exc_return)
{
    irq_dirty = 1;
    uint32_t frame, xpsr;
    int fp = !(exc_return & 0x10);
    int i;

    BIT_CLR(active, cpu->ipsr);
    switch (exc_return & 0xf) {
        case 1: /* handler, MSP */
            frame = cpu->r[13];
            break;
        case 9: /* thread, MSP */
            frame = cpu->r[13];
            cpu->control &= ~CONTROL_SPSEL;
            break;
        case 0xd: /* thread, PSP */
            cpu->msp = cpu->r[13];
            frame = cpu->psp;
            cpu->control |= CONTROL_SPSEL;
            break;
        default:
            cpu->fault = 2;
            cpu->fault_pc = cpu->r[15];
            return;
    }
    cpu->r[0] = RD32(frame + 0);
    cpu->r[1] = RD32(frame + 4);
    cpu->r[2] = RD32(frame + 8);
    cpu->r[3] = RD32(frame + 12);
    cpu->r[12] = RD32(frame + 16);
    cpu->r[14] = RD32(frame + 20);
    next_pc = RD32(frame + 24) & ~1u;
    xpsr = RD32(frame + 28);
    if (fp) {
        for (i = 0; i < 16; i++) {
            cpu->s.u[i] = RD32(frame + 32 + 4 * i);
        }
        cpu->fpscr = RD32(frame + 96);
        cpu->control |= CONTROL_FPCA;
    } else {
        cpu->control &= ~CONTROL_FPCA;
    }
    frame += fp ? 0x68 : 0x20;
    if (xpsr & (1u << 9)) {
        frame += 4;
    }
    cpu->r[13] = frame;
    set_apsr(cpu, xpsr);
    cpu->ge = (xpsr >> 16) & 15;
    cpu->it = ((xpsr >> 25) & 3) | (((xpsr >> 10) & 0x3f) << 2);
    cpu->ipsr = xpsr & 0x1ff;
    if ((exc_return & 0xf) != 1) {
        cpu->ipsr = 0;
    }
}

/* PC writes */
static inline void branch_to(uint32_t addr)
{
    next_pc = addr & ~1u;
}

static inline void bx_write_pc(armm4_t *cpu, uint32_t addr)
{
    if (cpu->ipsr != 0 && (addr & 0xf0000000) == 0xf0000000) {
        exception_return(cpu, addr);
        return;
    }
    next_pc = addr & ~1u;
}

static inline void write_reg(armm4_t *cpu, int d, uint32_t v)
{
    if (d == 15) {
        branch_to(v);
    } else {
        cpu->r[d] = v;
    }
}

static inline uint32_t get_reg(armm4_t *cpu, int n)
{
    return cpu->r[n];
}

static void undefined(armm4_t *cpu, uint32_t op)
{
    if (!cpu->fault) {
        cpu->fault = 1;
        cpu->fault_pc = cpu->r[15] - 4;
        fprintf(stderr, "armm4: undefined instruction %08x at %08x\n", op, cpu->fault_pc);
    }
}

/* ------------------------------------------------------------------------- */
/* special registers */

static uint32_t read_special(armm4_t *cpu, int sysm)
{
    uint32_t x = get_xpsr(cpu);
    switch (sysm) {
        case 0: return x & 0xf80f0000;           /* APSR */
        case 1: return x & 0xf80f01ff;           /* IAPSR */
        case 2: return x & 0xf80f0000;           /* EAPSR */
        case 3: return x & 0xf80f01ff;           /* XPSR (no IT/T bits) */
        case 5: return cpu->ipsr;
        case 6: return 0;
        case 7: return cpu->ipsr;
        case 8: /* MSP */
            return ((cpu->ipsr != 0) || !(cpu->control & CONTROL_SPSEL)) ? cpu->r[13] : cpu->msp;
        case 9: /* PSP */
            return ((cpu->ipsr == 0) && (cpu->control & CONTROL_SPSEL)) ? cpu->r[13] : cpu->psp;
        case 16: return cpu->primask & 1;
        case 17: case 18: return cpu->basepri;
        case 19: return cpu->faultmask & 1;
        case 20: return cpu->control;
        default: return 0;
    }
}

static void write_special(armm4_t *cpu, int sysm, int mask, uint32_t v)
{
    irq_dirty = 1;
    switch (sysm) {
        case 0: case 1: case 2: case 3:
            if (mask & 2) {
                set_apsr(cpu, v);
            }
            if (mask & 1) {
                cpu->ge = (v >> 16) & 15;
            }
            break;
        case 8:
            if ((cpu->ipsr != 0) || !(cpu->control & CONTROL_SPSEL)) {
                cpu->r[13] = v & ~3u;
            } else {
                cpu->msp = v & ~3u;
            }
            break;
        case 9:
            if ((cpu->ipsr == 0) && (cpu->control & CONTROL_SPSEL)) {
                cpu->r[13] = v & ~3u;
            } else {
                cpu->psp = v & ~3u;
            }
            break;
        case 16: cpu->primask = v & 1; break;
        case 17: cpu->basepri = v & 0xff; break;
        case 18:
            v &= 0xff;
            if (v && (cpu->basepri == 0 || v < cpu->basepri)) {
                cpu->basepri = v;
            }
            break;
        case 19: cpu->faultmask = v & 1; break;
        case 20:
            if (cpu->ipsr == 0) {
                switch_sp(cpu, (v & CONTROL_SPSEL) != 0);
                cpu->control = (cpu->control & ~3u) | (v & 3);
            }
            cpu->control = (cpu->control & ~CONTROL_FPCA) | (v & CONTROL_FPCA);
            break;
        default:
            break;
    }
}

/* ------------------------------------------------------------------------- */
/* load/store multiple helpers */

static void ldm(armm4_t *cpu, int n, uint32_t list, int wback, int db)
{
    uint32_t addr = cpu->r[n];
    int cnt = 0, i;
    uint32_t pcval = 0;
    int haspc = 0;

    for (i = 0; i < 16; i++) {
        if (list & (1u << i)) {
            cnt++;
        }
    }
    if (db) {
        addr -= 4 * cnt;
    }
    {
        uint32_t start = addr;
        for (i = 0; i < 15; i++) {
            if (list & (1u << i)) {
                cpu->r[i] = RD32(addr);
                addr += 4;
            }
        }
        if (list & 0x8000) {
            pcval = RD32(addr);
            haspc = 1;
        }
        if (wback && !(list & (1u << n))) {
            cpu->r[n] = db ? start : start + 4 * cnt;
        }
    }
    if (haspc) {
        bx_write_pc(cpu, pcval);
    }
}

static void stm(armm4_t *cpu, int n, uint32_t list, int wback, int db)
{
    uint32_t addr = cpu->r[n];
    int cnt = 0, i;

    for (i = 0; i < 16; i++) {
        if (list & (1u << i)) {
            cnt++;
        }
    }
    if (db) {
        addr -= 4 * cnt;
    }
    {
        uint32_t start = addr;
        for (i = 0; i < 15; i++) {
            if (list & (1u << i)) {
                WR32(addr, cpu->r[i]);
                addr += 4;
            }
        }
        if (wback) {
            cpu->r[n] = db ? start : start + 4 * cnt;
        }
    }
}

/* ------------------------------------------------------------------------- */
/* 16 bit instructions */

static void exec16(armm4_t *cpu, uint32_t op)
{
    uint32_t pc = cpu->r[15]; /* instruction address + 4 */
    int rd, rn, rm, imm, c;
    uint32_t a, b, r;
    int setflags = !in_it(cpu);

    switch (op >> 10) {
        case 0x00: case 0x01: case 0x02: case 0x03:
        case 0x04: case 0x05:
            /* LSL/LSR/ASR imm */
            rd = op & 7;
            rm = (op >> 3) & 7;
            imm = (op >> 6) & 31;
            {
                int st, sn;
                decode_imm_shift((op >> 11) & 3, imm, &st, &sn);
                r = shift_c(cpu->r[rm], st, sn, cpu->c, &c);
            }
            cpu->r[rd] = r;
            if (setflags) {
                set_nz(cpu, r);
                cpu->c = c;
            }
            return;
        case 0x06: case 0x07:
            rd = op & 7;
            rn = (op >> 3) & 7;
            b = (op & 0x400) ? ((op >> 6) & 7) : cpu->r[(op >> 6) & 7];
            if (op & 0x200) {
                cpu->r[rd] = add_with_carry(cpu, cpu->r[rn], ~b, 1, setflags);
            } else {
                cpu->r[rd] = add_with_carry(cpu, cpu->r[rn], b, 0, setflags);
            }
            return;
        case 0x08: case 0x09: case 0x0a: case 0x0b:
        case 0x0c: case 0x0d: case 0x0e: case 0x0f:
            rd = (op >> 8) & 7;
            imm = op & 0xff;
            switch ((op >> 11) & 3) {
                case 0: /* MOV */
                    cpu->r[rd] = imm;
                    if (setflags) {
                        set_nz(cpu, imm);
                    }
                    break;
                case 1: /* CMP */
                    add_with_carry(cpu, cpu->r[rd], ~(uint32_t)imm, 1, 1);
                    break;
                case 2: /* ADD */
                    cpu->r[rd] = add_with_carry(cpu, cpu->r[rd], imm, 0, setflags);
                    break;
                default: /* SUB */
                    cpu->r[rd] = add_with_carry(cpu, cpu->r[rd], ~(uint32_t)imm, 1, setflags);
                    break;
            }
            return;
        case 0x10:
            /* data processing */
            rd = op & 7;
            rm = (op >> 3) & 7;
            a = cpu->r[rd];
            b = cpu->r[rm];
            switch ((op >> 6) & 15) {
                case 0x0: r = a & b; goto logic;
                case 0x1: r = a ^ b; goto logic;
                case 0x2: r = shift_c(a, SR_LSL, b & 0xff, cpu->c, &c); goto shift;
                case 0x3: r = shift_c(a, SR_LSR, b & 0xff, cpu->c, &c); goto shift;
                case 0x4: r = shift_c(a, SR_ASR, b & 0xff, cpu->c, &c); goto shift;
                case 0x5: cpu->r[rd] = add_with_carry(cpu, a, b, cpu->c, setflags); return;
                case 0x6: cpu->r[rd] = add_with_carry(cpu, a, ~b, cpu->c, setflags); return;
                case 0x7: r = shift_c(a, SR_ROR, b & 0xff, cpu->c, &c); goto shift;
                case 0x8: set_nz(cpu, a & b); return; /* TST */
                case 0x9: cpu->r[rd] = add_with_carry(cpu, ~b, 0, 1, setflags); return; /* RSB #0 */
                case 0xa: add_with_carry(cpu, a, ~b, 1, 1); return;
                case 0xb: add_with_carry(cpu, a, b, 0, 1); return;
                case 0xc: r = a | b; goto logic;
                case 0xd:
                    r = a * b;
                    cpu->r[rd] = r;
                    if (setflags) {
                        set_nz(cpu, r);
                    }
                    return;
                case 0xe: r = a & ~b; goto logic;
                default: r = ~b; goto logic;
            }
        logic:
            cpu->r[rd] = r;
            if (setflags) {
                set_nz(cpu, r);
            }
            return;
        shift:
            cpu->r[rd] = r;
            if (setflags) {
                set_nz(cpu, r);
                cpu->c = c;
            }
            return;
        case 0x11:
            /* special data processing, branch exchange */
            rd = (op & 7) | ((op >> 4) & 8);
            rm = (op >> 3) & 15;
            switch ((op >> 8) & 3) {
                case 0: /* ADD */
                    r = get_reg(cpu, rd) + get_reg(cpu, rm);
                    if (rd == 13) {
                        r &= ~3u;
                    }
                    write_reg(cpu, rd, r);
                    return;
                case 1: /* CMP */
                    add_with_carry(cpu, get_reg(cpu, rd), ~get_reg(cpu, rm), 1, 1);
                    return;
                case 2: /* MOV */
                    write_reg(cpu, rd, get_reg(cpu, rm));
                    return;
                default:
                    a = get_reg(cpu, rm);
                    if (op & 0x80) {
                        /* BLX */
                        cpu->r[14] = (pc - 2) | 1;
                    }
                    bx_write_pc(cpu, a);
                    return;
            }
        case 0x12: case 0x13:
            /* LDR literal */
            rd = (op >> 8) & 7;
            cpu->r[rd] = RD32((pc & ~3u) + (op & 0xff) * 4);
            return;
        case 0x14: case 0x15: case 0x16: case 0x17:
            rd = op & 7;
            rn = (op >> 3) & 7;
            rm = (op >> 6) & 7;
            a = cpu->r[rn] + cpu->r[rm];
            switch ((op >> 9) & 7) {
                case 0: WR32(a, cpu->r[rd]); break;
                case 1: WR16(a, cpu->r[rd]); break;
                case 2: WR8(a, cpu->r[rd]); break;
                case 3: cpu->r[rd] = (uint32_t)(int32_t)(int8_t)RD8(a); break;
                case 4: cpu->r[rd] = RD32(a); break;
                case 5: cpu->r[rd] = RD16(a); break;
                case 6: cpu->r[rd] = RD8(a); break;
                default: cpu->r[rd] = (uint32_t)(int32_t)(int16_t)RD16(a); break;
            }
            return;
        case 0x18: case 0x19: case 0x1a: case 0x1b:
            /* STR/LDR imm5 */
            rd = op & 7;
            rn = (op >> 3) & 7;
            a = cpu->r[rn] + ((op >> 6) & 31) * 4;
            if (op & 0x800) {
                cpu->r[rd] = RD32(a);
            } else {
                WR32(a, cpu->r[rd]);
            }
            return;
        case 0x1c: case 0x1d: case 0x1e: case 0x1f:
            rd = op & 7;
            rn = (op >> 3) & 7;
            a = cpu->r[rn] + ((op >> 6) & 31);
            if (op & 0x800) {
                cpu->r[rd] = RD8(a);
            } else {
                WR8(a, cpu->r[rd]);
            }
            return;
        case 0x20: case 0x21: case 0x22: case 0x23:
            rd = op & 7;
            rn = (op >> 3) & 7;
            a = cpu->r[rn] + ((op >> 6) & 31) * 2;
            if (op & 0x800) {
                cpu->r[rd] = RD16(a);
            } else {
                WR16(a, cpu->r[rd]);
            }
            return;
        case 0x24: case 0x25: case 0x26: case 0x27:
            /* STR/LDR SP relative */
            rd = (op >> 8) & 7;
            a = cpu->r[13] + (op & 0xff) * 4;
            if (op & 0x800) {
                cpu->r[rd] = RD32(a);
            } else {
                WR32(a, cpu->r[rd]);
            }
            return;
        case 0x28: case 0x29:
            /* ADR */
            cpu->r[(op >> 8) & 7] = (pc & ~3u) + (op & 0xff) * 4;
            return;
        case 0x2a: case 0x2b:
            /* ADD rd, SP, imm */
            cpu->r[(op >> 8) & 7] = cpu->r[13] + (op & 0xff) * 4;
            return;
        case 0x2c: case 0x2d: case 0x2e: case 0x2f:
            /* misc */
            switch ((op >> 5) & 0x7f) {
                case 0x00: case 0x01: case 0x02: case 0x03:
                    cpu->r[13] += (op & 0x7f) * 4;
                    return;
                case 0x04: case 0x05: case 0x06: case 0x07:
                    cpu->r[13] -= (op & 0x7f) * 4;
                    return;
                case 0x10: case 0x11: cpu->r[op & 7] = (uint32_t)(int32_t)(int16_t)cpu->r[(op >> 3) & 7]; return;
                case 0x12: case 0x13: cpu->r[op & 7] = (uint32_t)(int32_t)(int8_t)cpu->r[(op >> 3) & 7]; return;
                case 0x14: case 0x15: cpu->r[op & 7] = cpu->r[(op >> 3) & 7] & 0xffff; return;
                case 0x16: case 0x17: cpu->r[op & 7] = cpu->r[(op >> 3) & 7] & 0xff; return;
                case 0x33:
                    /* CPS */
                    irq_dirty = 1;
                    /* 1011 0110 011 im 0 A I F */
                    if (op & 2) {
                        cpu->primask = (op & 0x10) ? 1 : 0;
                    }
                    if (op & 1) {
                        cpu->faultmask = (op & 0x10) ? 1 : 0;
                    }
                    return;
                case 0x50: case 0x51:
                    a = cpu->r[(op >> 3) & 7];
                    cpu->r[op & 7] = (a >> 24) | ((a >> 8) & 0xff00) | ((a << 8) & 0xff0000) | (a << 24);
                    return;
                case 0x52: case 0x53:
                    a = cpu->r[(op >> 3) & 7];
                    cpu->r[op & 7] = ((a >> 8) & 0x00ff00ff) | ((a << 8) & 0xff00ff00);
                    return;
                case 0x56: case 0x57:
                    a = cpu->r[(op >> 3) & 7];
                    cpu->r[op & 7] = (uint32_t)(int32_t)(int16_t)(((a >> 8) & 0xff) | ((a & 0xff) << 8));
                    return;
                case 0x70: case 0x71: case 0x72: case 0x73:
                case 0x74: case 0x75: case 0x76: case 0x77:
                    /* BKPT */
                    return;
                case 0x78: case 0x79: case 0x7a: case 0x7b:
                case 0x7c: case 0x7d: case 0x7e: case 0x7f:
                    if (op & 0xf) {
                        /* IT */
                        cpu->it = op & 0xff;
                        return;
                    }
                    /* hints: NOP, YIELD, WFE, WFI, SEV */
                    if (((op >> 4) & 0xf) == 3 || ((op >> 4) & 0xf) == 2) {
                        cpu->wfi = 1;
                    }
                    return;
                default:
                    break;
            }
            if ((op & 0xf500) == 0xb100) {
                /* CBZ/CBNZ */
                rn = op & 7;
                imm = ((op >> 3) & 0x3e) | ((op >> 3) & 0x40);
                imm = (((op >> 9) & 1) << 6) | (((op >> 3) & 0x1f) << 1);
                if (((op >> 11) & 1) ? (cpu->r[rn] != 0) : (cpu->r[rn] == 0)) {
                    branch_to(pc + imm);
                }
                return;
            }
            if ((op & 0xfe00) == 0xb400) {
                /* PUSH */
                uint32_t list = (op & 0xff) | ((op & 0x100) ? 0x4000 : 0);
                stm(cpu, 13, list, 1, 1);
                return;
            }
            if ((op & 0xfe00) == 0xbc00) {
                /* POP */
                uint32_t list = (op & 0xff) | ((op & 0x100) ? 0x8000 : 0);
                ldm(cpu, 13, list, 1, 0);
                return;
            }
            undefined(cpu, op);
            return;
        case 0x30: case 0x31:
            /* STM */
            rn = (op >> 8) & 7;
            stm(cpu, rn, op & 0xff, 1, 0);
            return;
        case 0x32: case 0x33:
            rn = (op >> 8) & 7;
            ldm(cpu, rn, op & 0xff, !(op & (1u << rn)), 0);
            return;
        case 0x34: case 0x35: case 0x36: case 0x37:
            c = (op >> 8) & 15;
            if (c == 15) {
                /* SVC */
                exception_entry(cpu, ARMM4_EXC_SVC, pc - 2);
                return;
            }
            if (c == 14) {
                undefined(cpu, op);
                return;
            }
            if (cond_pass(cpu, c)) {
                branch_to(pc + ((int32_t)(int8_t)(op & 0xff) << 1));
            }
            return;
        case 0x38: case 0x39:
            imm = op & 0x7ff;
            if (imm & 0x400) {
                imm -= 0x800;
            }
            branch_to(pc + imm * 2);
            return;
        default:
            undefined(cpu, op);
            return;
    }
}

/* ------------------------------------------------------------------------- */
/* 32 bit instructions */

static void dp_op(armm4_t *cpu, int opc, int rd, int rn, uint32_t b, int s, int carry)
{
    uint32_t a = (rn == 15) ? (cpu->r[15] & ~3u) : cpu->r[rn];
    uint32_t r;

    switch (opc) {
        case 0x0: /* AND / TST */
            r = a & b;
            if (rd == 15 && s) {
                set_nz(cpu, r);
                cpu->c = carry;
                return;
            }
            goto logic;
        case 0x1: r = a & ~b; goto logic;
        case 0x2: r = (rn == 15) ? b : (a | b); goto logic;   /* ORR / MOV */
        case 0x3: r = (rn == 15) ? ~b : (a | ~b); goto logic; /* ORN / MVN */
        case 0x4: /* EOR / TEQ */
            r = a ^ b;
            if (rd == 15 && s) {
                set_nz(cpu, r);
                cpu->c = carry;
                return;
            }
            goto logic;
        case 0x6: /* PKHBT/PKHTB handled elsewhere */
            undefined(cpu, 0xea000000 | (opc << 21));
            return;
        case 0x8: /* ADD / CMN */
            if (rd == 15 && s) {
                add_with_carry(cpu, a, b, 0, 1);
                return;
            }
            r = add_with_carry(cpu, a, b, 0, s);
            write_reg(cpu, rd, r);
            return;
        case 0xa: r = add_with_carry(cpu, a, b, cpu->c, s); write_reg(cpu, rd, r); return;
        case 0xb: r = add_with_carry(cpu, a, ~b, cpu->c, s); write_reg(cpu, rd, r); return;
        case 0xd: /* SUB / CMP */
            if (rd == 15 && s) {
                add_with_carry(cpu, a, ~b, 1, 1);
                return;
            }
            r = add_with_carry(cpu, a, ~b, 1, s);
            write_reg(cpu, rd, r);
            return;
        case 0xe: r = add_with_carry(cpu, ~a, b, 1, s); write_reg(cpu, rd, r); return;
        default:
            undefined(cpu, 0xf0000000 | (opc << 21));
            return;
    }
logic:
    write_reg(cpu, rd, r);
    if (s) {
        set_nz(cpu, r);
        cpu->c = carry;
    }
}

static inline int32_t sat_signed(armm4_t *cpu, int64_t v, int bits, int *sat)
{
    int64_t mx = ((int64_t)1 << (bits - 1)) - 1, mn = -((int64_t)1 << (bits - 1));
    *sat = 0;
    if (v > mx) {
        *sat = 1;
        return (int32_t)mx;
    }
    if (v < mn) {
        *sat = 1;
        return (int32_t)mn;
    }
    return (int32_t)v;
}

static inline uint32_t sat_unsigned(int64_t v, int bits, int *sat)
{
    int64_t mx = ((int64_t)1 << bits) - 1;
    *sat = 0;
    if (v > mx) {
        *sat = 1;
        return (uint32_t)mx;
    }
    if (v < 0) {
        *sat = 1;
        return 0;
    }
    return (uint32_t)v;
}

static void exec_vfp(armm4_t *cpu, uint32_t op);

static void ldst_single(armm4_t *cpu, uint32_t op)
{
    /* op: 32 bit, first halfword in the upper 16 bits */
    int rt = (op >> 12) & 15;
    int rn = (op >> 16) & 15;
    int size = (op >> 21) & 3;      /* 0 byte, 1 half, 2 word */
    int load = (op >> 20) & 1;
    int sign = (op >> 24) & 1;
    uint32_t addr, off, base;
    int index = 1, add = 1, wback = 0;
    uint32_t v;

    if (rn == 15) {
        /* literal */
        base = cpu->r[15] & ~3u;
        add = (op >> 23) & 1;
        addr = add ? base + (op & 0xfff) : base - (op & 0xfff);
    } else if (op & (1u << 23)) {
        addr = cpu->r[rn] + (op & 0xfff);
    } else if ((op & 0x800) == 0) {
        /* register offset */
        if (op & 0x7c0 & ~0x30) {
            /* bits 10:6 must be 0 except imm2 at 5:4 */
        }
        off = cpu->r[op & 15] << ((op >> 4) & 3);
        addr = cpu->r[rn] + off;
    } else {
        int puw = (op >> 8) & 7;
        off = op & 0xff;
        index = (puw >> 2) & 1;
        add = (puw >> 1) & 1;
        wback = puw & 1;
        base = cpu->r[rn];
        {
            uint32_t oa = add ? base + off : base - off;
            addr = index ? oa : base;
            if (wback) {
                cpu->r[rn] = oa;
            }
        }
    }

    if (load) {
        switch (size) {
            case 0: v = RD8(addr); if (sign) v = (uint32_t)(int32_t)(int8_t)v; break;
            case 1: v = RD16(addr); if (sign) v = (uint32_t)(int32_t)(int16_t)v; break;
            default: v = RD32(addr); break;
        }
        if (rt == 15) {
            if (size == 2) {
                bx_write_pc(cpu, v);
            }
            /* else: preload hint */
        } else {
            cpu->r[rt] = v;
        }
    } else {
        v = cpu->r[rt];
        switch (size) {
            case 0: WR8(addr, v); break;
            case 1: WR16(addr, v); break;
            default: WR32(addr, v); break;
        }
    }
}

static void exec32(armm4_t *cpu, uint32_t hw1, uint32_t hw2)
{
    uint32_t op = (hw1 << 16) | hw2;
    uint32_t pc = cpu->r[15];
    int rd, rn, rm, s, c;
    uint32_t a, b, r;

    switch ((hw1 >> 11) & 3) {
        case 1:
            if ((hw1 & 0x0600) == 0) {
                if ((hw1 & 0x0040) == 0) {
                    /* load/store multiple, RFE, SRS */
                    rn = hw1 & 15;
                    switch ((hw1 >> 7) & 3) {
                        case 1: /* IA */
                            if (hw1 & 0x10) {
                                ldm(cpu, rn, hw2, (hw1 >> 5) & 1, 0);
                            } else {
                                stm(cpu, rn, hw2, (hw1 >> 5) & 1, 0);
                            }
                            return;
                        case 2: /* DB */
                            if (hw1 & 0x10) {
                                ldm(cpu, rn, hw2, (hw1 >> 5) & 1, 1);
                            } else {
                                stm(cpu, rn, hw2, (hw1 >> 5) & 1, 1);
                            }
                            return;
                        default:
                            undefined(cpu, op);
                            return;
                    }
                }
                /* load/store dual, exclusive, table branch */
                rn = hw1 & 15;
                {
                    int p = (hw1 >> 8) & 1, u = (hw1 >> 7) & 1, w = (hw1 >> 5) & 1, l = (hw1 >> 4) & 1;
                    int rt = (hw2 >> 12) & 15, rt2 = (hw2 >> 8) & 15;
                    if (p == 0 && w == 0) {
                        if (u == 0) {
                            /* LDREX / STREX */
                            a = cpu->r[rn] + (hw2 & 0xff) * 4;
                            if (l) {
                                cpu->r[rt] = RD32(a);
                            } else {
                                WR32(a, cpu->r[rt]);
                                cpu->r[rt2] = 0;
                            }
                            return;
                        }
                        /* TBB/TBH, LDREXB/H, STREXB/H */
                        switch ((hw2 >> 4) & 15) {
                            case 0: /* TBB */
                                a = (rn == 15) ? pc : cpu->r[rn];
                                b = RD8(a + cpu->r[hw2 & 15]);
                                branch_to(pc + 2 * b);
                                return;
                            case 1: /* TBH */
                                a = (rn == 15) ? pc : cpu->r[rn];
                                b = RD16(a + 2 * cpu->r[hw2 & 15]);
                                branch_to(pc + 2 * b);
                                return;
                            case 4:
                                if (l) {
                                    cpu->r[rt] = RD8(cpu->r[rn]);
                                } else {
                                    WR8(cpu->r[rn], cpu->r[rt]);
                                    cpu->r[hw2 & 15] = 0;
                                }
                                return;
                            case 5:
                                if (l) {
                                    cpu->r[rt] = RD16(cpu->r[rn]);
                                } else {
                                    WR16(cpu->r[rn], cpu->r[rt]);
                                    cpu->r[hw2 & 15] = 0;
                                }
                                return;
                            default:
                                undefined(cpu, op);
                                return;
                        }
                    }
                    /* LDRD/STRD */
                    {
                        uint32_t base = (rn == 15) ? (pc & ~3u) : cpu->r[rn];
                        uint32_t off = (hw2 & 0xff) * 4;
                        uint32_t oa = u ? base + off : base - off;
                        a = p ? oa : base;
                        if (l) {
                            uint32_t v1 = RD32(a), v2 = RD32(a + 4);
                            if (w) {
                                cpu->r[rn] = oa;
                            }
                            cpu->r[rt] = v1;
                            cpu->r[rt2] = v2;
                        } else {
                            WR32(a, cpu->r[rt]);
                            WR32(a + 4, cpu->r[rt2]);
                            if (w) {
                                cpu->r[rn] = oa;
                            }
                        }
                    }
                    return;
                }
            }
            if ((hw1 & 0x0600) == 0x0200) {
                /* data processing (shifted register) */
                int st, sn, opc = (hw1 >> 5) & 15;
                rn = hw1 & 15;
                rd = (hw2 >> 8) & 15;
                rm = hw2 & 15;
                s = (hw1 >> 4) & 1;
                decode_imm_shift((hw2 >> 4) & 3, ((hw2 >> 10) & 0x1c) | ((hw2 >> 6) & 3), &st, &sn);
                if (opc == 6) {
                    /* PKHBT / PKHTB */
                    uint32_t sh = shift_c(cpu->r[rm], st, sn, cpu->c, &c);
                    if (hw2 & 0x20) {
                        r = (cpu->r[rn] & 0xffff0000) | (sh & 0xffff);
                    } else {
                        r = (sh & 0xffff0000) | (cpu->r[rn] & 0xffff);
                    }
                    cpu->r[rd] = r;
                    return;
                }
                b = shift_c(cpu->r[rm], st, sn, cpu->c, &c);
                dp_op(cpu, opc, rd, rn, b, s, c);
                return;
            }
            /* coprocessor */
            exec_vfp(cpu, op);
            return;

        case 2:
            if ((hw2 & 0x8000) == 0) {
                if ((hw1 & 0x0200) == 0) {
                    /* data processing, modified immediate */
                    uint32_t imm12 = ((hw1 & 0x400) << 1) | ((hw2 >> 4) & 0x700) | (hw2 & 0xff);
                    int opc = (hw1 >> 5) & 15;
                    rn = hw1 & 15;
                    rd = (hw2 >> 8) & 15;
                    s = (hw1 >> 4) & 1;
                    b = thumb_expand_imm_c(imm12, cpu->c, &c);
                    dp_op(cpu, opc, rd, rn, b, s, c);
                    return;
                }
                /* plain binary immediate */
                rn = hw1 & 15;
                rd = (hw2 >> 8) & 15;
                switch ((hw1 >> 4) & 0x1f) {
                    case 0x00: /* ADDW */
                        a = (rn == 15) ? (pc & ~3u) : cpu->r[rn];
                        write_reg(cpu, rd, a + (((hw1 & 0x400) << 1) | ((hw2 >> 4) & 0x700) | (hw2 & 0xff)));
                        return;
                    case 0x0a: /* SUBW */
                        a = (rn == 15) ? (pc & ~3u) : cpu->r[rn];
                        write_reg(cpu, rd, a - (((hw1 & 0x400) << 1) | ((hw2 >> 4) & 0x700) | (hw2 & 0xff)));
                        return;
                    case 0x04: /* MOVW */
                        cpu->r[rd] = ((hw1 & 15) << 12) | ((hw1 & 0x400) << 1) | ((hw2 >> 4) & 0x700) | (hw2 & 0xff);
                        return;
                    case 0x0c: /* MOVT */
                        cpu->r[rd] = (cpu->r[rd] & 0xffff)
                                     | ((((hw1 & 15) << 12) | ((hw1 & 0x400) << 1) | ((hw2 >> 4) & 0x700) | (hw2 & 0xff)) << 16);
                        return;
                    case 0x10: case 0x12: /* SSAT */
                    case 0x18: case 0x1a: /* USAT */
                        {
                            int sh = ((hw2 >> 10) & 0x1c) | ((hw2 >> 6) & 3);
                            int st = (hw1 & 0x20) ? SR_ASR : SR_LSL;
                            int sat;
                            int64_t v;
                            if (st == SR_ASR && sh == 0) {
                                sh = 32;
                            }
                            v = (int32_t)shift_c(cpu->r[rn], st, sh, cpu->c, &c);
                            if (st == SR_ASR && sh == 32) {
                                v = ((int32_t)cpu->r[rn]) >> 31;
                            }
                            if ((hw1 >> 4) & 0x8) {
                                cpu->r[rd] = sat_unsigned(v, hw2 & 31, &sat);
                            } else {
                                cpu->r[rd] = (uint32_t)sat_signed(cpu, v, (hw2 & 31) + 1, &sat);
                            }
                            if (sat) {
                                cpu->q = 1;
                            }
                            return;
                        }
                    case 0x14: /* SBFX */
                    case 0x1c: /* UBFX */
                        {
                            int lsb = ((hw2 >> 10) & 0x1c) | ((hw2 >> 6) & 3);
                            int w = (hw2 & 31) + 1;
                            uint32_t v = cpu->r[rn] >> lsb;
                            if (w < 32) {
                                v &= (1u << w) - 1;
                                if (((hw1 >> 4) & 0x1f) == 0x14 && (v & (1u << (w - 1)))) {
                                    v |= ~((1u << w) - 1);
                                }
                            }
                            cpu->r[rd] = v;
                            return;
                        }
                    case 0x16: /* BFI / BFC */
                        {
                            int lsb = ((hw2 >> 10) & 0x1c) | ((hw2 >> 6) & 3);
                            int msb = hw2 & 31;
                            uint32_t mask, src = (rn == 15) ? 0 : cpu->r[rn];
                            if (msb < lsb) {
                                return;
                            }
                            mask = (msb - lsb == 31) ? 0xffffffff : (((1u << (msb - lsb + 1)) - 1) << lsb);
                            cpu->r[rd] = (cpu->r[rd] & ~mask) | ((src << lsb) & mask);
                            return;
                        }
                    default:
                        undefined(cpu, op);
                        return;
                }
            }
            /* branches and miscellaneous control */
            switch ((hw2 >> 12) & 5) {
                case 0: /* conditional branch, or misc */
                    if ((hw1 & 0x0380) != 0x0380) {
                        int32_t imm = ((hw1 & 0x3f) << 12) | ((hw2 & 0x7ff) << 1)
                                      | (((hw2 >> 13) & 1) << 18) | (((hw2 >> 11) & 1) << 19);
                        if (hw1 & 0x400) {
                            imm |= 0xfff00000;
                        }
                        if (cond_pass(cpu, (hw1 >> 6) & 15)) {
                            branch_to(pc + imm);
                        }
                        return;
                    }
                    switch ((hw1 >> 4) & 0x7f) {
                        case 0x38: case 0x39: /* MSR */
                            write_special(cpu, hw2 & 0xff, (hw2 >> 10) & 3, cpu->r[hw1 & 15]);
                            return;
                        case 0x3a: /* hints */
                            if ((hw2 & 0xff) == 3 || (hw2 & 0xff) == 2) {
                                cpu->wfi = 1;
                            }
                            return;
                        case 0x3b: /* barriers */
                            return;
                        case 0x3e: case 0x3f: /* MRS */
                            cpu->r[(hw2 >> 8) & 15] = read_special(cpu, hw2 & 0xff);
                            return;
                        default:
                            undefined(cpu, op);
                            return;
                    }
                case 1: case 4: case 5:
                    {
                        int sbit = (hw1 >> 10) & 1;
                        int j1 = (hw2 >> 13) & 1, j2 = (hw2 >> 11) & 1;
                        int i1 = !(j1 ^ sbit), i2 = !(j2 ^ sbit);
                        int32_t imm = ((hw1 & 0x3ff) << 12) | ((hw2 & 0x7ff) << 1) | (i2 << 22) | (i1 << 23);
                        if (sbit) {
                            imm |= 0xff000000;
                        }
                        if (hw2 & 0x4000) {
                            /* BL */
                            cpu->r[14] = pc | 1;
                        }
                        branch_to(pc + imm);
                        return;
                    }
                default:
                    undefined(cpu, op);
                    return;
            }

        default: /* 3 */
            if ((hw1 & 0xfc00) == 0xfc00) {
                /* coprocessor (11111 1x) */
                exec_vfp(cpu, op);
                return;
            }
            if ((hw1 & 0xfe00) == 0xf800) {
                /* load/store single: 1111 100 S U sz L */
                if (((hw1 >> 5) & 3) == 3) {
                    undefined(cpu, op);
                    return;
                }
                ldst_single(cpu, op);
                return;
            }
            if ((hw1 & 0x0f00) == 0x0a00) {
                /* data processing (register) */
                rn = hw1 & 15;
                rd = (hw2 >> 8) & 15;
                rm = hw2 & 15;
                if ((hw1 & 0x80) == 0 && (hw2 & 0xf0) == 0) {
                    /* shift by register */
                    int t = (hw1 >> 5) & 3;
                    r = shift_c(cpu->r[rn], t, cpu->r[rm] & 0xff, cpu->c, &c);
                    cpu->r[rd] = r;
                    if (hw1 & 0x10) {
                        set_nz(cpu, r);
                        cpu->c = c;
                    }
                    return;
                }
                if ((hw1 & 0x80) == 0 && (hw2 & 0x80)) {
                    /* extend (with add) */
                    int rot = ((hw2 >> 4) & 3) * 8;
                    uint32_t v = cpu->r[rm];
                    v = rot ? ((v >> rot) | (v << (32 - rot))) : v;
                    switch ((hw1 >> 4) & 7) {
                        case 0: v = (uint32_t)(int32_t)(int16_t)v; break;     /* SXTAH */
                        case 1: v &= 0xffff; break;                           /* UXTAH */
                        case 2: v = (((uint32_t)(int32_t)(int8_t)v) & 0xffff) | ((uint32_t)(int32_t)(int8_t)(v >> 16) << 16); break; /* SXTAB16 */
                        case 3: v &= 0x00ff00ff; break;                       /* UXTAB16 */
                        case 4: v = (uint32_t)(int32_t)(int8_t)v; break;      /* SXTAB */
                        case 5: v &= 0xff; break;                             /* UXTAB */
                        default: undefined(cpu, op); return;
                    }
                    if (rn != 15) {
                        if (((hw1 >> 4) & 7) == 2 || ((hw1 >> 4) & 7) == 3) {
                            v = ((cpu->r[rn] + v) & 0xffff) | (((cpu->r[rn] >> 16) + (v >> 16)) << 16);
                        } else {
                            v += cpu->r[rn];
                        }
                    }
                    cpu->r[rd] = v;
                    return;
                }
                if ((hw1 & 0x80) && (hw2 & 0xc0) == 0x80) {
                    /* misc: REV, RBIT, CLZ, SEL, QADD... */
                    a = cpu->r[rm];
                    switch (((hw1 >> 4) & 3) << 2 | ((hw2 >> 4) & 3)) {
                        case 0x4: r = (a >> 24) | ((a >> 8) & 0xff00) | ((a << 8) & 0xff0000) | (a << 24); break;
                        case 0x5: r = ((a >> 8) & 0x00ff00ff) | ((a << 8) & 0xff00ff00); break;
                        case 0x6: {
                            int i;
                            r = 0;
                            for (i = 0; i < 32; i++) {
                                if (a & (1u << i)) {
                                    r |= 1u << (31 - i);
                                }
                            }
                            break;
                        }
                        case 0x7: r = (uint32_t)(int32_t)(int16_t)(((a >> 8) & 0xff) | ((a & 0xff) << 8)); break;
                        case 0x8: {
                            int i;
                            for (i = 0; i < 4; i++) {
                                uint32_t m = 0xffu << (8 * i);
                                r = (i == 0) ? 0 : r;
                                r |= ((cpu->ge >> i) & 1) ? (cpu->r[rn] & m) : (a & m);
                            }
                            break;
                        }
                        case 0xc: {
                            int n2 = 0;
                            if (a == 0) {
                                n2 = 32;
                            } else {
                                while (!(a & 0x80000000)) {
                                    a <<= 1;
                                    n2++;
                                }
                            }
                            r = n2;
                            break;
                        }
                        case 0x0: case 0x1: case 0x2: case 0x3: {
                            /* QADD, QDADD, QSUB, QDSUB */
                            int sat, sat2 = 0;
                            int64_t x = (int32_t)cpu->r[rn];
                            int64_t y = (int32_t)a;
                            int k = (hw2 >> 4) & 3;
                            if (k & 1) {
                                x = sat_signed(cpu, 2 * x, 32, &sat2);
                            }
                            r = (uint32_t)sat_signed(cpu, (k & 2) ? y - x : y + x, 32, &sat);
                            if (sat || sat2) {
                                cpu->q = 1;
                            }
                            break;
                        }
                        default:
                            undefined(cpu, op);
                            return;
                    }
                    cpu->r[rd] = r;
                    return;
                }
                if ((hw1 & 0x80) == 0x80 && (hw2 & 0x80) == 0x00) {
                    /* parallel add/sub, only the unsigned/signed 8/16 bit plain forms */
                    int op1 = (hw1 >> 4) & 7, op2 = (hw2 >> 4) & 3;
                    uint32_t x = cpu->r[rn], y = cpu->r[rm];
                    int i;
                    r = 0;
                    if (op2 == 0 && (op1 == 4 || op1 == 0 || op1 == 6 || op1 == 2 || op1 == 1 || op1 == 5)) {
                        /* op1: 0 ADD8 1 ADD16 2 SUB8/ASX? -> use table below */
                    }
                    if (op2 == 0) {
                        uint32_t ge = 0;
                        int sgn = !(hw2 & 0x40) && !((hw1 >> 4) & 0) ;
                        (void)sgn;
                        switch (op1) {
                            case 0: /* SADD8 / UADD8 (bit 6 of hw2: 1 = unsigned) */
                            case 4: /* SSUB8 / USUB8 */
                                for (i = 0; i < 4; i++) {
                                    int32_t xa, ya, s2;
                                    if ((hw2 >> 6) & 1) {
                                        xa = (x >> (8 * i)) & 0xff;
                                        ya = (y >> (8 * i)) & 0xff;
                                    } else {
                                        xa = (int8_t)(x >> (8 * i));
                                        ya = (int8_t)(y >> (8 * i));
                                    }
                                    s2 = (op1 == 0) ? xa + ya : xa - ya;
                                    r |= ((uint32_t)s2 & 0xff) << (8 * i);
                                    if ((hw2 >> 6) & 1) {
                                        if ((op1 == 0) ? (s2 >= 0x100) : (s2 >= 0)) {
                                            ge |= 1u << i;
                                        }
                                    } else if (s2 >= 0) {
                                        ge |= 1u << i;
                                    }
                                }
                                cpu->ge = ge;
                                cpu->r[rd] = r;
                                return;
                            case 1: /* SADD16 / UADD16 */
                            case 5: /* SSUB16 / USUB16 */
                                for (i = 0; i < 2; i++) {
                                    int32_t xa, ya, s2;
                                    if ((hw2 >> 6) & 1) {
                                        xa = (x >> (16 * i)) & 0xffff;
                                        ya = (y >> (16 * i)) & 0xffff;
                                    } else {
                                        xa = (int16_t)(x >> (16 * i));
                                        ya = (int16_t)(y >> (16 * i));
                                    }
                                    s2 = (op1 == 1) ? xa + ya : xa - ya;
                                    r |= ((uint32_t)s2 & 0xffff) << (16 * i);
                                    if ((hw2 >> 6) & 1) {
                                        if ((op1 == 1) ? (s2 >= 0x10000) : (s2 >= 0)) {
                                            ge |= 3u << (2 * i);
                                        }
                                    } else if (s2 >= 0) {
                                        ge |= 3u << (2 * i);
                                    }
                                }
                                cpu->ge = ge;
                                cpu->r[rd] = r;
                                return;
                            default:
                                break;
                        }
                    }
                    undefined(cpu, op);
                    return;
                }
                undefined(cpu, op);
                return;
            }
            if ((hw1 & 0x0f80) == 0x0b00) {
                /* multiply, multiply accumulate, absolute difference */
                int ra = (hw2 >> 12) & 15;
                rn = hw1 & 15;
                rd = (hw2 >> 8) & 15;
                rm = hw2 & 15;
                a = cpu->r[rn];
                b = cpu->r[rm];
                switch ((hw1 >> 4) & 7) {
                    case 0:
                        if ((hw2 & 0xf0) == 0) {
                            r = a * b + (ra == 15 ? 0 : cpu->r[ra]);
                        } else if ((hw2 & 0xf0) == 0x10) {
                            r = cpu->r[ra] - a * b;
                        } else {
                            undefined(cpu, op);
                            return;
                        }
                        cpu->r[rd] = r;
                        return;
                    case 1: { /* SMLAxy / SMULxy */
                        int32_t x = (hw2 & 0x20) ? (int16_t)(a >> 16) : (int16_t)a;
                        int32_t y = (hw2 & 0x10) ? (int16_t)(b >> 16) : (int16_t)b;
                        int64_t p = (int64_t)x * y;
                        if (ra != 15) {
                            p += (int32_t)cpu->r[ra];
                            if (p != (int32_t)p) {
                                cpu->q = 1;
                            }
                        }
                        cpu->r[rd] = (uint32_t)p;
                        return;
                    }
                    case 2: case 4: { /* SMLAD/SMUAD, SMLSD/SMUSD (X: swap halves) */
                        uint32_t bb = (hw2 & 0x10) ? ((b >> 16) | (b << 16)) : b;
                        int64_t p1 = (int64_t)(int16_t)a * (int16_t)bb;
                        int64_t p2 = (int64_t)(int16_t)(a >> 16) * (int16_t)(bb >> 16);
                        int64_t p = (((hw1 >> 4) & 7) == 2) ? p1 + p2 : p1 - p2;
                        if (ra != 15) {
                            p += (int32_t)cpu->r[ra];
                        }
                        if (p != (int32_t)p) {
                            cpu->q = 1;
                        }
                        cpu->r[rd] = (uint32_t)p;
                        return;
                    }
                    case 3: { /* SMLAWy / SMULWy */
                        int32_t y = (hw2 & 0x10) ? (int16_t)(b >> 16) : (int16_t)b;
                        int64_t p = ((int64_t)(int32_t)a * y) >> 16;
                        if (ra != 15) {
                            p += (int32_t)cpu->r[ra];
                            if (p != (int32_t)p) {
                                cpu->q = 1;
                            }
                        }
                        cpu->r[rd] = (uint32_t)p;
                        return;
                    }
                    case 5: { /* SMMLA / SMMUL */
                        int64_t p = (int64_t)(int32_t)a * (int32_t)b;
                        if (ra != 15) {
                            p += (int64_t)(int32_t)cpu->r[ra] << 32;
                        }
                        if (hw2 & 0x10) {
                            p += 0x80000000LL;
                        }
                        cpu->r[rd] = (uint32_t)(p >> 32);
                        return;
                    }
                    case 7: { /* USAD8 / USADA8 */
                        int i;
                        r = 0;
                        for (i = 0; i < 4; i++) {
                            int d2 = (int)((a >> (8 * i)) & 0xff) - (int)((b >> (8 * i)) & 0xff);
                            r += d2 < 0 ? -d2 : d2;
                        }
                        if (ra != 15) {
                            r += cpu->r[ra];
                        }
                        cpu->r[rd] = r;
                        return;
                    }
                    default:
                        undefined(cpu, op);
                        return;
                }
            }
            if ((hw1 & 0x0f80) == 0x0b80) {
                /* long multiply, divide */
                int rdlo = (hw2 >> 12) & 15, rdhi = (hw2 >> 8) & 15;
                rn = hw1 & 15;
                rm = hw2 & 15;
                a = cpu->r[rn];
                b = cpu->r[rm];
                switch (((hw1 >> 4) & 7) << 4 | ((hw2 >> 4) & 15)) {
                    case 0x00: { /* SMULL */
                        int64_t p = (int64_t)(int32_t)a * (int32_t)b;
                        cpu->r[rdlo] = (uint32_t)p;
                        cpu->r[rdhi] = (uint32_t)((uint64_t)p >> 32);
                        return;
                    }
                    case 0x1f: /* SDIV */
                        if (b == 0) {
                            r = 0;
                        } else if (a == 0x80000000 && b == 0xffffffff) {
                            r = 0x80000000;
                        } else {
                            r = (uint32_t)((int32_t)a / (int32_t)b);
                        }
                        cpu->r[rdhi] = r;
                        return;
                    case 0x20: { /* UMULL */
                        uint64_t p = (uint64_t)a * b;
                        cpu->r[rdlo] = (uint32_t)p;
                        cpu->r[rdhi] = (uint32_t)(p >> 32);
                        return;
                    }
                    case 0x3f: /* UDIV */
                        cpu->r[rdhi] = b ? a / b : 0;
                        return;
                    case 0x40: { /* SMLAL */
                        int64_t p = (int64_t)(int32_t)a * (int32_t)b;
                        uint64_t acc = ((uint64_t)cpu->r[rdhi] << 32) | cpu->r[rdlo];
                        acc += (uint64_t)p;
                        cpu->r[rdlo] = (uint32_t)acc;
                        cpu->r[rdhi] = (uint32_t)(acc >> 32);
                        return;
                    }
                    case 0x60: { /* UMLAL */
                        uint64_t acc = ((uint64_t)cpu->r[rdhi] << 32) | cpu->r[rdlo];
                        acc += (uint64_t)a * b;
                        cpu->r[rdlo] = (uint32_t)acc;
                        cpu->r[rdhi] = (uint32_t)(acc >> 32);
                        return;
                    }
                    case 0x66: { /* UMAAL */
                        uint64_t acc = (uint64_t)a * b + cpu->r[rdhi] + cpu->r[rdlo];
                        cpu->r[rdlo] = (uint32_t)acc;
                        cpu->r[rdhi] = (uint32_t)(acc >> 32);
                        return;
                    }
                    default:
                        undefined(cpu, op);
                        return;
                }
            }
            undefined(cpu, op);
            return;
    }
}

/* ------------------------------------------------------------------------- */
/* VFP (single precision subset) */

static inline float sf(armm4_t *cpu, int n)
{
    return cpu->s.f[n];
}

static void vfp_set_flags(armm4_t *cpu, float a, float b)
{
    uint32_t f;
    if (isnan(a) || isnan(b)) {
        f = 0x3;
    } else if (a == b) {
        f = 0x6;
    } else if (a < b) {
        f = 0x8;
    } else {
        f = 0x2;
    }
    cpu->fpscr = (cpu->fpscr & 0x0fffffff) | (f << 28);
}

static void exec_vfp(armm4_t *cpu, uint32_t op)
{
    uint32_t hw1 = op >> 16, hw2 = op & 0xffff;
    int coproc = (hw2 >> 8) & 15;
    int d, n, m;

    if (coproc != 10 && coproc != 11) {
        undefined(cpu, op);
        return;
    }
    if ((hw1 & 0x0e00) == 0x0c00) {
        /* extension register load/store */
        int p = (hw1 >> 8) & 1, u = (hw1 >> 7) & 1, w = (hw1 >> 5) & 1, l = (hw1 >> 4) & 1;
        int rn = hw1 & 15;
        int dbit = (hw1 >> 6) & 1;
        int vd = (hw2 >> 12) & 15;
        int imm8 = hw2 & 0xff;
        uint32_t addr;
        int i, cnt, first;

        if ((hw1 & 0x01e0) == 0x0040) {
            /* VMOV two core registers <-> two singles / double */
            int rt = (hw2 >> 12) & 15, rt2 = hw1 & 15;
            m = ((hw2 & 15) << 1) | ((hw2 >> 5) & 1);
            if (coproc == 11) {
                m = (hw2 & 15) * 2 + (((hw2 >> 5) & 1) << 5);
            }
            if (l) {
                cpu->r[rt] = cpu->s.u[m & 31];
                cpu->r[rt2] = cpu->s.u[(m + 1) & 31];
            } else {
                cpu->s.u[m & 31] = cpu->r[rt];
                cpu->s.u[(m + 1) & 31] = cpu->r[rt2];
            }
            return;
        }
        if (coproc == 10) {
            first = (vd << 1) | dbit;
            cnt = imm8;
        } else {
            first = ((dbit << 4) | vd) * 2;
            cnt = imm8 & ~1;
        }
        if (p == 1 && w == 0) {
            /* VLDR / VSTR */
            uint32_t base = (rn == 15) ? (cpu->r[15] & ~3u) : cpu->r[rn];
            addr = u ? base + imm8 * 4 : base - imm8 * 4;
            if (coproc == 10) {
                if (l) {
                    cpu->s.u[first] = RD32(addr);
                } else {
                    WR32(addr, cpu->s.u[first]);
                }
            } else {
                if (l) {
                    cpu->s.u[first & 31] = RD32(addr);
                    cpu->s.u[(first + 1) & 31] = RD32(addr + 4);
                } else {
                    WR32(addr, cpu->s.u[first & 31]);
                    WR32(addr + 4, cpu->s.u[(first + 1) & 31]);
                }
            }
            return;
        }
        /* VLDM / VSTM / VPUSH / VPOP */
        addr = u ? cpu->r[rn] : cpu->r[rn] - cnt * 4;
        if (w) {
            cpu->r[rn] = u ? cpu->r[rn] + cnt * 4 : cpu->r[rn] - cnt * 4;
        }
        for (i = 0; i < cnt; i++) {
            if (l) {
                cpu->s.u[(first + i) & 31] = RD32(addr + 4 * i);
            } else {
                WR32(addr + 4 * i, cpu->s.u[(first + i) & 31]);
            }
        }
        return;
    }
    if ((hw1 & 0x0f00) == 0x0e00 && (hw2 & 0x10)) {
        /* core <-> extension register transfers */
        int rt = (hw2 >> 12) & 15;
        int l = (hw1 >> 4) & 1;
        if (((hw1 >> 5) & 7) == 7 && coproc == 10) {
            /* VMRS / VMSR */
            if (l) {
                if (rt == 15) {
                    cpu->n = (cpu->fpscr >> 31) & 1;
                    cpu->z = (cpu->fpscr >> 30) & 1;
                    cpu->c = (cpu->fpscr >> 29) & 1;
                    cpu->v = (cpu->fpscr >> 28) & 1;
                } else {
                    cpu->r[rt] = cpu->fpscr;
                }
            } else {
                cpu->fpscr = cpu->r[rt];
            }
            return;
        }
        if (((hw1 >> 5) & 7) == 0 && coproc == 10) {
            /* VMOV core <-> single */
            n = ((hw1 & 15) << 1) | ((hw2 >> 7) & 1);
            if (l) {
                cpu->r[rt] = cpu->s.u[n];
            } else {
                cpu->s.u[n] = cpu->r[rt];
            }
            return;
        }
        if (coproc == 11 && ((hw1 >> 5) & 6) == 0) {
            /* VMOV scalar (Dn[x]) */
            n = ((hw1 & 15) * 2) + ((hw1 >> 5) & 1);
            if (l) {
                cpu->r[rt] = cpu->s.u[n & 31];
            } else {
                cpu->s.u[n & 31] = cpu->r[rt];
            }
            return;
        }
        undefined(cpu, op);
        return;
    }
    if ((hw1 & 0x0f00) == 0x0e00 && !(hw2 & 0x10)) {
        /* data processing, single precision only */
        int opc1 = ((hw1 >> 4) & 0xb), opc2 = hw1 & 15, opc3 = (hw2 >> 6) & 3;
        float a, b, r;
        if (coproc == 11) {
            undefined(cpu, op);
            return;
        }
        d = (((hw2 >> 12) & 15) << 1) | ((hw1 >> 6) & 1);
        n = ((hw1 & 15) << 1) | ((hw2 >> 7) & 1);
        m = ((hw2 & 15) << 1) | ((hw2 >> 5) & 1);
        a = sf(cpu, n);
        b = sf(cpu, m);
        switch (opc1) {
            case 0x0: r = (opc3 & 1) ? sf(cpu, d) - a * b : sf(cpu, d) + a * b; break; /* VMLA/VMLS */
            case 0x1: r = (opc3 & 1) ? -sf(cpu, d) + a * b : -sf(cpu, d) - a * b; break; /* VNMLS/VNMLA */
            case 0x2: r = (opc3 & 1) ? -(a * b) : a * b; break;                         /* VNMUL/VMUL */
            case 0x3: r = (opc3 & 1) ? a - b : a + b; break;                            /* VSUB/VADD */
            case 0x8: r = a / b; break;                                                 /* VDIV */
            case 0xa: r = (opc3 & 1) ? (-sf(cpu, d) + a * b) : (-sf(cpu, d) - a * b); break; /* VFNMS/VFNMA */
            case 0x9: case 0xb + 0: default:
                if (opc1 == 0x9 || opc1 == 0xa) {
                    /* VFMA/VFMS approx */
                    r = (opc3 & 1) ? sf(cpu, d) - a * b : sf(cpu, d) + a * b;
                    break;
                }
                if (opc1 != 0xb) {
                    undefined(cpu, op);
                    return;
                }
                if (!(opc3 & 1)) {
                    /* VMOV immediate */
                    uint32_t imm8 = ((hw1 & 15) << 4) | (hw2 & 15);
                    uint32_t v = ((imm8 & 0x80) << 24) | (((imm8 & 0x40) ? 0x3e000000u : 0x40000000u))
                                 | ((imm8 & 0x3f) << 19);
                    cpu->s.u[d] = v;
                    return;
                }
                switch (opc2) {
                    case 0x0: r = (opc3 == 1) ? b : fabsf(b); if (opc3 == 1) { cpu->s.u[d] = cpu->s.u[m]; return; } break;
                    case 0x1: r = (opc3 == 1) ? -b : sqrtf(b); break;
                    case 0x4: case 0x5: /* VCMP / VCMPE */
                        vfp_set_flags(cpu, sf(cpu, d), (opc2 == 5) ? 0.0f : b);
                        return;
                    case 0x8: /* VCVT f32 <- s32/u32 */
                        if (opc3 & 2) {
                            cpu->s.f[d] = (float)(int32_t)cpu->s.u[m];
                        } else {
                            cpu->s.f[d] = (float)cpu->s.u[m];
                        }
                        return;
                    case 0xc: case 0xd: /* VCVT u32/s32 <- f32 */
                        {
                            float f = b;
                            int rtz = (opc3 & 2) != 0;
                            if (!rtz) {
                                f = nearbyintf(f);
                            }
                            if (opc2 == 0xd) {
                                int32_t iv;
                                if (isnan(f)) {
                                    iv = 0;
                                } else if (f >= 2147483648.0f) {
                                    iv = 0x7fffffff;
                                } else if (f < -2147483648.0f) {
                                    iv = (int32_t)0x80000000;
                                } else {
                                    iv = (int32_t)f;
                                }
                                cpu->s.u[d] = (uint32_t)iv;
                            } else {
                                uint32_t uv;
                                if (isnan(f) || f <= 0.0f) {
                                    uv = 0;
                                } else if (f >= 4294967296.0f) {
                                    uv = 0xffffffff;
                                } else {
                                    uv = (uint32_t)f;
                                }
                                cpu->s.u[d] = uv;
                            }
                            return;
                        }
                    default:
                        undefined(cpu, op);
                        return;
                }
                break;
        }
        cpu->s.f[d] = r;
        return;
    }
    undefined(cpu, op);
}

/* ------------------------------------------------------------------------- */

static void check_interrupts(armm4_t *cpu)
{
    int i, best = -1, bestprio = 1000, cur;

    if (!irq_dirty) {
        return;
    }
    irq_dirty = 0;
    /* external interrupt n is exception 16 + n: pending bit 16+n vs enabled bit n */
    uint32_t any = (cpu->pending[0] & (0xfffcu | (nvic_enabled[0] << 16)))
                   | (cpu->pending[1] & ((nvic_enabled[0] >> 16) | (nvic_enabled[1] << 16)))
                   | (cpu->pending[2] & ((nvic_enabled[1] >> 16) | (nvic_enabled[2] << 16)))
                   | (cpu->pending[3] & ((nvic_enabled[2] >> 16) | (nvic_enabled[3] << 16)));

    if (!any) {
        return;
    }
    if ((cpu->primask & 1) && !(any & ((1u << ARMM4_EXC_NMI) | (1u << ARMM4_EXC_HARDFAULT)))) {
        return;
    }
    cur = exec_priority(cpu);
    for (i = 2; i < 128; i++) {
        if (BIT_TST(cpu->pending, i)) {
            int p;
            if (i >= 16 && !BIT_TST(nvic_enabled, i - 16)) {
                continue;
            }
            p = (i == ARMM4_EXC_NMI) ? -2 : (i == ARMM4_EXC_HARDFAULT ? -1 : cpu->prio[i]);
            if (p < bestprio) {
                bestprio = p;
                best = i;
            }
        }
    }
    if (best >= 0 && bestprio < cur) {
        exception_entry(cpu, best, cpu->r[15]);
    }
}

void armm4_step(armm4_t *cpu)
{
    uint32_t pc, hw1;

    check_interrupts(cpu);

    pc = cpu->r[15];
    hw1 = fetch16(cpu, pc);
    cpu->cycles++;

    /* busy wait on DWT_CYCCNT: "ldr rt, [rn]; cmp rt, rm; bmi back" with
       rn = &CYCCNT: jump ahead to the target (never past skip_limit) */
    if ((hw1 & 0xffc0) == 0x6800 && cpu->r[(hw1 >> 3) & 7] == 0xe0001004 && !in_it(cpu)) {
        uint32_t h2 = RD16(pc + 2), h3 = RD16(pc + 4);
        int rt = hw1 & 7;
        int rm = -1;
        if ((h2 & 0xffc0) == 0x4280 && (h2 & 7) == rt) {
            rm = (h2 >> 3) & 7;
        } else if ((h2 & 0xff00) == 0x4500 && ((h2 & 7) | ((h2 >> 4) & 8)) == rt) {
            rm = (h2 >> 3) & 15;
        }
        if (rm >= 0 && rm < 13 && h3 == 0xd4fc) {
            uint32_t target = cpu->r[rm];
            uint32_t now = (uint32_t)cpu->cycles + cyccnt_offset;
            int32_t d = (int32_t)(target - now);
            if (d > 0) {
                /* the ldr below then reads the target value: the loop ends
                   on its first pass */
                uint64_t to = cpu->cycles + (uint32_t)d;
                if (to > cpu->skip_limit) {
                    to = cpu->skip_limit;
                    cpu->skip_capped++;
                }
                if (to > cpu->cycles) {
                    cpu->cycles = to;
                }
            }
        }
    }

    if ((hw1 & 0xe000) == 0xe000 && (hw1 & 0x1800)) {
        uint32_t hw2 = fetch16(cpu, pc + 2);
        next_pc = pc + 4;
        cpu->r[15] = pc + 4;
        if (in_it(cpu)) {
            int pass = cond_pass(cpu, (cpu->it >> 4) & 15);
            it_advance(cpu);
            if (!pass) {
                cpu->r[15] = next_pc;
                return;
            }
        }
        exec32(cpu, hw1, hw2);
    } else {
        next_pc = pc + 2;
        cpu->r[15] = pc + 4;
        if (in_it(cpu)) {
            int pass = cond_pass(cpu, (cpu->it >> 4) & 15);
            /* IT inside IT is not allowed; advance before executing so that
               flag-setting rules (in_it) still see the block */
            if (!pass) {
                it_advance(cpu);
                cpu->r[15] = next_pc;
                return;
            }
            exec16(cpu, hw1);
            it_advance(cpu);
            cpu->r[15] = next_pc;
            return;
        }
        exec16(cpu, hw1);
    }
    cpu->r[15] = next_pc;
}

int armm4_run(armm4_t *cpu, int n)
{
    int i;
    const uint64_t limit = cpu->skip_limit;
    for (i = 0; i < n && !cpu->fault && cpu->cycles < limit; i++) {
        if ((i & 255) == 0) {
            systick_update(cpu);
        }
        if (cpu->r[15] == cpu->watch_pc) {
            cpu->watch_cb(cpu);
            if (cpu->cycles >= limit) {
                break;
            }
        }
        armm4_step(cpu);
    }
    return i;
}

void armm4_init(armm4_t *cpu)
{
    memset(cpu, 0, sizeof(*cpu));
    cpu->skip_limit = UINT64_MAX;
    cpu->watch_pc = 0xffffffff;
}

void armm4_reset(armm4_t *cpu)
{
    irq_dirty = 1;
    memset(cpu->r, 0, sizeof(cpu->r));
    memset(cpu->pending, 0, sizeof(cpu->pending));
    memset(active, 0, sizeof(active));
    memset(nvic_enabled, 0, sizeof(nvic_enabled));
    memset(cpu->prio, 0, sizeof(cpu->prio));
    cpu->n = cpu->z = cpu->c = cpu->v = cpu->q = 0;
    cpu->ge = 0;
    cpu->it = 0;
    cpu->ipsr = 0;
    cpu->primask = cpu->basepri = cpu->faultmask = cpu->control = 0;
    cpu->fpscr = 0;
    cpu->cpacr = 0;
    cpu->vtor = 0;
    cpu->fault = 0;
    cpu->wfi = 0;
    systick_csr = systick_rvr = 0;
    cpu->r[13] = RD32(0) & ~3u;
    cpu->msp = cpu->r[13];
    cpu->psp = 0;
    cpu->r[14] = 0xffffffff;
    cpu->r[15] = RD32(4) & ~1u;
}

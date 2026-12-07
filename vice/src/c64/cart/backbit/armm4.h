/*
 * armm4.h - Small ARM Cortex-M4 (ARMv7E-M, Thumb-2, single precision FPU)
 *           interpreter, used to run cartridge firmware (BackBit).
 *
 * This file is part of VICE, the Versatile Commodore Emulator.
 * See README for copyright notice.
 *
 *  This program is free software; you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation; either version 2 of the License, or
 *  (at your option) any later version.
 */

#ifndef VICE_ARMM4_H
#define VICE_ARMM4_H

#include <stdint.h>

/* memory map callbacks for everything that is not flash or RAM */
typedef uint32_t (*armm4_read_t)(void *ctx, uint32_t addr, int size);
typedef void (*armm4_write_t)(void *ctx, uint32_t addr, uint32_t value, int size);

typedef struct armm4_s {
    uint32_t r[16];
    int n, z, c, v, q;
    uint32_t ge;                /* GE[3:0] for SIMD instructions */
    uint32_t it;                /* ITSTATE (8 bits) */
    uint32_t ipsr;              /* current exception number, 0 = thread */
    uint32_t primask, basepri, faultmask, control;
    uint32_t msp, psp;          /* banked stack pointers (the inactive one) */
    uint32_t exc_frame;         /* unused, kept for snapshots */

    /* FPU */
    union {
        uint32_t u[32];
        float f[32];
    } s;
    uint32_t fpscr;
    uint32_t cpacr;

    /* memory */
    const uint8_t *flash;
    uint32_t flash_size;
    uint8_t *ram;               /* contiguous RAM block */
    uint32_t ram_base, ram_size;
    void *ctx;
    armm4_read_t io_read;
    armm4_write_t io_write;

    /* system */
    uint32_t vtor;
    uint64_t cycles;            /* instructions executed (1 cycle each, approx.) */
    uint32_t pending[4];        /* pending external/system exceptions, bit = exception number */
    uint8_t prio[128];          /* exception priorities (system + external) */
    uint32_t fault;             /* non zero after an unrecoverable fault */
    uint32_t fault_pc;
    int wfi;                    /* waiting for interrupt */
    uint64_t skip_limit;        /* busy waits are never skipped past this cycle */

    /* for the host: replay of bus loop iterations */
    uint32_t ram_gen;           /* incremented on every RAM write */
    uint32_t ppb_other;         /* incremented on PPB accesses other than CYCCNT reads */
    uint32_t skip_capped;       /* incremented when a busy wait skip hits skip_limit */
    uint32_t watch_pc;          /* watch_cb is called before executing this address */
    void (*watch_cb)(struct armm4_s *cpu);
} armm4_t;

void armm4_init(armm4_t *cpu);
void armm4_reset(armm4_t *cpu);
/* run up to n instructions, returns the number executed */
int armm4_run(armm4_t *cpu, int n);
void armm4_step(armm4_t *cpu);
void armm4_set_pending(armm4_t *cpu, int exc, int on);

uint32_t armm4_read(armm4_t *cpu, uint32_t addr, int size);
void armm4_write(armm4_t *cpu, uint32_t addr, uint32_t value, int size);

/* exception numbers */
#define ARMM4_EXC_NMI       2
#define ARMM4_EXC_HARDFAULT 3
#define ARMM4_EXC_SVC       11
#define ARMM4_EXC_PENDSV    14
#define ARMM4_EXC_SYSTICK   15
#define ARMM4_EXC_IRQ(n)    (16 + (n))

#endif

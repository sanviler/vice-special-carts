/* standalone boot test for the BackBit firmware on the armm4 core */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "armm4.h"
#include "k64sdhc.h"
static k64sdhc_t sd;
static uint32_t memr(void *c, uint32_t a, int s);
static void memw(void *c, uint32_t a, uint32_t v, int s);

static uint8_t flash[0x80000];
static uint8_t ram[0x40000];
static uint32_t regs[0x100000 / 4 * 4]; /* sparse store for 0x40000000-0x400fffff */
static armm4_t cpu;
static uint32_t gpio_in[5] = {0, 0, 0, 0, 1u << 26};
static int verbose = 0;
static uint32_t seen[0x40000];

static uint32_t *reg(uint32_t a) { return &regs[(a & 0xfffff) >> 2]; }

static uint32_t mcg_s(void)
{
    uint8_t c1 = *reg(0x40064000) & 0xff, c6 = (*reg(0x40064004) >> 8) & 0xff;
    uint32_t s = 0x02 | 0x40;
    int clks = c1 >> 6;
    if (c1 & 4) s |= 0x10;
    if (c6 & 0x40) s |= 0x20;
    if (clks == 0) s |= (c6 & 0x40) ? 0x0c : 0;
    else s |= clks << 2;
    return s;
}

static uint8_t flexram[0x1000];

static uint32_t io_read(void *ctx, uint32_t a, int size)
{
    uint32_t v, sh = (a & 3) * 8;
    if (a >= 0x14000000 && a < 0x14001000) {
        v = flexram[a & 0xfff];
        if (size > 1) v |= flexram[(a + 1) & 0xfff] << 8;
        if (size > 2) v |= (flexram[(a + 2) & 0xfff] << 16) | ((uint32_t)flexram[(a + 3) & 0xfff] << 24);
        return v;
    }
    if (a >= 0x400b1000 && a < 0x400b1100) {
        v = k64sdhc_read(&sd, a & 0xff) >> sh;
        return size == 4 ? v : v & ((1u << (size * 8)) - 1);
    }
    if ((a & ~3u) == 0x40020000) { /* FTFE: FSTAT=CCIF, FCNFG=RAMRDY|EEERDY */
        v = (*reg(0x40020000) & 0xffff0000) | 0x80 | (0x03 << 8);
        v >>= sh;
        return size == 4 ? v : v & ((1u << (size * 8)) - 1);
    }
    if (a >= 0x400ff000 && a < 0x400ff140) {
        int port = (a - 0x400ff000) >> 6, r = (a & 0x3f) & ~3;
        if (r == 0x10) v = gpio_in[port];
        else v = *reg(a & ~3u);
        return (v >> sh) & (size == 4 ? 0xffffffff : (1u << (size * 8)) - 1);
    }
    if ((a & ~3u) == 0x40064004) { /* MCG C5..C8 word, S at +2 */
        v = (*reg(0x40064004) & 0xff00ffff) | (mcg_s() << 16);
    } else if ((a & ~3u) == 0x4007e000) { /* SMC: PMSTAT at +3 */
        uint32_t pm = (*reg(0x4007e000) >> 8) & 0xff;
        v = (*reg(0x4007e000) & 0x00ffffff) | ((((pm >> 5) & 3) == 3 ? 0x80u : 0x01u) << 24);
    } else if ((a & ~3u) == 0x4007d000) { /* PMC */
        v = *reg(a & ~3u) | 0x04000000; /* REGSC: REGONS */
    } else {
        v = *reg(a & ~3u);
    }
    if (verbose && !seen[(a & 0xfffff) >> 2]) { seen[(a & 0xfffff) >> 2] = 1; fprintf(stderr, "rd %08x (pc %08x)\n", a, cpu.r[15]); }
    v >>= sh;
    return size == 4 ? v : v & ((1u << (size * 8)) - 1);
}

static void io_write(void *ctx, uint32_t a, uint32_t value, int size)
{
    uint32_t *p = reg(a & ~3u), sh = (a & 3) * 8, m;
    if (a >= 0x400b1000 && a < 0x400b1100) {
        if (size != 4) { uint32_t o = k64sdhc_read(&sd, a & 0xfc); m = ((1u << (size * 8)) - 1) << sh; value = (o & ~m) | ((value << sh) & m); }
        k64sdhc_write(&sd, a & 0xfc, value);
        armm4_set_pending(&cpu, ARMM4_EXC_IRQ(81), k64sdhc_irq_line(&sd));
        return;
    }
    if (a >= 0x14000000 && a < 0x14001000) {
        int i;
        for (i = 0; i < size; i++) flexram[(a + i) & 0xfff] = value >> (8 * i);
        return;
    }
    if (a >= 0x400ff000 && a < 0x400ff140) {
        int port = (a - 0x400ff000) >> 6, r = (a & 0x3f) & ~3;
        uint32_t *pdor = reg(0x400ff000 + port * 0x40);
        if (r == 4) { *pdor |= value << sh; return; }
        if (r == 8) { *pdor &= ~(value << sh); return; }
        if (r == 12) { *pdor ^= value << sh; return; }
    }
    m = size == 4 ? 0xffffffff : ((1u << (size * 8)) - 1) << sh;
    *p = (*p & ~m) | ((value << sh) & m);
}

static int load_hex(const char *fn)
{
    FILE *f = fopen(fn, "r"); char line[600]; uint32_t ext = 0; int max = 0;
    if (!f) return -1;
    memset(flash, 0xff, sizeof(flash));
    while (fgets(line, sizeof line, f)) {
        unsigned n, a, t, i, b;
        if (line[0] != ':') continue;
        sscanf(line + 1, "%2x%4x%2x", &n, &a, &t);
        if (t == 0) for (i = 0; i < n; i++) { sscanf(line + 9 + 2 * i, "%2x", &b); if (ext + a + i < sizeof flash) { flash[ext + a + i] = b; if ((int)(ext+a+i) > max) max = ext+a+i; } }
        else if (t == 4) { sscanf(line + 9, "%4x", &a); ext = a << 16; }
        else if (t == 2) { sscanf(line + 9, "%4x", &a); ext = a << 4; }
    }
    fclose(f);
    return max + 1;
}

int main(int argc, char **argv)
{
    long total = argc > 2 ? atol(argv[2]) : 50000000;
    long i;
    verbose = argc > 3 && atoi(argv[3]);
    if (load_hex(argv[1]) < 0) { perror("hex"); return 1; }
    armm4_init(&cpu);
    cpu.flash = flash; cpu.flash_size = sizeof flash;
    cpu.ram = ram; cpu.ram_base = 0x1fff0000; cpu.ram_size = sizeof ram;
    cpu.io_read = io_read; cpu.io_write = io_write;
    armm4_reset(&cpu);
    { extern int k64sdhc_log; k64sdhc_log = getenv("SDLOG") != NULL; }
    k64sdhc_init(&sd); sd.ctx = &cpu; sd.mem_read = memr; sd.mem_write = memw;
    if (argc > 4 && k64sdhc_open(&sd, argv[4]) < 0) { perror("sd"); return 1; }
    fprintf(stderr, "reset sp=%08x pc=%08x flash0=%02x%02x%02x%02x\n", cpu.r[13], cpu.r[15], flash[0], flash[1], flash[2], flash[3]);
    for (i = 0; i < total && !cpu.fault; i += 1000000) {
        armm4_run(&cpu, 1000000);
        fprintf(stderr, "%5ldM pc=%08x lr=%08x sp=%08x ipsr=%d\n", i / 1000000 + 1, cpu.r[15], cpu.r[14], cpu.r[13], cpu.ipsr);
        if (cpu.r[15] >= 0x8800 && cpu.r[15] < 0xaa00) { fprintf(stderr, "in bus loop area\n"); }
    }
    { int p; for (p = 0; p < 5; p++) fprintf(stderr, "GPIO%c PDOR=%08x PDDR=%08x\n", 'A'+p, *reg(0x400ff000+p*0x40), *reg(0x400ff014+p*0x40)); }
    { int p, n; for (p = 0; p < 5; p++) { fprintf(stderr, "PORT%c mux:", 'A'+p); for (n = 0; n < 32; n++) { uint32_t v = *reg(0x40049000 + p*0x1000 + n*4); if (v) fprintf(stderr, " %d:%x", n, v); } fprintf(stderr, "\n"); } }
    if (cpu.fault) fprintf(stderr, "fault %d at %08x\n", cpu.fault, cpu.fault_pc);
    return 0;
}

static uint32_t memr(void *c, uint32_t a, int s) { return armm4_read(&cpu, a, s); }
static void memw(void *c, uint32_t a, uint32_t v, int s) { armm4_write(&cpu, a, v, s); }

/*
 * cartridge_host.c - Replacement for firmware/cartridges/cartridge.c and
 *                    kff.c on the host.
 *
 * The firmware cartridge handlers (bus emulation of the many cartridge types)
 * are not used: when a CRT is started the emulator attaches it with its own
 * cartridge emulation.  Only the KFF launcher registers are emulated here.
 *
 * Part of the KFF2 host port for VICE (GPL v2 or later, see kff2fw.h).
 */

#include "../firmware/cartridges/cartridge.h"

// Current ROM or RAM bank pointer
static u8 *crt_ptr;

/* Same list as crt_get_handler() in firmware/cartridges/cartridge.c, so the
   menu refuses exactly the CRT types the real cartridge refuses. */
static bool crt_is_supported(u32 cartridge_type)
{
    switch (cartridge_type) {
        case CRT_NORMAL_CARTRIDGE:
        case CRT_ACTION_REPLAY:
        case CRT_KCS_POWER_CARTRIDGE:
        case CRT_FINAL_CARTRIDGE_III:
        case CRT_SIMONS_BASIC:
        case CRT_SUPER_GAMES:
        case CRT_EPYX_FASTLOAD:
        case CRT_C64_GAME_SYSTEM_SYSTEM_3:
        case CRT_WARP_SPEED:
        case CRT_MACH_5:
        case CRT_C128_WARP_SPEED:
        case CRT_DINAMIC:
        case CRT_ZAXXON_SUPER_ZAXXON:
        case CRT_FUN_PLAY_POWER_PLAY:
        case CRT_MAGIC_DESK_DOMARK_HES_AUSTRALIA:
        case CRT_SUPER_SNAPSHOT_V5:
        case CRT_COMAL_80:
        case CRT_ROSS:
        case CRT_OCEAN_TYPE_1:
        case CRT_EASYFLASH:
        case CRT_PROPHET64:
        case CRT_DREAN:
        case CRT_FREEZE_FRAME:
        case CRT_FREEZE_MACHINE:
        case CRT_PAGEFOX:
        case CRT_RGCD:
        case CRT_C128_NORMAL_CARTRIDGE:
            return true;
    }
    return false;
}

/* Unused on the host (only referenced from c64_set_mode()) */
static void crt_install_handler(CFG_CRT_HEADER *crt_header)
{
}

static void ef_init(void)
{
}

static void ef3_handler(void)
{
}

static void reu_init(void)
{
}

static void reu_handler(void)
{
}

/* EF3 USB registers are not emulated: the firmware uses them only to send
   PRG files and for USB, both replaced by launch events. */
static inline bool ef3_can_putc(void)
{
    return true;
}

static void ef3_putc(u8 data)
{
}

static inline bool ef3_gotc(void)
{
    return false;
}

static u8 ef3_getc(void)
{
    host_check_stop();
    return 0;
}

/* ------------------------------------------------------------------------- */
/* Kung Fu Flash launcher registers (from firmware/cartridges/kff.c) */

#define KFF_BUF (dat_buf)
#define KFF_RAM (crt_ram_buf)

// $de01 Command register in KFF RAM
#define KFF_COMMAND (*((volatile u8*)(KFF_RAM + 1)))

// $de04-$de05 Read buffer pointer register in KFF RAM
#define KFF_READ_PTR (*((volatile u16*)(KFF_RAM + 4)))

// $de06-$de07 Write buffer pointer register in KFF RAM
#define KFF_WRITE_PTR (*((volatile u16*)(KFF_RAM + 6)))

// $de09 ID register in KFF RAM (same address as EF3 USB Control register)
#define KFF_ID (*((u8*)(KFF_RAM + 9)))

static void kff_set_command(u8 cmd)
{
    KFF_READ_PTR = 0;
    KFF_WRITE_PTR = 0;

    __sync_synchronize();
    KFF_COMMAND = cmd;
}

static bool kff_get_reply(u8 cmd, u8 *reply)
{
    __sync_synchronize();
    *reply = KFF_COMMAND;
    if (cmd != *reply) {
        KFF_READ_PTR = 0;
        KFF_WRITE_PTR = 0;
        __sync_synchronize();
        return true;
    }

    /* Busy wait on the STM32; be nice to the host CPU */
    host_check_stop();
    kff2fw_os_sleep_us(100);
    return false;
}

static u8 kff_receive_byte(void)
{
    return KFF_BUF[KFF_READ_PTR++];
}

static void kff_send_byte(u8 data)
{
    KFF_BUF[KFF_WRITE_PTR++] = data;
}

static void kff_init(void)
{
    KFF_ID = KFF_ID_VALUE;
    kff_set_command(CMD_NONE);
}

static void kff_handler(void)
{
}

static void kff_reu_init(void)
{
    kff_init();
}

static void kff_reu_handler(void)
{
}

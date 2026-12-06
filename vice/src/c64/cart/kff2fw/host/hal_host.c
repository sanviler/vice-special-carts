/*
 * hal_host.c - Replacement for firmware/stm32h7b0xx (hal.c, c64_interface.c,
 *              usb.c, flash.c ...) when the KFF2 firmware runs on a host.
 *
 * Part of the KFF2 host port for VICE (GPL v2 or later, see kff2fw.h).
 */

#include "../firmware/print.h"

/* ------------------------------------------------------------------------- */
/* CMSIS / register helpers used by portable code */

#define __REV(x)    __builtin_bswap32(x)
#define __REV16(x)  ((u16)__builtin_bswap16(x))
#define MODIFY_REG(REG, CLEARMASK, SETMASK) \
    ((REG) = (((REG) & (~(CLEARMASK))) | (SETMASK)))

/* Firmware flash image (128KiB) with the launcher at offset 112KiB, like the
   real "KungFuFlash_v2.xx.upd" layout.  CRT_LAUNCHER points into it. */
static u8 host_flash[128 * 1024];
#define FLASH_BASE ((uintptr_t)host_flash)

/* Cartridge port lines (bit values only matter to this file) */
#define C64_GAME_HIGH       0x0001
#define C64_GAME_LOW        0x0002
#define C64_EXROM_HIGH      0x0004
#define C64_EXROM_LOW       0x0008
#define STATUS_LED_ON       0x0010
#define STATUS_LED_OFF      0x0020

/* The emulator owns GAME/EXROM.  The firmware only changes them in code
   paths that are replaced by launch events on the host. */
#define C64_CRT_CONTROL(state)      ((void)(state))
#define C64_INSTALL_HANDLER(handler) ((void)(handler))

/* ------------------------------------------------------------------------- */
/* Thread control */

static jmp_buf host_exit_jmp;
static volatile int host_stop_request;
static int host_log_enabled;

NO_RETURN host_exit(void)
{
    longjmp(host_exit_jmp, 1);
}

static inline void host_check_stop(void)
{
    if (host_stop_request) {
        host_exit();
    }
}

static void host_post_event(int event);

/* ------------------------------------------------------------------------- */
/* Timing */

static u64 host_timer_end;

static u64 host_now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (u64)ts.tv_sec * 1000000u + (u64)ts.tv_nsec / 1000u;
}

static inline void timer_reset(void)
{
    host_timer_end = 0;
}

static inline void timer_start_us(u32 us)
{
    host_timer_end = host_now_us() + us;
}

static inline void timer_start_ms(u32 ms)
{
    timer_start_us(ms * 1000);
}

static inline bool timer_elapsed(void)
{
    host_check_stop();
    return host_now_us() >= host_timer_end;
}

static inline void delay_us(u32 us)
{
    host_check_stop();
    kff2fw_os_sleep_us(us);
}

static void delay_ms(u32 ms)
{
    while (ms--) {
        delay_us(1000);
    }
}

/* ------------------------------------------------------------------------- */
/* Log output */

static void usart_putc(char ch)
{
    if (host_log_enabled) {
        fputc(ch, stderr);
    }
}

static inline void usart_wait_for_tx(void)
{
}

/* ------------------------------------------------------------------------- */
/* USB (not available on the host) */

static inline bool usb_gotc(void)
{
    host_check_stop();
    return false;
}

static inline char usb_getc(void)
{
    return 0;
}

static inline bool usb_can_putc(void)
{
    return true;
}

static void usb_putc(char ch)
{
}

static void usb_disable(void)
{
}

/* ------------------------------------------------------------------------- */
/* LED and buttons */

static inline void led_off(void)
{
}

static inline void led_on(void)
{
}

static void led_toggle(void)
{
}

static inline bool menu_button_pressed(void)
{
    return false;
}

static inline bool special_button_pressed(void)
{
    return false;
}

static void menu_button_enable(void)
{
}

/* ------------------------------------------------------------------------- */
/* C64 interface */

static inline bool c64_is_ntsc(void)
{
    return false;
}

/* On the STM32 this enables/disables the bus handler.  The menu code uses
   it as a flag (e.g. menu_loop() ends when the interface was disabled while
   loading a CRT), so keep track of it.  The emulated registers stay
   available all the time. */
static bool host_interface_active = true;

static inline bool c64_interface_active(void)
{
    return host_interface_active;
}

static void c64_interface(bool state)
{
    host_interface_active = state;
}

static void c64_wait_valid_clock(void)
{
}

static void c64_reset(void)
{
}

static void c64_reset_release(void)
{
}

static inline bool c64_is_reset(void)
{
    return false;
}

static inline void c64_enable(void)
{
}

static void c64_disable(void)
{
}

/* ------------------------------------------------------------------------- */
/* Flash (firmware upgrade is not supported on the host) */

static void flash_sector_program(u32 sector, void *dest, const void *src, size_t bytes)
{
    log("Firmware upgrade ignored on host (sector %u)", sector);
}

/* ------------------------------------------------------------------------- */
/* Restart */

static bool filesystem_unmount(void);

/* On the STM32 this resets the MCU, which also resets the C64 into the
   launcher.  On the host: ask the emulator to reset and end the thread,
   the emulator restarts it from the cartridge reset hook. */
NO_RETURN system_restart(void)
{
    host_post_event(KFF2FW_EVENT_RESET);
    host_exit();
}

static void set_menu_signature(void);

NO_RETURN restart_to_menu(void)
{
    set_menu_signature();
    system_restart();
}

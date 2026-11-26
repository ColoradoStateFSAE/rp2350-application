#pragma once
#include <cstdint>

#ifndef FLASH_SIZE
  #error "FLASH_SIZE in bytes must be defined in platformio.ini"
#endif

constexpr uint32_t KB = 1024;

constexpr uint32_t FLASH_BASE       = 0x10000000;

constexpr uint32_t BOOT_BASE        = FLASH_BASE;
constexpr uint32_t BOOT_SIZE        = 64 * KB;

constexpr uint32_t EEPROM_SIZE      = 4 * KB;
constexpr uint32_t EEPROM_BASE      = FLASH_BASE + FLASH_SIZE - EEPROM_SIZE;

constexpr uint32_t APP_AREA         = EEPROM_BASE - (FLASH_BASE + BOOT_SIZE);
constexpr uint32_t PART_SIZE        = ((APP_AREA / 2) / (4 * KB)) * (4 * KB);

constexpr uint32_t PART_A_BASE      = FLASH_BASE + BOOT_SIZE;
constexpr uint32_t PART_A_SIZE      = PART_SIZE;

constexpr uint32_t PART_B_BASE      = PART_A_BASE + PART_A_SIZE;
constexpr uint32_t PART_B_SIZE      = PART_SIZE;

// ld/linker_script.ld puts a 16-byte partition table at image + 0x2ff0, so an
// image's vector table (.text start) is always at image + 0x3000.
constexpr uint32_t APP_VECTOR_OFFSET = 0x3000;

static_assert(PART_A_SIZE == PART_B_SIZE,                           "Partition A and B are not the same size");
static_assert((PART_A_BASE & 0xFFF) == 0,                           "Partition A is not 4K aligned");
static_assert((PART_B_BASE & 0xFFF) == 0,                           "Partition B is not 4K aligned");
static_assert(PART_A_BASE + PART_A_SIZE <= PART_B_BASE,             "Partition A overlaps partition B");
static_assert(PART_B_BASE + PART_B_SIZE <= EEPROM_BASE,             "Partition B overlaps EEPROM");
static_assert(PART_A_BASE >= BOOT_BASE + BOOT_SIZE,                 "Partition A overlaps bootloader");

#ifdef PRINT_PART_SIZE
static_assert(PART_SIZE == 0, "PART_SIZE");
#endif

#ifdef PRINT_BOOT_SIZE
static_assert(BOOT_SIZE == 0, "BOOT_SIZE");
#endif

/*
 * jump_to_app.c - RP2350 (Cortex-M33, Secure state) jump to an image in flash
 *
 * Usage (from a bootloader's main(), in Thread mode - not from an ISR):
 *
 *     if (app_is_valid(APP_BASE))
 *         jump_to_app(APP_BASE);      // does not return
 *
 * The image at APP_BASE must be LINKED to run at 0x10010000 (its vector table
 * is the first thing in the binary, as with a normal pico-sdk build).
 */

#include <stdint.h>
#include <stdbool.h>

#define APP_BASE          0x10010000u   /* XIP flash + 64 KiB */

/* RP2350 memory map */
#define RP2350_SRAM_START 0x20000000u
#define RP2350_SRAM_END   0x20082000u   /* 520 KiB (SRAM0-9) */
#define RP2350_XIP_END    0x12000000u   /* 2 x 16 MiB chip-select windows */

/* Armv8-M architectural registers */
#define SYST_CSR   (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR   (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR   (*(volatile uint32_t *)0xE000E018u)
#define NVIC_ICER  ((volatile uint32_t *)0xE000E180u)
#define NVIC_ICPR  ((volatile uint32_t *)0xE000E280u)
#define SCB_ICSR   (*(volatile uint32_t *)0xE000ED04u)
#define SCB_VTOR   (*(volatile uint32_t *)0xE000ED08u)

#define ICSR_PENDSVCLR (1u << 27)
#define ICSR_PENDSTCLR (1u << 25)


__attribute__((noreturn))
static inline void jumpTo(uint32_t addr)
{
    const volatile uint32_t *vt = (const volatile uint32_t *)addr;
    uint32_t sp = vt[0];
    uint32_t pc = vt[1];

    __asm volatile ("cpsid i" ::: "memory");

    /* Stop SysTick */
    SYST_CSR = 0;
    SYST_RVR = 0;
    SYST_CVR = 0;

    /* Disable and clear every NVIC interrupt (unimplemented registers are RAZ/WI) */
    for (int i = 0; i < 16; i++) {
        NVIC_ICER[i] = 0xFFFFFFFFu;
        NVIC_ICPR[i] = 0xFFFFFFFFu;
    }
    SCB_ICSR = ICSR_PENDSVCLR | ICSR_PENDSTCLR;

    /* Point the vector table at the application */
    SCB_VTOR = addr;
    __asm volatile ("dsb\n\tisb" ::: "memory");

    /*
     * Put the core back in a reset-like state and branch:
     *   - clear stack limits (an old MSPLIM could fault the new stack)
     *   - BASEPRI = 0, CONTROL = 0 (privileged, MSP, no FP context)
     *   - load the app's initial MSP, re-enable interrupts, jump to reset handler
     */
    __asm volatile (
        "movs r2, #0        \n\t"
        "msr  msplim, r2    \n\t"
        "msr  psplim, r2    \n\t"
        "msr  basepri, r2   \n\t"
        "msr  control, r2   \n\t"
        "isb                \n\t"
        "msr  msp, %0       \n\t"
        "cpsie i            \n\t"
        "bx   %1            \n\t"
        :
        : "r" (sp), "r" (pc)
        : "r2", "memory");

    __builtin_unreachable();
}

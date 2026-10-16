/*
 * Copyright (C) 2026 COGIP Robotics association
 *
 * This file is subject to the terms and conditions of the GNU Lesser
 * General Public License v2.1. See the file LICENSE in the top level
 * directory for more details.
 */

/**
 * @ingroup     sys_riotboot_bootguard
 * @{
 * @file
 * @brief       riotboot confirmed-boot + rollback
 * @author      COGIP Robotics association
 * @}
 */

#include <stdint.h>

#include "kernel_defines.h"
#include "periph/wdt.h"
#include "periph/rtc.h"
#include "periph/rtc_mem.h"
#include "riotboot/slot.h"
#include "riotboot/bootguard.h"

#if IS_ACTIVE(CONFIG_RIOTBOOT_BOOTGUARD_ERASE)
#include "periph/flashpage.h"
#endif

/* Marks the stored state as valid; a power cycle (backup domain unpowered)
 * leaves a random value here, which reads as a cold boot. */
#define BOOTGUARD_MAGIC         (0x600db007UL)

/* Where the state lives inside the portable RTC backup memory. */
#define BOOTGUARD_RTC_OFFSET    (0U)

typedef struct {
    uint32_t magic;
    uint32_t attempts;
} bootguard_state_t;

/* The counter is stored in rtc_mem (RTC/backup-domain registers): a portable
 * "small persistent memory across reset" that survives warm resets (watchdog/
 * soft) and is cleared on power-off. rtc_mem_read/write only unlock the backup
 * domain, they do not reset it, so the counter is preserved. rtc_init() is
 * idempotent and does not clear the backup registers. */
static void _load(bootguard_state_t *st)
{
    rtc_init();
    rtc_mem_read(BOOTGUARD_RTC_OFFSET, st, sizeof(*st));
    if (st->magic != BOOTGUARD_MAGIC) {
        st->magic = BOOTGUARD_MAGIC;
        st->attempts = 0;
    }
}

static void _store(const bootguard_state_t *st)
{
    rtc_mem_write(BOOTGUARD_RTC_OFFSET, st, sizeof(*st));
}

int riotboot_bootguard(int slot)
{
    bootguard_state_t st;
    _load(&st);

    /* Arm the watchdog before jumping so a boot that hangs before the app
     * confirms is reset (and counted on the next boot). Left un-kicked here;
     * the application must kick it once it runs. */
    wdt_setup_reboot(0, CONFIG_RIOTBOOT_BOOTGUARD_WDT_MS);
    wdt_start();

    if (slot < 0) {
        /* nothing bootable anyway */
        return slot;
    }

    if (st.attempts >= CONFIG_RIOTBOOT_BOOTGUARD_MAX_ATTEMPTS) {
        int other = riotboot_slot_choose_except(slot);
        if (other >= 0) {
            /* rolled back: give the fallback slot a fresh count */
            st.attempts = 0;
            _store(&st);
#if IS_ACTIVE(CONFIG_RIOTBOOT_BOOTGUARD_ERASE)
            /* permanent invalidation: erase the failed slot's header so it
             * stays excluded across a cold boot too. Runs from the bootloader;
             * on parts where the slot shares the bootloader's flash bank, the
             * flashpage driver must run the erase from RAM (see the STM32H5
             * .ramfunc gating). */
            unsigned page = flashpage_page((void *)riotboot_slot_get_hdr(slot));
            flashpage_erase(page);
#endif
            return other;
        }
        /* no valid fallback: keep the current slot, restart the count */
        st.attempts = 0;
        _store(&st);
        return slot;
    }

    st.attempts++;
    _store(&st);
    return slot;
}

void riotboot_bootguard_confirm(void)
{
    bootguard_state_t st;
    _load(&st);
    if (st.attempts != 0) {
        st.attempts = 0;
        _store(&st);
    }
}

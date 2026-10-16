/*
 * Copyright (C) 2026 COGIP Robotics association
 *
 * This file is subject to the terms and conditions of the GNU Lesser
 * General Public License v2.1. See the file LICENSE in the top level
 * directory for more details.
 */

/**
 * @defgroup    sys_riotboot_bootguard riotboot confirmed-boot + rollback
 * @ingroup     sys_riotboot
 * @brief       Optional boot-attempt counter and automatic rollback for riotboot
 *
 * When @ref riotboot boots a slot, this optional module (enable with
 * `USEMODULE += riotboot_bootguard`) counts boot attempts in backup RAM and,
 * after @ref CONFIG_RIOTBOOT_BOOTGUARD_MAX_ATTEMPTS consecutive failures to
 * confirm a healthy boot, boots another valid slot instead (rollback). It also
 * arms the watchdog before jumping, so a boot that hangs *before* the
 * application runs is reset and counted too (closing the pre-main gap of an
 * application-side confirmed-boot).
 *
 * The application clears the counter with @ref riotboot_bootguard_confirm once
 * it has reached a known-good state.
 *
 * The counter lives in backup RAM (`.backup.noinit`): retained across warm
 * resets (watchdog/soft), lost on power-off (cold boot restarts the count).
 *
 * @{
 * @file
 * @brief       riotboot confirmed-boot + rollback
 * @author      COGIP Robotics association
 */

#ifndef RIOTBOOT_BOOTGUARD_H
#define RIOTBOOT_BOOTGUARD_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief   Consecutive failed boots before rolling back to another slot
 */
#ifndef CONFIG_RIOTBOOT_BOOTGUARD_MAX_ATTEMPTS
#define CONFIG_RIOTBOOT_BOOTGUARD_MAX_ATTEMPTS  (3U)
#endif

/**
 * @brief   Watchdog reboot window (ms) armed by the bootloader before jumping
 *
 * Must comfortably exceed the time from reset until the application first calls
 * @ref riotboot_bootguard_confirm (and starts kicking the watchdog).
 */
#ifndef CONFIG_RIOTBOOT_BOOTGUARD_WDT_MS
#define CONFIG_RIOTBOOT_BOOTGUARD_WDT_MS        (8000U)
#endif

/**
 * @brief   Rollback mode: 0 = exclude (default), 1 = erase
 *
 * - exclude: the bootloader simply boots another valid slot, no flash write.
 *   Reversible on cold boot (the slot is retried; it rolls back again in
 *   @ref CONFIG_RIOTBOOT_BOOTGUARD_MAX_ATTEMPTS warm resets if still bad).
 * - erase: additionally erase the failed slot's header, so it stays excluded
 *   even across a cold boot (permanent until reflashed).
 */
#ifndef CONFIG_RIOTBOOT_BOOTGUARD_ERASE
#define CONFIG_RIOTBOOT_BOOTGUARD_ERASE         (0)
#endif

/**
 * @brief   Apply confirmed-boot to a chosen slot (call from the bootloader)
 *
 * Increments the boot-attempt counter, arms the watchdog, and returns the slot
 * to actually boot: @p slot normally, or another valid slot when the attempt
 * counter has reached @ref CONFIG_RIOTBOOT_BOOTGUARD_MAX_ATTEMPTS.
 *
 * @param[in] slot  slot chosen by @ref riotboot_slot_choose (may be -1)
 *
 * @return  the slot to boot, or -1 if none is bootable
 */
int riotboot_bootguard(int slot);

/**
 * @brief   Mark the current boot as healthy (call from the application)
 *
 * Clears the boot-attempt counter so this slot is not rolled back. Call once a
 * known-good runtime state is reached.
 */
void riotboot_bootguard_confirm(void);

#ifdef __cplusplus
}
#endif

#endif /* RIOTBOOT_BOOTGUARD_H */
/** @} */

/*
 * Copyright (C) 2017 Kaspar Schleiser <kaspar@schleiser.de>
 *                    Inria
 *
 * This file is subject to the terms and conditions of the GNU Lesser
 * General Public License v2.1. See the file LICENSE in the top level
 * directory for more details.
 */

/**
 * @ingroup     bootloaders
 * @{
 *
 * @file
 * @brief      Minimal riot-based bootloader
 *
 * @author     Kaspar Schleiser <kaspar@schleiser.de>
 * @author     Francisco Acosta <francisco.acosta@inria.fr>
 *
 * @}
 */

#include "cpu.h"
#include "panic.h"
#include "riotboot/slot.h"

#ifdef MODULE_RIOTBOOT_BOOTGUARD
#include "riotboot/bootguard.h"
#endif

void kernel_init(void)
{
    int slot = riotboot_slot_choose();

#ifdef MODULE_RIOTBOOT_BOOTGUARD
    /* confirmed-boot: count boot attempts, roll back to the other slot after too
     * many failures, and arm the watchdog before jumping. */
    slot = riotboot_bootguard(slot);
#endif

    if (slot != -1) {
        riotboot_slot_jump(slot);
    }

    /* serious trouble! nothing to boot */
    while (1) {}
}

NORETURN void core_panic(core_panic_t crash_code, const char *message)
{
    (void)crash_code;
    (void)message;
    while (1) {}
}

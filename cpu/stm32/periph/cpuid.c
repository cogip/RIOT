/*
 * SPDX-FileCopyrightText: 2026 COGIP Robotics association
 * SPDX-License-Identifier: LGPL-2.1-only
 */

/**
 * @ingroup     cpu_stm32
 * @{
 *
 * @file
 * @brief       STM32H5 CPU ID, read with the instruction cache off
 *
 * @author      Gilles DOFFE <g.doffe@gmail.com>
 * @}
 */

#include <string.h>

#include "cpu.h"
#include "irq.h"
#include "periph/cpuid.h"

#if defined(CPU_FAM_STM32H5)
/**
 * @brief   Read the unique ID with the instruction cache off
 *
 * The UID sits in the read-only area, a cached read of it is a bus fault.
 */
void cpuid_get(void *id)
{
    unsigned state = irq_disable();
    bool enabled = ICACHE->CR & ICACHE_CR_EN;
    if (enabled) {
        ICACHE->CR &= ~ICACHE_CR_EN;
        while (ICACHE->SR & ICACHE_SR_BUSYF) {}
    }
    const volatile uint32_t *src = (const volatile uint32_t *)UID_BASE;
    uint32_t uid[CPUID_LEN / 4];
    for (unsigned i = 0; i < CPUID_LEN / 4; i++) {
        uid[i] = src[i];
    }
    if (enabled) {
        ICACHE->CR |= ICACHE_CR_EN;
    }
    irq_restore(state);
    memcpy(id, uid, CPUID_LEN);
}
#endif

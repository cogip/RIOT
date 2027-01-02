/*
 * SPDX-FileCopyrightText: 2026 COGIP Robotics association
 * SPDX-License-Identifier: LGPL-2.1-only
 */

#pragma once

/**
 * @ingroup     cpu_stm32
 * @{
 *
 * @file
 * @brief       Default STM32H5 clock configuration
 *
 * The STM32H5 family runs the system clock from one of:
 *  - HSI (high-speed internal RC, 64 MHz)
 *  - HSE (high-speed external crystal)
 *  - PLL1 sourced by HSI or HSE (default: 250 MHz target)
 *
 * @author      Gilles DOFFE <g.doffe@gmail.com>
 */

#include "kernel_defines.h"
#include "macros/units.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @name    H5 system clock source selection
 * @{
 */
/** Use PLL1 as system clock, default unless HSE or HSI is selected */
#ifndef CONFIG_USE_CLOCK_PLL
#if IS_ACTIVE(CONFIG_USE_CLOCK_HSE) || IS_ACTIVE(CONFIG_USE_CLOCK_HSI)
#define CONFIG_USE_CLOCK_PLL            0
#else
#define CONFIG_USE_CLOCK_PLL            1   /* PLL by default */
#endif
#endif

#if IS_ACTIVE(CONFIG_USE_CLOCK_PLL) && \
    (IS_ACTIVE(CONFIG_USE_CLOCK_HSE) || IS_ACTIVE(CONFIG_USE_CLOCK_HSI))
#error "Cannot select PLL together with HSE or HSI as system clock"
#endif

#if IS_ACTIVE(CONFIG_USE_CLOCK_HSE) && IS_ACTIVE(CONFIG_USE_CLOCK_HSI)
#error "Cannot select both HSE and HSI as system clock"
#endif
/** @} */

/**
 * @name    Oscillator default frequencies
 * @{
 */
/** HSI frequency */
#ifndef CONFIG_CLOCK_HSI
#define CONFIG_CLOCK_HSI                MHZ(64)
#endif
/** HSE frequency */
#ifndef CONFIG_CLOCK_HSE
#define CONFIG_CLOCK_HSE                MHZ(8)
#endif
/** @} */

#if IS_ACTIVE(CONFIG_BOARD_HAS_HSE) && (CONFIG_CLOCK_HSE < MHZ(4) || CONFIG_CLOCK_HSE > MHZ(50))
#error "HSE clock frequency must be between 4MHz and 50MHz"
#endif

/**
 * @name    PLL input source selection
 * @{
 */
#ifndef CONFIG_CLOCK_PLL_SRC_HSE
#if IS_ACTIVE(CONFIG_BOARD_HAS_HSE) && !IS_ACTIVE(CONFIG_CLOCK_PLL_SRC_HSI)
#define CONFIG_CLOCK_PLL_SRC_HSE        1
#else
#define CONFIG_CLOCK_PLL_SRC_HSE        0
#endif
#endif

#ifndef CONFIG_CLOCK_PLL_SRC_HSI
#if !IS_ACTIVE(CONFIG_CLOCK_PLL_SRC_HSE)
#define CONFIG_CLOCK_PLL_SRC_HSI        1
#else
#define CONFIG_CLOCK_PLL_SRC_HSI        0
#endif
#endif

#if IS_ACTIVE(CONFIG_CLOCK_PLL_SRC_HSE)
#define CLOCK_PLL_SRC                   (CONFIG_CLOCK_HSE)
#else
#define CLOCK_PLL_SRC                   (CONFIG_CLOCK_HSI)
#endif
/** @} */

/**
 * @name    PLL1 dividers
 *
 * SYSCLK = ((PLL_SRC / PLL_M) * PLL_N) / PLL_P
 *
 * PLL1 is configured for a 4 to 8 MHz VCO input (PLL1RGE), so PLL_SRC / M
 * must stay in that range. SYSCLK max is 250 MHz at VOS0.
 * @{
 */
#ifndef CONFIG_CLOCK_PLL_M
#if IS_ACTIVE(CONFIG_CLOCK_PLL_SRC_HSE) && (CONFIG_CLOCK_HSE == MHZ(8))
#define CONFIG_CLOCK_PLL_M              (1)
#elif IS_ACTIVE(CONFIG_CLOCK_PLL_SRC_HSE) && (CONFIG_CLOCK_HSE == MHZ(25))
#define CONFIG_CLOCK_PLL_M              (5)
#else /* HSI 64 MHz */
#define CONFIG_CLOCK_PLL_M              (16)
#endif
#endif

#ifndef CONFIG_CLOCK_PLL_N
#if IS_ACTIVE(CONFIG_CLOCK_PLL_SRC_HSE) && (CONFIG_CLOCK_HSE == MHZ(8))
#define CONFIG_CLOCK_PLL_N              (62)    /* VCO = 496 MHz, SYSCLK = 248 MHz */
#elif IS_ACTIVE(CONFIG_CLOCK_PLL_SRC_HSE) && (CONFIG_CLOCK_HSE == MHZ(25))
#define CONFIG_CLOCK_PLL_N              (100)   /* VCO = 500 MHz, SYSCLK = 250 MHz */
#else
#define CONFIG_CLOCK_PLL_N              (125)   /* VCO = 500 MHz, SYSCLK = 250 MHz */
#endif
#endif

#ifndef CONFIG_CLOCK_PLL_P
#define CONFIG_CLOCK_PLL_P              (2)
#endif
#ifndef CONFIG_CLOCK_PLL_Q
#define CONFIG_CLOCK_PLL_Q              (2)
#endif
#ifndef CONFIG_CLOCK_PLL_R
#define CONFIG_CLOCK_PLL_R              (2)
#endif
/** @} */

/**
 * @name    Derived clocks
 * @{
 */
#if IS_ACTIVE(CONFIG_USE_CLOCK_HSI)
#define CLOCK_CORECLOCK                 (CONFIG_CLOCK_HSI)
#elif IS_ACTIVE(CONFIG_USE_CLOCK_HSE)
#define CLOCK_CORECLOCK                 (CONFIG_CLOCK_HSE)
#elif IS_ACTIVE(CONFIG_USE_CLOCK_PLL)
#define CLOCK_CORECLOCK \
        ((CLOCK_PLL_SRC / CONFIG_CLOCK_PLL_M) * CONFIG_CLOCK_PLL_N) / CONFIG_CLOCK_PLL_P
#endif

/** PLL1 Q output, used as FDCAN kernel clock */
#define CLOCK_PLL1_Q_OUT \
        (((CLOCK_PLL_SRC / CONFIG_CLOCK_PLL_M) * CONFIG_CLOCK_PLL_N) / CONFIG_CLOCK_PLL_Q)

/** Maximum SYSCLK at VOS0 */
#define CLOCK_CORECLOCK_MAX             MHZ(250)
#if CLOCK_CORECLOCK > CLOCK_CORECLOCK_MAX
#error "SYSCLK exceeds the STM32H5 maximum of 250 MHz"
#endif

/** AHB prescaler */
#ifndef CONFIG_CLOCK_AHB_DIV
#define CONFIG_CLOCK_AHB_DIV            (1)
#endif
#define CLOCK_AHB                       (CLOCK_CORECLOCK / CONFIG_CLOCK_AHB_DIV)

#ifndef CONFIG_CLOCK_APB1_DIV
#define CONFIG_CLOCK_APB1_DIV           (1)
#endif
#define CLOCK_APB1                      (CLOCK_AHB / CONFIG_CLOCK_APB1_DIV)

#ifndef CONFIG_CLOCK_APB2_DIV
#define CONFIG_CLOCK_APB2_DIV           (1)
#endif
#define CLOCK_APB2                      (CLOCK_AHB / CONFIG_CLOCK_APB2_DIV)

#ifndef CONFIG_CLOCK_APB3_DIV
#define CONFIG_CLOCK_APB3_DIV           (1)
#endif
/** APB3 clock */
#define CLOCK_APB3                      (CLOCK_AHB / CONFIG_CLOCK_APB3_DIV)
/** @} */

#ifdef __cplusplus
}
#endif

/** @} */

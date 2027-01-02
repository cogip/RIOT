/*
 * SPDX-FileCopyrightText: 2026 COGIP Robotics association
 * SPDX-License-Identifier: LGPL-2.1-only
 */

#pragma once

/**
 * @ingroup     boards_stm32h573i-dk
 * @{
 *
 * @file
 * @brief       Peripheral MCU configuration for the STM32H573I-DK board
 *
 * @author      Gilles DOFFE <g.doffe@gmail.com>
 */

/* Add specific clock configuration (HSE, LSE) for this board here */
#ifndef CONFIG_BOARD_HAS_LSE
#define CONFIG_BOARD_HAS_LSE        1
#endif

#ifndef CONFIG_BOARD_HAS_HSE
#define CONFIG_BOARD_HAS_HSE        1
#endif

#ifndef CONFIG_CLOCK_HSE
#define CONFIG_CLOCK_HSE            MHZ(25)
#endif

#include "periph_cpu.h"
#include "clk_conf.h"
#include "cfg_timer_tim2.h"
#include "mii.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @name    UART configuration
 * @{
 */
static const uart_conf_t uart_config[] = {
    {
        .dev        = USART1,
        .rcc_mask   = RCC_APB2ENR_USART1EN,
        .rx_pin     = GPIO_PIN(PORT_A, 10),
        .tx_pin     = GPIO_PIN(PORT_A, 9),
        .rx_af      = GPIO_AF7,
        .tx_af      = GPIO_AF7,
        .bus        = APB2,
        .irqn       = USART1_IRQn,
    },
};

#define UART_0_ISR          (isr_usart1)

#define UART_NUMOF          ARRAY_SIZE(uart_config)
/** @} */

/**
 * @name    Ethernet configuration
 * @{
 */
static const eth_conf_t eth_config = {
    .mode = RMII,
    .speed = MII_BMCR_SPEED_100 | MII_BMCR_FULL_DPLX,
    .phy_addr = 0x00,
    .pins = {
        GPIO_PIN(PORT_G, 13),       /* RMII_TXD0     */
        GPIO_PIN(PORT_G, 12),       /* RMII_TXD1     */
        GPIO_PIN(PORT_G, 11),       /* RMII_TX_EN    */
        GPIO_PIN(PORT_C, 4),        /* RMII_RXD0     */
        GPIO_PIN(PORT_C, 5),        /* RMII_RXD1     */
        GPIO_PIN(PORT_A, 7),        /* RMII_CRS_DV   */
        GPIO_PIN(PORT_C, 1),        /* ETH_MDC       */
        GPIO_PIN(PORT_A, 2),        /* ETH_MDIO      */
        GPIO_PIN(PORT_A, 1),        /* RMII_REF_CLK  */
    }
};
/** @} */

#ifdef __cplusplus
}
#endif

/** @} */

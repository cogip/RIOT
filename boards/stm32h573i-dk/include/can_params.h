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
 * @brief       FDCAN configuration for the on-board TJA1051 transceiver
 *
 * @author      Gilles DOFFE <g.doffe@gmail.com>
 * @}
 */

#include "can/device.h"
#include "periph/can.h"

#ifdef __cplusplus
extern "C" {
#endif

/** CAN device configuration, on-board TJA1051 on FDCAN2 PB5 (RX) / PB6 (TX), see UM3140 */
static const can_conf_t candev_conf[] = {
    {
        .can = FDCAN2,
        .rcc_mask = RCC_APB1HENR_FDCANEN,
        .rx_pin = GPIO_PIN(PORT_B, 5),
        .tx_pin = GPIO_PIN(PORT_B, 6),
        .af = GPIO_AF9,
        .it0_irqn = FDCAN2_IT0_IRQn,
        .it1_irqn = FDCAN2_IT1_IRQn,
        .en_deep_sleep_wake_up = true,
        .ttcm = 0,
        .abom = 1,
        .awum = 1,
        .nart = 0,
        .rflm = 0,
        .txfp = 0,
    },
};

/** CAN device parameters */
static const candev_params_t candev_params[] = {
    {
        .name = "can_stm32_0",
    },
};

#ifdef __cplusplus
}
#endif

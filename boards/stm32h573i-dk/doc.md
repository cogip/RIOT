@defgroup    boards_stm32h573i-dk STM32H573I-DK Discovery Kit
@ingroup     boards
@brief       Support for the STM32H573I-DK Discovery Kit

## Overview

The STM32H573I-DK is a Discovery Kit built around the STM32H573II (Cortex-M33,
250 MHz, 2 MB Flash, 640 KB RAM). It embeds an ST-LINK V3E debugger with a
Virtual COM Port, an Ethernet PHY, a CAN FD transceiver, USB Type-C, user LEDs
and a user button.

## Currently supported in RIOT

- UART (USART1 on PA9/PA10, wired to the ST-LINK VCP)
- GPIO, user LEDs and button
- Timer (TIM2)
- CAN FD (FDCAN2 on PB5/PB6, wired to the on-board transceiver)
- Ethernet (RMII, on-board LAN8742A PHY)

## Flashing the board

The Discovery Kit ships with an on-board ST-LINK V3E. With OpenOCD installed,
build and flash the default example with:

```
BOARD=stm32h573i-dk make -C examples/basic/hello-world flash term
```

The default programmer is `openocd`.

## References

- ST product page: https://www.st.com/en/evaluation-tools/stm32h573i-dk.html
- User manual (UM3140)
- STM32H5 reference manual (RM0481)

/*
 * SPDX-FileCopyrightText: 2026 COGIP Robotics association
 * SPDX-License-Identifier: LGPL-2.1-only
 */

/**
 * @ingroup     cpu_stm32
 * @{
 *
 * @file
 * @brief       Low-level ETH driver implementation for the Synopsys
 *              DesignWare MAC v5 found on STM32H5
 *
 * @author      Gilles DOFFE <g.doffe@gmail.com>
 *
 * @}
 */

#include <assert.h>
#include <errno.h>
#include <string.h>

#include "iolist.h"
#include "macros/utils.h"
#include "mii.h"
#include "net/ethernet.h"
#include "net/eui_provider.h"
#include "net/netdev/eth.h"
#include "periph/gpio.h"
#include "periph_conf.h"
#include "time_units.h"
#include "ztimer.h"

#define ENABLE_DEBUG    0
#include "debug.h"

/* Like the RX buffer size, 16 bytes covers every DMA bus width */
#define ETH_DMA_BUF __attribute__((aligned(16)))

#define STM32_ETH_LINK_UP_TIMEOUT_MS    (1UL * MS_PER_SEC)

/* Set the MDIO clock divider according to HCLK */
#if CLOCK_AHB < 20000000U
#error This peripheral requires a HCLK of at least 20MHz
#elif CLOCK_AHB < 35000000U
#define CLOCK_RANGE ETH_MACMDIOAR_CR_DIV16
#elif CLOCK_AHB < 60000000U
#define CLOCK_RANGE ETH_MACMDIOAR_CR_DIV26
#elif CLOCK_AHB < 100000000U
#define CLOCK_RANGE ETH_MACMDIOAR_CR_DIV42
#elif CLOCK_AHB < 150000000U
#define CLOCK_RANGE ETH_MACMDIOAR_CR_DIV62
#else
#define CLOCK_RANGE ETH_MACMDIOAR_CR_DIV102
#endif

/* Bitmask to extract link state */
#define LINK_STATE                  (0x01)
/* Bitmask to extract notification state */
#define LINK_STATE_NOTIFIED         (0x02)
#define LINK_STATE_DOWN             (0x00)
#define LINK_STATE_UP               (0x01)
#define LINK_STATE_NOTIFIED_DOWN    (LINK_STATE_NOTIFIED | LINK_STATE_DOWN)
#define LINK_STATE_NOTIFIED_UP      (LINK_STATE_NOTIFIED | LINK_STATE_UP)

#ifndef ETH_RX_DESCRIPTOR_COUNT
#define ETH_RX_DESCRIPTOR_COUNT     (7U)
#endif
#ifndef ETH_TX_DESCRIPTOR_COUNT
#define ETH_TX_DESCRIPTOR_COUNT     (8U)
#endif
#ifndef ETH_RX_BUFFER_SIZE
#define ETH_RX_BUFFER_SIZE          (256U)
#endif

#if (ETH_RX_BUFFER_SIZE % 16) != 0
#warning "ETH_RX_BUFFER_SIZE is not a multiple of 16"
#endif

/* The DMA stops on the tail descriptor, so one descriptor always stays empty */
#if (ETH_RX_DESCRIPTOR_COUNT - 1U) * ETH_RX_BUFFER_SIZE < 1524U
#warning "Total RX buffers lower than the maximum frame size, you won't receive huge frames!"
#endif

#if ETH_TX_DESCRIPTOR_COUNT < 2
#error "The DMA needs at least two TX descriptors to tell the ring tail apart"
#endif

ETH_DMA_BUF
static eth_v5_dma_desc_t rx_desc[ETH_RX_DESCRIPTOR_COUNT];

ETH_DMA_BUF
static eth_v5_dma_desc_t tx_desc[ETH_TX_DESCRIPTOR_COUNT];

ETH_DMA_BUF
static uint8_t rx_buffer[ETH_RX_DESCRIPTOR_COUNT][ETH_RX_BUFFER_SIZE];

static unsigned rx_idx;
static unsigned tx_idx;
/* The DMA overwrites the descriptors on write-back, keep the frame length aside */
static size_t tx_len;

netdev_t *stm32_eth_netdev;

static ztimer_t _link_status_timer;
static uint8_t _link_state = LINK_STATE_DOWN;

/**
 * @brief   Read or write a MII register
 *
 * @param[in]   reg     MII register to access
 * @param[in]   value   Value to write (ignored when @p write is `false`)
 * @param[in]   write   Whether to write (`true`) or read (`false`) to/from the
 *                      register
 *
 * @return  The value of the MII register accessed. (This should be equal to
 *          @p value, if @p write was `true`.)
 */
static uint16_t _mii_reg_transfer(unsigned reg, uint16_t value, bool write)
{
    while (ETH->MACMDIOAR & ETH_MACMDIOAR_MB) {}

    if (write) {
        ETH->MACMDIODR = value;
    }

    uint32_t tmp = ETH->MACMDIOAR
                 & ~(ETH_MACMDIOAR_PA | ETH_MACMDIOAR_RDA | ETH_MACMDIOAR_MOC);
    tmp |= ((uint32_t)eth_config.phy_addr << ETH_MACMDIOAR_PA_Pos)
         & ETH_MACMDIOAR_PA;
    tmp |= ((uint32_t)reg << ETH_MACMDIOAR_RDA_Pos) & ETH_MACMDIOAR_RDA;
    tmp |= write ? ETH_MACMDIOAR_MOC_WR : ETH_MACMDIOAR_MOC_RD;
    tmp |= ETH_MACMDIOAR_MB;
    ETH->MACMDIOAR = tmp;

    while (ETH->MACMDIOAR & ETH_MACMDIOAR_MB) {}
    return (uint16_t)ETH->MACMDIODR;
}

static inline int16_t _mii_reg_read(uint8_t reg)
{
    return _mii_reg_transfer(reg, 0, false);
}

static inline void _mii_reg_write(uint8_t reg, uint16_t value)
{
    _mii_reg_transfer(reg, value, true);
}

static inline bool _get_link_status(void)
{
    return (_mii_reg_read(MII_BMSR) & MII_BMSR_LINK);
}

static void _rx_desc_init(unsigned i)
{
    rx_desc[i].des0 = (uint32_t)(uintptr_t)&rx_buffer[i][0];
    rx_desc[i].des1 = 0;
    rx_desc[i].des2 = 0;
    __DMB();
    rx_desc[i].des3 = RX_DESC_RD_OWN | RX_DESC_RD_BUF1V | RX_DESC_RD_IOC;
    __DSB();
}

static void _init_dma_descriptors(void)
{
    memset(tx_desc, 0, sizeof(tx_desc));
    memset(rx_desc, 0, sizeof(rx_desc));

    for (unsigned i = 0; i < ETH_RX_DESCRIPTOR_COUNT; i++) {
        _rx_desc_init(i);
    }

    ETH->DMACTDRLR = ETH_TX_DESCRIPTOR_COUNT - 1U;
    ETH->DMACTDLAR = (uint32_t)(uintptr_t)tx_desc;
    ETH->DMACTDTPR = (uint32_t)(uintptr_t)tx_desc;
    tx_idx = 0;

    ETH->DMACRDRLR = ETH_RX_DESCRIPTOR_COUNT - 1U;
    ETH->DMACRDLAR = (uint32_t)(uintptr_t)rx_desc;
    ETH->DMACRDTPR =
        (uint32_t)(uintptr_t)&rx_desc[ETH_RX_DESCRIPTOR_COUNT - 1U];
    rx_idx = 0;
}

static void stm32_eth_get_addr(char *out)
{
    unsigned t;

    t = ETH->MACA0HR;
    out[5] = (t >> 8);
    out[4] = (t & 0xff);

    t = ETH->MACA0LR;
    out[3] = (t >> 24);
    out[2] = (t >> 16);
    out[1] = (t >> 8);
    out[0] = (t & 0xff);
}

/** Set the mac address. The peripheral supports up to 4 MACs but only one is
 * implemented */
static void stm32_eth_set_addr(const uint8_t *addr)
{
    ETH->MACA0HR &= 0xffff0000;
    ETH->MACA0HR |= (addr[5] << 8) | addr[4];
    ETH->MACA0LR = (addr[3] << 24) | (addr[2] << 16) | (addr[1] << 8) | addr[0];
}

static void _timer_cb(void *arg)
{
    netdev_t *dev = arg;
    uint8_t state = LINK_STATE_DOWN;
    if (_get_link_status()) {
        state = LINK_STATE_UP;
    }

    if ((_link_state & LINK_STATE) != state) {
        /* link state changed, notify upper layer */
        _link_state = state;
        dev->event_callback(dev, NETDEV_EVENT_ISR);
    }

    ztimer_set(ZTIMER_MSEC, &_link_status_timer, STM32_ETH_LINK_UP_TIMEOUT_MS);
}

static bool _phy_can_negotiate(void)
{
    return (_mii_reg_read(MII_BMSR) & MII_BMSR_HAS_AN);
}

static void _complete_auto_negotiation(void)
{
    /* first, wait until auto-negotiation really has completed */
    uint16_t bmsr;

    do {
        bmsr = _mii_reg_read(MII_BMSR);
        if (!(bmsr & MII_BMSR_LINK)) {
            /* disconnected during auto-negotiation */
            return;
        }
    } while (!(bmsr & MII_BMSR_AN_DONE));
    DEBUG("[stm32_eth] PHY auto-negotiation completed, PHY link up\n");
    /* Get current MACCR state without speed config */
    uint32_t maccr = ETH->MACCR & ~(ETH_MACCR_FES | ETH_MACCR_DM);
    /* stupidly, there is seemingly no way to get current connection speed
     * and duplex mode. But we can deduce it from our advertised capabilities
     * and the link partner abilities */
    uint16_t adv = _mii_reg_read(MII_ADVERTISE);
    uint16_t lpa = _mii_reg_read(MII_LPA);

    if ((adv & MII_ADVERTISE_100) && (lpa & MII_LPA_100)) {
        /* 100 Mbps */
        maccr |= ETH_MACCR_FES;
        if ((adv & MII_ADVERTISE_100_F) && (lpa & MII_LPA_100_F)) {
            /* full duplex */
            maccr |= ETH_MACCR_DM;
        }
    }
    else if ((adv & MII_ADVERTISE_10_F) && (lpa & MII_LPA_10_F)) {
        /* full duplex */
        maccr |= ETH_MACCR_DM;
    }
    DEBUG("[stm32_eth] %s Mbps %s duplex\n",
          (maccr & ETH_MACCR_FES) ? "100" : "10",
          (maccr & ETH_MACCR_DM) ? "full" : "half");
    ETH->MACCR = maccr;
}

static void _setup_phy(void)
{
    DEBUG("[stm32_eth] Reset PHY\n");
    /* reset PHY */
    _mii_reg_write(MII_BMCR, MII_BMCR_RESET);
    /* wait till PHY reset is completed */
    while (MII_BMCR_RESET & _mii_reg_read(MII_BMCR)) {}

    /* check if auto-negotiation is enabled and supported */
    if (IS_USED(MODULE_STM32_ETH_AUTO) && _phy_can_negotiate()) {
        _mii_reg_write(MII_BMCR, MII_BMCR_AN_ENABLE);
        DEBUG("[stm32_eth] Enabled auto-negotiation\n");
        /* We'll continue link setup once auto-negotiation is done */
        return;
    }

    /* Get current MACCR state without speed config */
    uint32_t maccr = ETH->MACCR & ~(ETH_MACCR_FES | ETH_MACCR_DM);
    DEBUG("[stm32_eth] No PHY auto-negotiation disabled or unsupported\n");
    /* disable auto-negotiation and force manually configured speed to be
     * used */
    _mii_reg_write(MII_BMCR, eth_config.speed);
    /* configure MACCR to match PHY speed */
    if (eth_config.speed & MII_BMCR_FULL_DPLX) {
        maccr |= ETH_MACCR_DM;
    }
    if (eth_config.speed & MII_BMCR_SPEED_100) {
        maccr |= ETH_MACCR_FES;
    }
    DEBUG("[stm32_eth] %s Mbps %s duplex\n",
          (maccr & ETH_MACCR_FES) ? "100" : "10",
          (maccr & ETH_MACCR_DM) ? "full" : "half");
    /* Apply new duplex & speed configuration in MAC */
    ETH->MACCR = maccr;
}

static int stm32_eth_init(netdev_t *netdev)
{
    /* PHY interface selection, must be done before the MAC is enabled */
    periph_clk_en(APB3, RCC_APB3ENR_SBSEN);
    SBS->PMCR &= ~SBS_PMCR_ETH_SEL_PHY;
    if (eth_config.mode == RMII) {
        SBS->PMCR |= SBS_PMCR_ETH_SEL_PHY_2;
    }
    (void)SBS->PMCR;

    /* initialize GPIO */
    for (int i = 0; i < (int)eth_config.mode; i++) {
        gpio_init(eth_config.pins[i], GPIO_OUT);
        gpio_init_af(eth_config.pins[i], GPIO_AF11);
    }

    /* enable all clocks */
    RCC->AHB1ENR |= RCC_AHB1ENR_ETHEN
                  | RCC_AHB1ENR_ETHTXEN
                  | RCC_AHB1ENR_ETHRXEN;
    /* reset the peripheral */
    RCC->AHB1RSTR |= RCC_AHB1RSTR_ETHRST;
    RCC->AHB1RSTR &= ~RCC_AHB1RSTR_ETHRST;

    /* software reset */
    ETH->DMAMR |= ETH_DMAMR_SWR;
    while (ETH->DMAMR & ETH_DMAMR_SWR) {}

    /* set the clock divider */
    while (ETH->MACMDIOAR & ETH_MACMDIOAR_MB) {}
    ETH->MACMDIOAR = CLOCK_RANGE;

    /* Speed and duplex are set by _setup_phy(), TE/RE once the DMA is set up */
    ETH->MACCR = ETH_MACCR_IPC | ETH_MACCR_ACS | ETH_MACCR_CST;
    /* pass all multicast address matches */
    ETH->MACPFR = ETH_MACPFR_PM;
    ETH->MACTFCR = 0;
    ETH->MACRFCR = 0;
    /* store forward, keep the reset TX queue size (TQS) and enable (TXQEN) */
    ETH->MTLTQOMR |= ETH_MTLTQOMR_TSF;
    ETH->MTLRQOMR = ETH_MTLRQOMR_RSF;

    /* configure DMA */
    ETH->DMASBMR = ETH_DMASBMR_AAL | ETH_DMASBMR_FB;
    ETH->DMAMR   = 0;

    ETH->DMACCR  = 0;
    ETH->DMACTCR = ETH_DMACTCR_TPBL_32PBL;
    ETH->DMACRCR = ETH_DMACRCR_RPBL_32PBL
                 | ((ETH_RX_BUFFER_SIZE << 1) & ETH_DMACRCR_RBSZ);

    /* Mask MMC counter interrupts, they would fire on every wrap-around */
    ETH->MMCRIMR = ETH_MMCRIMR_RXLPITRCIM | ETH_MMCRIMR_RXLPIUSCIM
                 | ETH_MMCRIMR_RXUCGPIM   | ETH_MMCRIMR_RXALGNERPIM
                 | ETH_MMCRIMR_RXCRCERPIM;
    ETH->MMCTIMR = ETH_MMCTIMR_TXLPITRCIM | ETH_MMCTIMR_TXLPIUSCIM
                 | ETH_MMCTIMR_TXGPKTIM   | ETH_MMCTIMR_TXMCOLGPIM
                 | ETH_MMCTIMR_TXSCOLGPIM;

    _init_dma_descriptors();

    eui48_t hwaddr;
    netdev_eui48_get(netdev, &hwaddr);
    stm32_eth_set_addr(hwaddr.uint8);

    ETH->DMACTCR |= ETH_DMACTCR_ST;
    ETH->DMACRCR |= ETH_DMACRCR_SR;
    ETH->DMACSR   = ETH_DMACSR_TPS | ETH_DMACSR_RPS;
    ETH->MTLTQOMR |= ETH_MTLTQOMR_FTQ;
    /* enable transmitter and receiver */
    ETH->MACCR   |= ETH_MACCR_TE | ETH_MACCR_RE;
    ETH->DMACIER  = ETH_DMACIER_NIE | ETH_DMACIER_RIE | ETH_DMACIER_TIE
                  | ETH_DMACIER_AIE | ETH_DMACIER_RBUE | ETH_DMACIER_FBEE;

    NVIC_EnableIRQ(ETH_IRQn);

    _setup_phy();

    if (IS_USED(MODULE_STM32_ETH_LINK_UP)) {
        _link_status_timer.callback = _timer_cb;
        _link_status_timer.arg = netdev;
        ztimer_set(ZTIMER_MSEC, &_link_status_timer, STM32_ETH_LINK_UP_TIMEOUT_MS);
    }
    else {
        /* signal link UP if no proper link detection is enabled */
        netdev->event_callback(netdev, NETDEV_EVENT_LINK_UP);
    }

    return 0;
}

static int stm32_eth_send(netdev_t *netdev, const struct iolist *iolist)
{
    netdev->event_callback(netdev, NETDEV_EVENT_TX_STARTED);

    size_t total = iolist_size(iolist);
    /* Input must not be bigger than maximum allowed frame length */
    if (total > ETHERNET_FRAME_LEN) {
        return -EMSGSIZE;
    }
    /* One descriptor stays free, the tail pointer must not catch up with the DMA */
    if (iolist_count(iolist) >= ETH_TX_DESCRIPTOR_COUNT) {
        return -ENOBUFS;
    }
    /* This API is not thread safe, check that no other thread is sending */
    if (tx_desc[tx_idx].des3 & TX_DESC_RD_OWN) {
        return -EBUSY;
    }

    tx_len = total;
    size_t sent = 0;
    for (; iolist; iolist = iolist->iol_next) {
        /* A zero-length buffer is not allowed by the DMA */
        if (!iolist->iol_len) {
            continue;
        }
        eth_v5_dma_desc_t *d = &tx_desc[tx_idx];
        d->des0 = (uint32_t)(uintptr_t)iolist->iol_base;
        d->des1 = 0;
        d->des2 = ((uint32_t)iolist->iol_len & TX_DESC_RD_B1L) | TX_DESC_RD_IOC;
        uint32_t des3 = ((uint32_t)total & TX_DESC_RD_FL) | TX_DESC_RD_OWN;
        if (!sent) {
            /* first chunk */
            des3 |= TX_DESC_RD_FD;
        }
        sent += iolist->iol_len;
        if (sent == total) {
            /* last chunk */
            des3 |= TX_DESC_RD_LD;
        }
        __DMB();
        d->des3 = des3;
        tx_idx = (tx_idx + 1U) % ETH_TX_DESCRIPTOR_COUNT;
    }
    __DSB();

    /* start TX */
    ETH->DMACTDTPR = (uint32_t)(uintptr_t)&tx_desc[tx_idx];
    return 0;
}

static int stm32_eth_confirm_send(netdev_t *netdev, void *info)
{
    (void)netdev;
    (void)info;
    /* Only the last descriptor gets the status, and it is released last */
    unsigned prev = (tx_idx + ETH_TX_DESCRIPTOR_COUNT - 1U)
                  % ETH_TX_DESCRIPTOR_COUNT;
    eth_v5_dma_desc_t *d = &tx_desc[prev];

    uint32_t des3 = d->des3;
    if (des3 & TX_DESC_WB_OWN) {
        return -EAGAIN;
    }
    if (des3 & TX_DESC_WB_ES) {
        if (des3 & TX_DESC_WB_EC) {
            DEBUG("[stm32_eth] collision in half duplex mode\n");
            return -EBUSY;
        }
        if (des3 & TX_DESC_WB_NC) {
            DEBUG("[stm32_eth] no carrier detected during TX\n");
            return -ENETDOWN;
        }
        DEBUG("[stm32_eth] TX error, des3=%lx\n", (unsigned long)des3);
        return -EIO;
    }
    return (int)tx_len;
}

/* Hand the current RX descriptor back to the DMA */
static void _rx_release(void)
{
    _rx_desc_init(rx_idx);
    ETH->DMACRDTPR = (uint32_t)(uintptr_t)&rx_desc[rx_idx];
    rx_idx = (rx_idx + 1U) % ETH_RX_DESCRIPTOR_COUNT;
}

/* Size of the next complete frame, which may span several descriptors */
static int get_rx_frame_size(void)
{
    unsigned i = rx_idx;

    for (unsigned n = 0; n < ETH_RX_DESCRIPTOR_COUNT - 1U; n++) {
        uint32_t des3 = rx_desc[i].des3;
        if (des3 & RX_DESC_WB_OWN) {
            return -EAGAIN;
        }
        if (des3 & RX_DESC_WB_CTXT) {
            DEBUG("[stm32_eth] Unexpected context descriptor during RX\n");
            return -EIO;
        }
        if (des3 & RX_DESC_WB_LD) {
            if (des3 & RX_DESC_WB_ES) {
                DEBUG("[stm32_eth] Error during RX\n");
                return -EIO;
            }
            return (int)(des3 & RX_DESC_WB_PL);
        }
        i = (i + 1U) % ETH_RX_DESCRIPTOR_COUNT;
    }

    /* The whole ring holds a frame without end, it can never complete */
    DEBUG("[stm32_eth] Overflow during RX\n");
    return -EOVERFLOW;
}

static void drop_frame_and_update_rx_curr(void)
{
    for (unsigned n = 0; n < ETH_RX_DESCRIPTOR_COUNT; n++) {
        uint32_t des3 = rx_desc[rx_idx].des3;
        if (des3 & RX_DESC_WB_OWN) {
            return;
        }
        /* hand over old descriptor to DMA */
        _rx_release();
        if (des3 & (RX_DESC_WB_LD | RX_DESC_WB_CTXT)) {
            /* reached either last DMA descriptor of frame or context descriptor ==> done */
            return;
        }
    }
}

static int stm32_eth_recv(netdev_t *netdev, void *_buf, size_t max_len,
                          void *info)
{
    (void)netdev;
    (void)info;
    uint8_t *buf = _buf;

    __DMB();
    /* Determine the size of received frame. The frame might span multiple
     * DMA buffers */
    int size = get_rx_frame_size();

    if (size < 0) {
        if (size != -EAGAIN) {
            DEBUG("[stm32_eth] Dropping frame due to error\n");
            drop_frame_and_update_rx_curr();
        }
        return size;
    }

    if (!buf) {
        if (max_len) {
            DEBUG("[stm32_eth] Dropping frame as requested by upper layer\n");
            drop_frame_and_update_rx_curr();
        }
        return size;
    }

    if (max_len < (size_t)size) {
        DEBUG("[stm32_eth] Buffer provided by upper layer is too small\n");
        drop_frame_and_update_rx_curr();
        return -ENOBUFS;
    }

    /* Fetch payload and hand DMA descriptors back to the DMA */
    size_t remain = size;
    while (1) {
        uint32_t des3 = rx_desc[rx_idx].des3;
        size_t chunk = MIN(remain, ETH_RX_BUFFER_SIZE);
        memcpy(buf, &rx_buffer[rx_idx][0], chunk);
        buf += chunk;
        remain -= chunk;
        _rx_release();
        if (des3 & RX_DESC_WB_LD) {
            /* LD bit set --> reached last DMA descriptor of this frame */
            break;
        }
    }

    return size;
}

static int stm32_eth_set(netdev_t *dev, netopt_t opt,
                         const void *value, size_t max_len)
{
    int res = -1;

    switch (opt) {
    case NETOPT_ADDRESS:
        assert(max_len >= ETHERNET_ADDR_LEN);
        stm32_eth_set_addr(value);
        res = ETHERNET_ADDR_LEN;
        break;
    default:
        res = netdev_eth_set(dev, opt, value, max_len);
        break;
    }

    return res;
}

static int stm32_eth_get(netdev_t *dev, netopt_t opt,
                         void *value, size_t max_len)
{
    int res = -1;

    switch (opt) {
    case NETOPT_ADDRESS:
        assert(max_len >= ETHERNET_ADDR_LEN);
        stm32_eth_get_addr(value);
        res = ETHERNET_ADDR_LEN;
        break;
    case NETOPT_LINK:
        assert(max_len == sizeof(netopt_enable_t));
        {
            netopt_enable_t tmp = _get_link_status();
            memcpy(value, &tmp, sizeof(tmp));
        }
        res = sizeof(netopt_enable_t);
        break;
    default:
        res = netdev_eth_get(dev, opt, value, max_len);
        break;
    }

    return res;
}

static void stm32_eth_isr(netdev_t *netdev)
{
    if (IS_USED(MODULE_STM32_ETH_LINK_UP)) {
        switch (_link_state) {
        case LINK_STATE_UP:
            DEBUG("[stm32_eth] Link UP\n");
            if (IS_USED(MODULE_STM32_ETH_AUTO)) {
                /* Complete auto-negotiation of the link */
                _complete_auto_negotiation();
            }
            netdev->event_callback(netdev, NETDEV_EVENT_LINK_UP);
            _link_state = LINK_STATE_NOTIFIED_UP;
            break;
        case LINK_STATE_DOWN:
            DEBUG("[stm32_eth] Link DOWN\n");
            netdev->event_callback(netdev, NETDEV_EVENT_LINK_DOWN);
            _link_state = LINK_STATE_NOTIFIED_DOWN;
            break;
        default:
            break;
        }
    }

    if (get_rx_frame_size() == -EAGAIN) {
        return;
    }
    netdev->event_callback(netdev, NETDEV_EVENT_RX_COMPLETE);
    /* Several frames may share one interrupt, check again on next pass */
    netdev_trigger_event_isr(netdev);
}

void isr_eth(void)
{
    uint32_t dmacsr = ETH->DMACSR;
    DEBUG("[stm32_eth] DMACSR = 0x%" PRIx32 "\n", dmacsr);

    if (dmacsr & ETH_DMACSR_RI) {
        ETH->DMACSR = ETH_DMACSR_RI | ETH_DMACSR_NIS;
        DEBUG("[stm32_eth] RX completed\n");
        if (stm32_eth_netdev) {
            netdev_trigger_event_isr(stm32_eth_netdev);
        }
    }
    if (dmacsr & ETH_DMACSR_TI) {
        ETH->DMACSR = ETH_DMACSR_TI | ETH_DMACSR_NIS;
        DEBUG("[stm32_eth] TX completed\n");
        if (stm32_eth_netdev) {
            stm32_eth_netdev->event_callback(stm32_eth_netdev,
                                             NETDEV_EVENT_TX_COMPLETE);
        }
    }
    /* RX ring ran dry and the DMA suspended, recv() will resume it */
    if (dmacsr & ETH_DMACSR_RBU) {
        ETH->DMACSR = ETH_DMACSR_RBU;
        if (stm32_eth_netdev) {
            netdev_trigger_event_isr(stm32_eth_netdev);
        }
    }
    if (dmacsr & ETH_DMACSR_AIS) {
        if (dmacsr & ETH_DMACSR_FBE) {
            DEBUG("[stm32_eth] Fatal bus error, DMA stopped, Ethernet down until reset\n");
        }
        ETH->DMACSR = ETH_DMACSR_AIS | ETH_DMACSR_FBE | ETH_DMACSR_RWT;
    }

    cortexm_isr_end();
}

static const netdev_driver_t netdev_driver_stm32h5eth = {
    .send = stm32_eth_send,
    .confirm_send = stm32_eth_confirm_send,
    .recv = stm32_eth_recv,
    .init = stm32_eth_init,
    .isr = stm32_eth_isr,
    .get = stm32_eth_get,
    .set = stm32_eth_set,
};

void stm32_eth_netdev_setup(netdev_t *netdev)
{
    stm32_eth_netdev = netdev;
    netdev->driver = &netdev_driver_stm32h5eth;
    netdev_register(netdev, NETDEV_STM32_ETH, 0);
}

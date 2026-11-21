#ifndef NIC_PORT_H
#define NIC_PORT_H
/*
 * Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only
 *
 * nic_port: the EXI access every network adapter driver uses, for any port or slot.
 *
 * GameCube places a network adapter can sit, as (EXI channel, device):
 *   Serial Port 1 (bottom bay: BBA, ETH2SP1-type W5500 boards)   ch 0 dev 2
 *   Serial Port 2 (DOL-001 only: ETH2GC Sidecar-type boards)       ch 2 dev 0
 *   Memory card slot A                                             ch 0 dev 0
 *   Memory card slot B (ETH2GC Lite-type boards)                   ch 1 dev 0
 *
 * Drivers: bba_mx98728 (official BBA and same-chip clones), nic_w5x00 (WIZnet W5500 / W6100 in MACRAW mode),
 * nic_enc28j60 (Microchip ENC28J60).  All are polling-only, never block longer than a bounded loop, need no OS,
 * libc or libogc, and plug into sdnet through struct sdnet_nic.
 *
 * All ops are synchronous; the caller (glue) holds the EXI channel lock around a whole driver call.  Data of an
 * immediate transfer is MSB aligned: the first byte on the wire is bits 31..24.  On a GameCube, an immediate
 * write of len bytes followed by an immediate read is how SPI chips are driven (the EXI bus is SPI mode 0).
 */
#include "../net/sdnet.h"

enum nic_place { NIC_SP1 = 0, NIC_SP2 = 1, NIC_SLOT_A = 2, NIC_SLOT_B = 3, NIC_PLACES = 4 };

/* EXI clock codes as the SDK / libogc use them (EXI_SPEED1MHZ .. EXI_SPEED32MHZ) */
enum nic_freq { NIC_1MHZ = 0, NIC_2MHZ = 1, NIC_4MHZ = 2, NIC_8MHZ = 3, NIC_16MHZ = 4, NIC_32MHZ = 5 };

struct nic_port_ops {
    int (*select)(void *ctx, int ch, int dev, int freq);       /* 0 ok, <0 refused (device absent / channel busy) */
    void (*deselect)(void *ctx, int ch);
    void (*imm_write)(void *ctx, int ch, sdnet_u32 data, int len);           /* len 1..4 */
    sdnet_u32 (*imm_read)(void *ctx, int ch, int len);                       /* len 1..4, result MSB aligned */
    /* DMA: buf 32-byte aligned, len a multiple of 32.  May be NULL: drivers then use immediate loops. */
    void (*dma_write)(void *ctx, int ch, const void *buf, sdnet_u32 len);
    void (*dma_read)(void *ctx, int ch, void *buf, sdnet_u32 len);
    void (*flush)(void *ctx, const void *buf, sdnet_u32 len);                /* before dma_write; may be NULL */
    void (*invalidate)(void *ctx, void *buf, sdnet_u32 len);                 /* around dma_read; may be NULL */
    void (*delay_us)(void *ctx, sdnet_u32 us);                               /* may be NULL (host tests) */
};

struct nic_port {
    const struct nic_port_ops *ops;
    void *ctx;
    sdnet_u8 ch, dev, freq;
};

/* (channel, device) of a place */
void nic_place_exi(enum nic_place p, sdnet_u8 *ch, sdnet_u8 *dev);
const char *nic_place_name(enum nic_place p);       /* "Serial Port 1", ... */

enum nic_kind { NIC_NONE = 0, NIC_BBA, NIC_W5500, NIC_W6100, NIC_W6300, NIC_ENC28J60 };
const char *nic_kind_name(enum nic_kind k);          /* "Broadband Adapter", "W5500", ... */

#endif

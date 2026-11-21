/*
 * Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only
 *
 * nic_scan: see nic_scan.h.  Also the place / kind tables of nic_port.h.
 */
#include "nic_scan.h"
#include "nic_w5x00.h"
#include "nic_enc28j60.h"

#define BBA_EXI_ID_VALUE 0x04020200u

void nic_place_exi(enum nic_place p, sdnet_u8 *ch, sdnet_u8 *dev)
{
    static const sdnet_u8 tab[NIC_PLACES][2] = { { 0, 2 }, { 2, 0 }, { 0, 0 }, { 1, 0 } };
    unsigned i = (unsigned)p < NIC_PLACES ? (unsigned)p : 0u;
    *ch = tab[i][0];
    *dev = tab[i][1];
}

const char *nic_place_name(enum nic_place p)
{
    switch (p) {
    case NIC_SP1: return "Serial Port 1";
    case NIC_SP2: return "Serial Port 2";
    case NIC_SLOT_A: return "Memory card slot A";
    case NIC_SLOT_B: return "Memory card slot B";
    default: return "?";
    }
}

const char *nic_kind_name(enum nic_kind k)
{
    switch (k) {
    case NIC_BBA: return "Broadband Adapter";
    case NIC_W5500: return "W5500";
    case NIC_W6100: return "W6100";
    case NIC_W6300: return "W6300";
    case NIC_ENC28J60: return "ENC28J60";
    default: return "none";
    }
}

int nic_kind_freq(int kind, int place)
{
    return (kind == NIC_ENC28J60 && place == NIC_SP1) ? NIC_16MHZ : NIC_32MHZ;
}

sdnet_u32 nic_exi_id(const struct nic_port_ops *ops, void *ctx, int ch, int dev)
{
    sdnet_u32 id;
    if (ops->select(ctx, ch, dev, NIC_1MHZ) != 0)
        return 0;
    ops->imm_write(ctx, ch, 0x00000000u, 2);
    id = ops->imm_read(ctx, ch, 4);
    ops->deselect(ctx, ch);
    return id;
}

/* A memory card answers its size in megabits (4 .. 128, a power of two) in the low half, the high half zero.
   Some cards set flag bits in the high byte; anything with the high half zero and a small non-zero low half is treated
   as a card and never probed further. */
static int looks_like_card(sdnet_u32 id)
{
    return id != 0u && (id & 0xFFFF0000u) == 0u && (id & 0xFFFFu) <= 0x0200u;
}

int nic_scan(const struct nic_port_ops *ops, void *ctx, struct nic_found out[NIC_PLACES])
{
    int p, n = 0;
    for (p = 0; p < NIC_PLACES; p++) {
        struct nic_port port;
        sdnet_u32 id;
        int k = NIC_NONE;
        out[p].seen = NIC_SEEN_EMPTY;
        out[p].kind = NIC_NONE;
        out[p].freq = NIC_32MHZ;
        nic_place_exi((enum nic_place)p, &port.ch, &port.dev);
        port.ops = ops;
        port.ctx = ctx;
        id = nic_exi_id(ops, ctx, port.ch, port.dev);
        out[p].exi_id = id;
        if (id == BBA_EXI_ID_VALUE) {                                  /* official BBA or a same-chip clone (or Swiss's emulated one) */
            out[p].seen = NIC_SEEN_ADAPTER;
            out[p].kind = NIC_BBA;
            n++;
            continue;
        }
        if (looks_like_card(id)) {
            /* a running ENC28J60 answers the ID read with four of its registers, which can look like a card's size code: its
               probe sends only read commands until the chip is identified, so it is safe on a real card too */
            port.freq = (sdnet_u8)nic_kind_freq(NIC_ENC28J60, p);
            if (enc28j60_probe(&port) == NIC_ENC28J60) {
                out[p].seen = NIC_SEEN_ADAPTER;
                out[p].kind = NIC_ENC28J60;
                out[p].freq = port.freq;
                n++;
            } else {
                out[p].seen = NIC_SEEN_CARD;
            }
            continue;
        }
        /* SPI chips do not implement the EXI ID protocol: they answer 0x00000000, 0xFFFFFFFF or noise.  Identify them by
           their version registers (reads first; see each driver's probe for what it writes). */
        port.freq = (sdnet_u8)nic_kind_freq(NIC_W5500, p);
        k = w5x00_probe(&port);
        if (k == NIC_NONE) {
            port.freq = (sdnet_u8)nic_kind_freq(NIC_ENC28J60, p);
            k = enc28j60_probe(&port);
        }
        if (k != NIC_NONE) {
            out[p].seen = NIC_SEEN_ADAPTER;
            out[p].kind = (sdnet_u8)k;
            out[p].freq = port.freq;
            n++;
        } else if (id != 0u && id != 0xFFFFFFFFu) {
            out[p].seen = NIC_SEEN_OTHER;
        }
    }
    return n;
}

int nic_pick(const struct nic_found found[NIC_PLACES])
{
    static const sdnet_u8 order[NIC_PLACES] = { NIC_SP1, NIC_SP2, NIC_SLOT_B, NIC_SLOT_A };
    int i;
    for (i = 0; i < NIC_PLACES; i++)
        if (found[order[i]].seen == NIC_SEEN_ADAPTER)
            return order[i];
    return -1;
}

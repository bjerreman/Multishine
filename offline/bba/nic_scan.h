#ifndef NIC_SCAN_H
#define NIC_SCAN_H
/*
 * Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only
 *
 * nic_scan: find every network adapter on a GameCube (or a Wii in GameCube mode) by looking at all four places
 * (nic_port.h).  Per place: the standard EXI ID read first (a BBA answers 0x04020200, a memory card a small size code),
 * then the WIZnet and ENC28J60 identification reads.  Reads only until a chip is identified; never touches a memory card.
 */
#include "nic_port.h"

/* what sits in a place */
enum nic_seen {
    NIC_SEEN_EMPTY = 0,         /* nothing answered (ID 0x00000000 or 0xFFFFFFFF and no chip identified) */
    NIC_SEEN_ADAPTER,           /* a network chip: kind says which */
    NIC_SEEN_CARD,              /* a memory card (or something that answers like one): left alone */
    NIC_SEEN_OTHER              /* some other device answered the ID read (SD adapter, etc.): left alone */
};

struct nic_found {
    sdnet_u8 seen;              /* enum nic_seen */
    sdnet_u8 kind;              /* enum nic_kind when seen == NIC_SEEN_ADAPTER */
    sdnet_u8 freq;              /* the EXI clock the probe found working (enum nic_freq); use it for the driver */
    sdnet_u32 exi_id;           /* raw answer to the EXI ID read (diagnostic) */
};

/* The EXI ID read at 1 MHz (command 0x0000, then 4 bytes), as the SDK's EXIGetID does.  0 when the select failed. */
sdnet_u32 nic_exi_id(const struct nic_port_ops *ops, void *ctx, int ch, int dev);

/* Scans all places into out[NIC_PLACES].  Returns the number of adapters found. */
int nic_scan(const struct nic_port_ops *ops, void *ctx, struct nic_found out[NIC_PLACES]);

/* The place to use: the first adapter in the order SP1, SP2, slot B, slot A (slot A last: it normally holds the memory card).
   -1 when none. */
int nic_pick(const struct nic_found found[NIC_PLACES]);

/* The EXI clock a chip kind starts at in a place, as Swiss ships it: BBA and WIZnet 32 MHz (the WIZnet probe falls back to
   16 MHz by itself); ENC28J60 16 MHz in Serial Port 1 and 32 MHz elsewhere (above the datasheet's 20 MHz, but what runs on
   these boards every day). */
int nic_kind_freq(int kind, int place);

#endif

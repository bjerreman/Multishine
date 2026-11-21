#ifndef NIC_ENC28J60_H
#define NIC_ENC28J60_H
/*
 * Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only
 * Register usage, EXI framing (dummy-byte rule, SRC at 1 MHz, everything else at 16 MHz), the buffer pointer
 * handling and the PHY ID values follow Extrems' drivers: Swiss cube/patches/bba/enc28j60.[ch] (GPL-2.0-or-later)
 * and libogc2 lwip/netif/enc28j60if.c (zlib); errata work-arounds follow the Microchip ENC28J60 datasheet
 * (DS39662) and silicon errata (DS80349).  No source text was copied; see nic_enc28j60.c.
 *
 * Polling driver for the Microchip ENC28J60 (10BASE-T, SPI) on a GameCube EXI port: ETH2GC boards in Serial
 * Port 2 (ch2 dev0) or a memory card slot (ch0/ch1 dev0), Serial Port 1 boards (ch0 dev2).  No interrupts, no OS,
 * no libc, no libogc; every loop is bounded.  All EXI access goes through struct nic_port (nic_port.h); the
 * caller holds the EXI channel around each call.
 *
 * EXI clock: the datasheet limit is 20 MHz SPI, but Swiss's menu, which runs on these
 * boards every day, uses 32 MHz everywhere except Serial Port 1 (16 MHz).  enc28j60_probe starts there
 * (enc28j60_place_freq), steps down to 16 and 8 MHz when the identification reads back wrong, and leaves the
 * working clock in p->freq; init uses port.freq and steps down the same way.  The reset command always goes out at
 * 1 MHz (Swiss, libogc2).  Errata: MAC/MII access below 8 MHz SPI is unreliable, so 8 MHz is the floor.
 *
 * Duplex: the ENC28J60 has no autonegotiation.  A switch port that autonegotiates sees no capability pages and
 * falls back to 10 Mb/s HALF duplex (parallel detection), so half duplex is the default (e->full_duplex = 0 before
 * init); set full_duplex = 1 only for a link partner forced to 10 full.  Half duplex brings the errata TX handling
 * (abort, late collision retry, stuck TXRTS reset), all done in enc28j60_send.
 */
#include "nic_port.h"

/* EXI framing of control register reads: the ENC28J60 shifts out one dummy byte before the data of some registers.
   The datasheet says MAC and MII registers only.  Extrems' drivers, the only ones proven on a GameCube, insert it
   for every register address 0x00-0x19 in any bank (and their EXI ID of a freshly reset chip, 0xFA050000 =
   ERDPTL ERDPTH EWRPTL EWRPTH, only comes out that way); that is the default here.  -DENC28J60_DUMMY_DATASHEET
   switches to the datasheet rule.  Real hardware decides (see the report in the commit). */

/* buffer layout (8 KB): RX ring at 0 (errata: the ring must start at 0000h), TX buffer for one frame at the top */
#define ENC28J60_RXST 0x0000u
#define ENC28J60_RXND 0x19FFu            /* odd: ERXRDPT = ERXND is an allowed (odd) value */
#define ENC28J60_TXST 0x1A00u            /* control byte + 1514 data + 7 status bytes end at 0x1FF1 */
#define ENC28J60_RXSIZE (ENC28J60_RXND - ENC28J60_RXST + 1u)

#define ENC28J60_FRAME_MAX 1518u         /* largest frame (no FCS) handed to the caller (1514 + VLAN tag) */
#define ENC28J60_DMA_BUF 1536u           /* bounce buffer: one frame rounded up to 32 */

/* tunables */
#ifndef ENC28J60_TX_POLLS
#define ENC28J60_TX_POLLS 64             /* ECON1 reads (each followed by a 10 us delay) waiting for the previous frame */
#endif
#ifndef ENC28J60_TX_STUCK_CALLS
#define ENC28J60_TX_STUCK_CALLS 3        /* sends refused as busy before a stuck TXRTS is reset (errata) */
#endif
#ifndef ENC28J60_TX_RETRIES
#define ENC28J60_TX_RETRIES 2            /* re-sends of a frame aborted by a late collision (errata) */
#endif
#ifndef ENC28J60_RX_SKIP_MAX
#define ENC28J60_RX_SKIP_MAX 8           /* dropped frames skipped inside one enc28j60_recv call */
#endif

/* return codes */
#define ENC28J60_OK 0
#define ENC28J60_PENDING 1               /* enc28j60_init_step: call again later */
#define ENC28J60_E_NODEV (-1)            /* PHY ID is not 0x0083 / 0x1400: not an ENC28J60 */
#define ENC28J60_E_RESET (-2)            /* ESTAT.CLKRDY did not come up within 100 ms (at every clock tried) */
#define ENC28J60_E_MII (-3)              /* MISTAT.BUSY stuck */
#define ENC28J60_E_BUSY (-4)             /* previous frame still on the wire: this one was not sent */
#define ENC28J60_E_PARAM (-5)
#define ENC28J60_E_SELECT (-6)           /* the port refused the EXI select */
#define ENC28J60_E_SPI (-7)              /* a pointer written during init did not read back (EXI framing wrong) */
#define ENC28J60_E_RING (-8)             /* enc28j60_recv: corrupt RX header, receiver reset and resynchronised */

struct enc28j60_stats {
    sdnet_u32 rx_frames, rx_dropped_big, rx_errors, rx_resync, rx_overflow;
    sdnet_u32 tx_frames, tx_aborts, tx_latecol, tx_retries, tx_busy, tx_resets;
    sdnet_u32 sel_fail;
};

/* register access state (also used by enc28j60_probe on the stack) */
struct enc28j60_io {
    const struct nic_port *p;
    sdnet_u8 bank, freq, fail;
};

struct enc28j60 {
    struct enc28j60_io io;
    struct nic_port port;                /* copy of the caller's port; io.p points here */
    sdnet_u8 mac[6];
    sdnet_u8 full_duplex;                /* caller sets before init; 0 = half duplex (default, see top) */
    sdnet_u8 rev;                        /* EREVID (B1 = 2, B4 = 4, B5 = 5, B7 = 6) */
    sdnet_u8 link;                       /* last enc28j60_link result */
    sdnet_u8 up;                         /* init finished */
    sdnet_u8 tx_pending, tx_tries, tx_stuck, erdpt_dirty;
    sdnet_u16 next;                      /* RX: next packet pointer (= ERDPT when !erdpt_dirty) */
    sdnet_u16 tx_len;                    /* data length of the frame in the TX buffer */
    sdnet_u16 phid1, phid2;              /* read during init */
    sdnet_u8 ip_phase;                   /* non-blocking init state */
    sdnet_u32 ip_wake, ip_t0;
    struct enc28j60_stats st;
    sdnet_u8 dmabuf[ENC28J60_DMA_BUF] __attribute__((aligned(32)));   /* keep the struct 32-byte aligned */
};

/* Identify an ENC28J60 at p->ch / p->dev.  Returns NIC_ENC28J60 (p->freq = working clock) or NIC_NONE.
   Bounded (at most about 30 EXI transfers over the three clocks).
   Order: EXI ID read at 1 MHz (an ENC28J60 answers registers 0..3 of its current bank, 0xFA050000 right after a
   reset; 0xFFFFFFFF or a BBA ID ends the probe); reads of ESTAT, ECON2, EIR, ECON1 (common registers, read-only commands
   0x1C-0x1F that no memory card, SD card or WIZnet frame acts on); only when those look like an ENC28J60
   (CLKRDY set, unimplemented bits clear) does it WRITE: BFS ECON1 BSEL=3, read EREVID (plausible: 1..31), and
   BFC ECON1 back to the bank it found (bytes 0x9F 0x03 and 0xBF 0x0n).  Never a reset, never a buffer write.
   These register checks run at enc28j60_place_freq (the incoming p->freq is ignored), then 16, then 8 MHz until
   one passes.  libogc2's EXI layer only names the reset ID 0xFA050000 (EXI_GetType); it has no separate
   ENC28J60 ID read, so this probe does not depend on that ID. */
int enc28j60_probe(struct nic_port *p);

/* Swiss's clock for a place: NIC_16MHZ in Serial Port 1 (ch0 dev2), NIC_32MHZ elsewhere */
int enc28j60_place_freq(int ch, int dev);

/* Soft reset (SRC), 1 ms + ESTAT.CLKRDY wait (errata: CLKRDY is not cleared by SRC, so the wait is a fixed time
   first), PHY ID check, buffer layout, filters (unicast to mac + broadcast, CRC checked), MAC / PHY set-up for
   the duplex chosen in e->full_duplex, RX enabled.  mac must not be NULL (the ENC28J60 has no factory address;
   libogc2 derives one from the console ECID with OUI 00:09:BF).  Blocking: spins about 2 ms in ops->delay_us
   (up to about 0.3 s when nothing answers: each clock step waits out the 100 ms CLKRDY limit).
   Returns ENC28J60_OK or an ENC28J60_E_*. */
int enc28j60_init(struct enc28j60 *e, const struct nic_port *p, const sdnet_u8 *mac);

/* Non-blocking variant: begin does no I/O; step(now_ms) does at most about 0.3 ms of EXI work per call and returns
   ENC28J60_PENDING until done (the reset wait spans at least one millisecond tick of now_ms). */
int enc28j60_init_begin(struct enc28j60 *e, const struct nic_port *p, const sdnet_u8 *mac);
int enc28j60_init_step(struct enc28j60 *e, sdnet_u32 now_ms);

/* PHSTAT2.LSTAT through the MII: 1 link up, 0 down, <0 error.  About 10 EXI transfers and 11 us of MII wait. */
int enc28j60_alive(struct enc28j60 *e);           /* 1 reception still enabled, 0 the chip was reset: bring it up again */
int enc28j60_link(struct enc28j60 *e);

/* frame without FCS, len 14..1514 (the chip pads to 60 and appends the CRC).  Does not wait for the frame to leave;
   the next send (or enc28j60_tx_done) collects its status.  0 or ENC28J60_E_*. */
int enc28j60_send(struct enc28j60 *e, const sdnet_u8 *frame, sdnet_u16 len);

/* collect the status of the last frame (abort / late collision retry); 0 done, ENC28J60_E_BUSY still sending */
int enc28j60_tx_done(struct enc28j60 *e);

/* next received frame (no FCS): length > 0, 0 when none, ENC28J60_E_RING after a resync, ENC28J60_E_SELECT.
   Never writes more than max bytes; frames longer than max are dropped (counted in st.rx_dropped_big). */
int enc28j60_recv(struct enc28j60 *e, sdnet_u8 *buf, sdnet_u16 max);

void enc28j60_make_nic(struct enc28j60 *e, struct sdnet_nic *nic);

#endif

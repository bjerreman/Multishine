#ifndef NIC_W5X00_H
#define NIC_W5X00_H
/*
 * Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only
 * (attribution for the register usage and bring-up order: see the top of nic_w5x00.c)
 *
 * nic_w5x00: polling driver for WIZnet W5500 and W6100 Ethernet chips in MACRAW mode (socket 0 gets the whole
 * 16 KB RX / 16 KB TX buffer), for third-party GameCube adapters in Serial Port 1, Serial Port 2 or a memory card
 * slot (LaserBear ETH2SP1, ETH2GC boards, W6100 boards).  No interrupts, no OS, no libc, no libogc: every access
 * goes through struct nic_port (nic_port.h), every wait is bounded, nothing ever blocks longer than about 1 ms
 * except the blocking w5x00_init wrapper.  Plugs into sdnet via w5x00_make_nic.
 *
 * Wire format (both chips, SPI mode 0, chip select = EXI select): 16-bit offset address (MSB first), one control
 * byte = BSB[4:0] << 3 | RWB << 2 | OM[1:0], then data.  BSB 0 common registers, 1 socket 0 registers,
 * 2 socket 0 TX buffer, 3 socket 0 RX buffer.  OM 0 = variable length (as long as the chip stays selected),
 * 1/2/3 = fixed 1/2/4 bytes.  Buffer offsets wrap inside the socket buffer on the chip side.
 * Each MACRAW frame in the RX buffer is a 2-byte big-endian length (that includes the 2 bytes) + the frame
 * without FCS.
 */
#include "nic_port.h"

#ifndef W5X00_DMA_BUF                 /* DMA bounce buffer bytes; 0 = immediate transfers only (saves the space) */
#define W5X00_DMA_BUF 1536
#endif
#define W5X00_FRAME_MAX 1518          /* longest frame (no FCS) the chip may hand us (1514 + a VLAN tag) */

#ifndef W5X00_RX_BAD_RUN              /* impossible RX sizes in a row before the read pointer is realigned to the chip's write pointer */
#define W5X00_RX_BAD_RUN 3
#endif

struct w5x00_stats {
    sdnet_u32 rx_frames, rx_dropped_big;   /* delivered; well-formed but longer than the caller's buffer (skipped) */
    sdnet_u32 rx_resync;                   /* corrupt length header: everything the chip held was skipped */
    sdnet_u32 tx_frames, tx_busy;          /* sent; refused because the previous SEND had not finished */
    sdnet_u32 tx_forced;                   /* a SEND that never reported SENDOK was given up on */
    sdnet_u32 cmd_timeouts;                /* Sn_CR did not return to 0 within W5X00_CMD_TRIES reads */
    sdnet_u32 speed_drops;                 /* EXI clock lowered because the ID registers read back wrong */
    sdnet_u32 rx_bad_rsr, rx_realign;      /* impossible RX size readings; read pointer realigned to the chip's write pointer after W5X00_RX_BAD_RUN of them */
};

struct w5x00 {
    struct nic_port port;         /* copy of the caller's port (ch, dev, freq may be lowered by probe/init) */
    sdnet_u8 kind;                /* NIC_W5500 / NIC_W6100 */
    sdnet_u8 mac[6];
    sdnet_u8 link;                /* last w5x00_link result */
    sdnet_u8 rx_bad_run;          /* impossible RX size readings in a row */
    sdnet_u8 tx_pending;          /* a SEND was issued and SENDOK not yet seen */
    sdnet_u8 tx_refused;          /* consecutive sends refused while tx_pending */
    sdnet_u16 tx_wr, rx_rd;       /* software copies of Sn_TX_WR / Sn_RX_RD */
    sdnet_u32 mac_seed;           /* caller may set before init: stable per-console value for the default MAC (see w5x00_init) */
    struct w5x00_stats st;
    /* non-blocking bring-up */
    sdnet_u8 ip_phase, ip_have_mac;
    sdnet_u32 ip_wake, ip_t0;
#if W5X00_DMA_BUF > 0
    sdnet_u8 dmabuf[W5X00_DMA_BUF] __attribute__((aligned(32)));   /* the struct must be 32-byte aligned */
#endif
};

#define W5X00_OK 0
#define W5X00_PENDING 1           /* w5x00_init_step: call again later */
#define W5X00_E_NODEV (-1)        /* no W5500 / W6100 answers on this port */
#define W5X00_E_RESET (-2)        /* soft reset did not finish within W5X00_RESET_TIMEOUT_MS */
#define W5X00_E_OPEN (-3)         /* socket 0 did not enter MACRAW */
#define W5X00_E_PARAM (-4)
#define W5X00_E_TXBUSY (-5)       /* previous frame still being sent: retry next poll */
#define W5X00_E_SELECT (-6)       /* the port refused the select */

#ifndef W5X00_RESET_TIMEOUT_MS
#define W5X00_RESET_TIMEOUT_MS 100
#endif

/* Identifies the chip on port p: NIC_W5500, NIC_W6100 or NIC_NONE.  Reads only: the EXI ID (as EXI_GetID does it,
   at 1 MHz), then the version registers at p->freq.  If those read back wrong at 32 MHz it retries at 16 MHz and
   leaves the working clock in p->freq.  Bounded (a few EXI transactions); safe where a BBA, a memory card or
   nothing sits (it stops after the ID read unless the ID has the W5x00 signature). */
int w5x00_probe(struct nic_port *p);

/* Blocking bring-up: soft reset (bounded wait), MAC, socket buffers, MAC filter (our unicast + broadcast, multicast
   blocked), socket 0 open in MACRAW.  kind: from w5x00_probe, or NIC_NONE to probe here.  mac NULL: a locally
   administered address 02:4D:53:xx:xx:xx with xx = 24-bit fold of w->mac_seed (caller sets it before the call,
   e.g. from the CPU ECID) and the port's (ch, dev).  Does not wait for link.  Needs p->ops->delay_us for real
   waits (it spins ~1 ms per step on its own clock). */
int w5x00_init(struct w5x00 *w, const struct nic_port *p, int kind, const sdnet_u8 *mac);

/* Non-blocking variant: begin does no I/O; step(now_ms) returns W5X00_PENDING while the reset settles, then
   W5X00_OK or an error.  Each step costs at most a few dozen short EXI transactions. */
int w5x00_init_begin(struct w5x00 *w, const struct nic_port *p, int kind, const sdnet_u8 *mac);
int w5x00_init_step(struct w5x00 *w, sdnet_u32 now_ms);

int w5x00_alive(struct w5x00 *w);                 /* 1 socket 0 still open (MACRAW), 0 the chip was reset or lost: bring it up again */
int w5x00_link(struct w5x00 *w);                  /* 1 up, 0 down (PHYCFGR.LNK / PHYSR.LNK) */
int w5x00_send(struct w5x00 *w, const sdnet_u8 *frame, sdnet_u16 len);   /* 0 ok, <0 W5X00_E_* */
int w5x00_recv(struct w5x00 *w, sdnet_u8 *buf, sdnet_u16 max);           /* length, 0 empty */
void w5x00_make_nic(struct w5x00 *w, struct sdnet_nic *nic);

#endif

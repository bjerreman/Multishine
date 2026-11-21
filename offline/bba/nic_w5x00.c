/*
 * Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only
 *
 * ATTRIBUTION / PROVENANCE (not legal advice)
 * Project-written; no upstream source text was copied.  The register map, SPI framing (address, control byte,
 * OM 1/2 for single registers, variable length for buffers), the double read of 16-bit registers, the bring-up
 * order (EXI ID 0x03000000 check, W5500 soft reset via MR.RST + VERSIONR 0x04 / W6100 CIDR 0x6100 + VER 0x4661,
 * W6100 CHPLCKR/NETLCKR/PHYLCKR unlock-write-lock, PHYCR = autoneg + 10BASE-Te, socket 0 = 16 KB RX/TX and the
 * other sockets 0 KB, Sn_MR = MAC filter + MACRAW, OPEN, SR == 0x42), the 32 -> 16 MHz EXI fallback and the RX
 * walk (2-byte length header, Sn_RX_RD + RECV) follow:
 *   - libogc2 lwip/netif/w5500if.c and its W6x00 driver, Copyright (C) 2024-2026 Extrems' Corner.org, zlib licence
 *     (https://github.com/extremscorner/libogc2; altered/re-written here, the origin is Extrems' work);
 *   - Swiss cube/patches/bba/w5500.[ch] and its W6100 driver, Copyright (c) 2024-2026 Extrems, GPL-2.0-or-later
 *     (register names and values, EXI usage);
 *   - WIZnet W5500 / W6100 datasheets and ioLibrary_Driver (MIT) for register semantics (Sn_CR self-clearing,
 *     MMB / MMB6 multicast block in MACRAW, SENDOK, buffer offset wrap inside the socket buffer).
 * The polling structure, the bounded waits, the resync and drop rules and the ops abstraction are this project's.
 */
#include "nic_w5x00.h"

#ifndef W5X00_CMD_TRIES               /* Sn_CR reads while a command is being accepted (each a few us) */
#define W5X00_CMD_TRIES 64
#endif
#ifndef W5X00_TX_TRIES                /* SENDOK polls x 10 us: about 1 ms, a 1514 B frame at 10 Mb/s needs 1.2 ms */
#define W5X00_TX_TRIES 100
#endif
#ifndef W5X00_TX_GIVEUP               /* sends refused in a row before a missing SENDOK is given up on */
#define W5X00_TX_GIVEUP 8
#endif
#ifndef W5X00_RX_SKIP                 /* oversize frames skipped per w5x00_recv call */
#define W5X00_RX_SKIP 8
#endif
#define BUF_SIZE 16384u               /* socket 0 RX and TX buffer (16 KB each) */

/* blocks */
#define B_COMMON 0
#define B_S0 1
#define B_TX0 2
#define B_RX0 3

/* per-chip register offsets (common block: c_*, socket 0 block: s_*) */
struct regs {
    sdnet_u16 c_shar, c_simr, c_phy;
    sdnet_u16 s_mr, s_cr, s_ir, s_irclr, s_sr, s_imr, s_txsz, s_rxsz, s_tx_wr, s_rx_rsr, s_rx_rd, s_rx_wr;
    sdnet_u8 mr_open;
};
static const struct regs R5500 = { 0x0009, 0x0018, 0x002E,
    0x00, 0x01, 0x02, 0x02, 0x03, 0x2C, 0x1F, 0x1E, 0x24, 0x26, 0x28, 0x2A,
    0x80 | 0x20 | 0x04 };             /* MFEN | MMB | MACRAW */
static const struct regs R6100 = { 0x4120, 0x2114, 0x3000,
    0x0000, 0x0010, 0x0020, 0x0028, 0x0030, 0x0024, 0x0200, 0x0220, 0x020C, 0x0224, 0x0228, 0x022C,
    0x80 | 0x20 | 0x10 | 0x07 };      /* MF | MMB | MMB6 | MACRAW */

#define CR_OPEN 0x01
#define CR_SEND 0x20
#define CR_RECV 0x40
#define SR_MACRAW 0x42
#define IR_SENDOK 0x10

static const struct regs *regs(const struct w5x00 *w) { return w->kind == NIC_W6100 ? &R6100 : &R5500; }

static void delay(const struct nic_port *p, sdnet_u32 us)
{
    if (p->ops->delay_us)
        p->ops->delay_us(p->ctx, us);
}

/* ---- framing ---- */
static int frame_begin(const struct nic_port *p, int blk, sdnet_u16 addr, int wr, int om)
{
    if (p->ops->select(p->ctx, p->ch, p->dev, p->freq) != 0)
        return -1;
    p->ops->imm_write(p->ctx, p->ch, ((sdnet_u32)addr << 16) | ((sdnet_u32)((blk << 3) | (wr << 2) | om) << 8), 3);
    return 0;
}

static sdnet_u32 rd_n(const struct nic_port *p, int blk, sdnet_u16 addr, int n)   /* n 1 or 2, OM fixed */
{
    sdnet_u32 v;
    if (frame_begin(p, blk, addr, 0, n) != 0)
        return 0;
    v = p->ops->imm_read(p->ctx, p->ch, n) >> (32 - 8 * n);
    p->ops->deselect(p->ctx, p->ch);
    return v;
}

static void wr_n(const struct nic_port *p, int blk, sdnet_u16 addr, sdnet_u32 v, int n)
{
    if (frame_begin(p, blk, addr, 1, n) != 0)
        return;
    p->ops->imm_write(p->ctx, p->ch, v << (32 - 8 * n), n);
    p->ops->deselect(p->ctx, p->ch);
}

#define rd8(p, b, a) ((sdnet_u8)rd_n(p, b, a, 1))
#define wr8(p, b, a, v) wr_n(p, b, a, (sdnet_u32)(v), 1)
#define wr16(p, b, a, v) wr_n(p, b, a, (sdnet_u32)(v), 2)

/* 16-bit registers the chip updates on its own are read until two reads agree (bounded) */
static sdnet_u16 rd16(const struct nic_port *p, int blk, sdnet_u16 addr)
{
    sdnet_u32 a = rd_n(p, blk, addr, 2), b;
    int i;
    for (i = 0; i < 4; i++) {
        b = rd_n(p, blk, addr, 2);
        if (a == b)
            break;
        a = b;
    }
    return (sdnet_u16)a;
}

/* variable-length buffer transfers: DMA for the 32-byte multiple, immediate 4-byte pieces for the rest */
static void rd_buf(struct w5x00 *w, int blk, sdnet_u16 addr, sdnet_u8 *dst, sdnet_u32 n)
{
    const struct nic_port *p = &w->port;
    const struct nic_port_ops *o = p->ops;
    sdnet_u32 i = 0, c, v, j;

    if (frame_begin(p, blk, addr, 0, 0) != 0)
        return;
#if W5X00_DMA_BUF > 0
    if (o->dma_read && n >= 32) {
        i = n & ~31u;
        if (o->invalidate) o->invalidate(p->ctx, w->dmabuf, i);
        o->dma_read(p->ctx, p->ch, w->dmabuf, i);
        if (o->invalidate) o->invalidate(p->ctx, w->dmabuf, i);
        for (j = 0; j < i; j++)
            dst[j] = w->dmabuf[j];
    }
#endif
    for (; i < n; i += c) {
        c = n - i > 4 ? 4 : n - i;
        v = o->imm_read(p->ctx, p->ch, (int)c);
        for (j = 0; j < c; j++)
            dst[i + j] = (sdnet_u8)(v >> (24 - 8 * j));
    }
    o->deselect(p->ctx, p->ch);
}

static void wr_buf(struct w5x00 *w, int blk, sdnet_u16 addr, const sdnet_u8 *src, sdnet_u32 n)
{
    const struct nic_port *p = &w->port;
    const struct nic_port_ops *o = p->ops;
    sdnet_u32 i = 0, c, v, j;

    if (frame_begin(p, blk, addr, 1, 0) != 0)
        return;
#if W5X00_DMA_BUF > 0
    if (o->dma_write && n >= 32) {
        i = n & ~31u;
        for (j = 0; j < i; j++)
            w->dmabuf[j] = src[j];
        if (o->flush) o->flush(p->ctx, w->dmabuf, i);
        o->dma_write(p->ctx, p->ch, w->dmabuf, i);
    }
#endif
    for (; i < n; i += c) {
        c = n - i > 4 ? 4 : n - i;
        v = 0;
        for (j = 0; j < c; j++)
            v |= (sdnet_u32)src[i + j] << (24 - 8 * j);
        o->imm_write(p->ctx, p->ch, v, (int)c);
    }
    o->deselect(p->ctx, p->ch);
}

/* socket command: write Sn_CR, wait (bounded) until the chip has taken it */
static void cmd(struct w5x00 *w, sdnet_u8 c)
{
    const struct regs *r = regs(w);
    int i;
    wr8(&w->port, B_S0, r->s_cr, c);
    for (i = 0; i < W5X00_CMD_TRIES; i++)
        if (rd8(&w->port, B_S0, r->s_cr) == 0)
            return;
    w->st.cmd_timeouts++;
}

/* ---- identification ---- */
static int ident(const struct nic_port *p)
{
    if (rd8(p, B_COMMON, 0x0039) == 0x04)                       /* W5500 VERSIONR */
        return NIC_W5500;
    if (rd16(p, B_COMMON, 0x0000) == 0x6100 && rd16(p, B_COMMON, 0x0002) == 0x4661)   /* W6100 CIDR, VER */
        return NIC_W6100;
    return NIC_NONE;
}

int w5x00_probe(struct nic_port *p)
{
    sdnet_u32 id;
    int k;

    if (!p || !p->ops || !p->ops->select || !p->ops->deselect || !p->ops->imm_write || !p->ops->imm_read)
        return NIC_NONE;
    /* EXI ID the way EXI_GetID reads it (1 MHz, 2 zero bytes out, 4 bytes in).  libogc2 expects 0x03000000 from
       both chips: the first byte is what a WIZnet chip shifts out during the control phase.  A BBA (0x04020200),
       memory cards and an empty port (0x00000000 / 0xFFFFFFFF) stop here. */
    if (p->ops->select(p->ctx, p->ch, p->dev, NIC_1MHZ) != 0)
        return NIC_NONE;
    p->ops->imm_write(p->ctx, p->ch, 0, 2);
    id = p->ops->imm_read(p->ctx, p->ch, 4);
    p->ops->deselect(p->ctx, p->ch);
    if ((id >> 24) != 0x03)
        return NIC_NONE;
    for (;;) {
        k = ident(p);
        if (k != NIC_NONE || p->freq <= NIC_16MHZ)
            return k;
        p->freq--;                                              /* libogc2: retry one step slower, down to 16 MHz */
    }
}

/* ---- bring-up ---- */
enum { IP_ID = 0, IP_RESET, IP_CONFIG, IP_DONE };

int w5x00_init_begin(struct w5x00 *w, const struct nic_port *p, int kind, const sdnet_u8 *mac)
{
    sdnet_u8 *z = (sdnet_u8 *)&w->st;
    sdnet_u32 i, x;

    for (i = 0; i < sizeof w->st; i++)
        z[i] = 0;
    w->ip_phase = IP_ID;
    w->link = w->tx_pending = w->tx_refused = 0;
    w->tx_wr = w->rx_rd = 0;
    w->kind = (sdnet_u8)kind;
    if (!p || !p->ops || !p->ops->select || !p->ops->deselect || !p->ops->imm_write || !p->ops->imm_read)
        return W5X00_E_PARAM;
    if (kind != NIC_NONE && kind != NIC_W5500 && kind != NIC_W6100)
        return W5X00_E_PARAM;
    w->port = *p;
    w->ip_have_mac = mac ? 1 : 0;
    if (mac) {
        for (i = 0; i < 6; i++)
            w->mac[i] = mac[i];
    } else {
        /* locally administered, unicast: 02:4D:53 ("MS") + 24 bits of a mix of the caller's seed and the place */
        x = w->mac_seed ^ ((sdnet_u32)p->ch << 4 | p->dev) * 0x9E3779B1u;
        x ^= x >> 16; x *= 0x7FEB352Du; x ^= x >> 15;
        w->mac[0] = 0x02; w->mac[1] = 0x4D; w->mac[2] = 0x53;
        w->mac[3] = (sdnet_u8)(x >> 16); w->mac[4] = (sdnet_u8)(x >> 8); w->mac[5] = (sdnet_u8)x;
    }
    return W5X00_OK;
}

int w5x00_init_step(struct w5x00 *w, sdnet_u32 now_ms)
{
    const struct nic_port *p = &w->port;
    const struct regs *r;
    int k, n;
    sdnet_u8 f0;

    if (w->ip_phase == IP_RESET && (sdnet_s32)(now_ms - w->ip_wake) < 0)
        return W5X00_PENDING;

    switch (w->ip_phase) {
    case IP_ID:
        f0 = w->port.freq;
        k = w5x00_probe(&w->port);
        if (k == NIC_NONE || (w->kind != NIC_NONE && k != w->kind))
            return W5X00_E_NODEV;
        if (w->port.freq != f0)
            w->st.speed_drops++;
        w->kind = (sdnet_u8)k;
        if (k == NIC_W5500) {
            wr8(p, B_COMMON, 0x0000, 0x80);                     /* MR.RST, self-clearing */
        } else {
            wr8(p, B_COMMON, 0x41F4, 0xCE);                     /* CHPLCKR unlock */
            wr8(p, B_COMMON, 0x2004, 0x00);                     /* SYCR0: RST bit written 0 = soft reset */
            wr8(p, B_COMMON, 0x41F4, 0x31);                     /* lock again */
        }
        w->ip_t0 = now_ms;
        w->ip_wake = now_ms + 1;
        w->ip_phase = IP_RESET;
        return W5X00_PENDING;

    case IP_RESET:
        if (w->kind == NIC_W5500)
            k = !(rd8(p, B_COMMON, 0x0000) & 0x80) && rd8(p, B_COMMON, 0x0039) == 0x04;
        else
            k = rd16(p, B_COMMON, 0x0000) == 0x6100;
        if (!k) {
            if ((sdnet_s32)(now_ms - w->ip_t0) >= W5X00_RESET_TIMEOUT_MS)
                return W5X00_E_RESET;
            w->ip_wake = now_ms + 1;
            return W5X00_PENDING;
        }
        w->ip_phase = IP_CONFIG;   /* configuration follows in the same step: a few dozen short transactions */
        /* fall through */
    case IP_CONFIG:
        r = regs(w);
        if (w->kind == NIC_W6100) {
            wr8(p, B_COMMON, 0x41F5, 0x3A);                     /* NETLCKR unlock */
            wr_buf(w, B_COMMON, r->c_shar, w->mac, 6);
            wr8(p, B_COMMON, 0x41F5, 0xC5);
            wr8(p, B_COMMON, 0x41F6, 0x53);                     /* PHYLCKR unlock */
            wr8(p, B_COMMON, 0x301C, 0x00);                     /* PHYCR0: auto-negotiation */
            wr8(p, B_COMMON, 0x301D, 0x08);                     /* PHYCR1: 10BASE-Te */
            wr8(p, B_COMMON, 0x41F6, 0xAC);
        } else {
            wr_buf(w, B_COMMON, r->c_shar, w->mac, 6);
        }
        for (n = 1; n < 8; n++) {                               /* other sockets 0 KB first, then socket 0 all 16 KB */
            wr8(p, n * 4 + 1, r->s_rxsz, 0);
            wr8(p, n * 4 + 1, r->s_txsz, 0);
        }
        wr8(p, B_S0, r->s_rxsz, 16);
        wr8(p, B_S0, r->s_txsz, 16);
        wr8(p, B_COMMON, r->c_simr, 0);                         /* polling: no socket interrupt reaches INTn */
        wr8(p, B_S0, r->s_imr, 0);
        wr8(p, B_S0, r->s_mr, r->mr_open);
        cmd(w, CR_OPEN);
        if (rd8(p, B_S0, r->s_sr) != SR_MACRAW)
            return W5X00_E_OPEN;
        w->tx_wr = rd16(p, B_S0, r->s_tx_wr);
        w->rx_rd = rd16(p, B_S0, r->s_rx_rd);
        w->ip_phase = IP_DONE;
        return W5X00_OK;

    default:
        return W5X00_OK;
    }
}

int w5x00_init(struct w5x00 *w, const struct nic_port *p, int kind, const sdnet_u8 *mac)
{
    sdnet_u32 now = 0;
    int rc = w5x00_init_begin(w, p, kind, mac);

    if (rc != W5X00_OK)
        return rc;
    while ((rc = w5x00_init_step(w, now)) == W5X00_PENDING) {
        delay(&w->port, 1000);
        now++;
    }
    return rc;
}

int w5x00_alive(struct w5x00 *w)
{
    /* socket 0 still open in MACRAW mode: a chip reset (power dip, a board re-seated) closes it and the driver would otherwise send and listen into nothing */
    return rd8(&w->port, B_S0, regs(w)->s_sr) == SR_MACRAW;
}

int w5x00_link(struct w5x00 *w)
{
    w->link = (sdnet_u8)(rd8(&w->port, B_COMMON, regs(w)->c_phy) & 1);
    return w->link;
}

/* ---- data path ---- */
int w5x00_send(struct w5x00 *w, const sdnet_u8 *frame, sdnet_u16 len)
{
    const struct nic_port *p = &w->port;
    const struct regs *r = regs(w);
    sdnet_u8 pad[60];
    int t;

    if (len < 14 || len > 1514)
        return W5X00_E_PARAM;
    /* one frame in flight at a time (libogc2 and Swiss also wait for SENDOK before the next SEND) */
    if (w->tx_pending) {
        for (t = 0; t < W5X00_TX_TRIES; t++) {
            if (rd8(p, B_S0, r->s_ir) & IR_SENDOK) {
                wr8(p, B_S0, r->s_irclr, IR_SENDOK);
                w->tx_pending = 0;
                break;
            }
            delay(p, 10);
        }
        if (w->tx_pending) {
            w->st.tx_busy++;
            if (++w->tx_refused < W5X00_TX_GIVEUP)
                return W5X00_E_TXBUSY;
            w->st.tx_forced++;
        }
    }
    if (len < 60) {
        sdnet_u32 i;
        for (i = 0; i < len; i++) pad[i] = frame[i];
        for (; i < 60; i++) pad[i] = 0;
        frame = pad;
        len = 60;
    }
    wr_buf(w, B_TX0, w->tx_wr, frame, len);
    w->tx_wr = (sdnet_u16)(w->tx_wr + len);
    wr16(p, B_S0, r->s_tx_wr, w->tx_wr);
    cmd(w, CR_SEND);
    w->tx_pending = 1;
    w->tx_refused = 0;
    w->st.tx_frames++;
    return 0;
}

static void rx_advance(struct w5x00 *w, sdnet_u16 n)
{
    w->rx_rd = (sdnet_u16)(w->rx_rd + n);
    wr16(&w->port, B_S0, regs(w)->s_rx_rd, w->rx_rd);
    cmd(w, CR_RECV);
}

int w5x00_recv(struct w5x00 *w, sdnet_u8 *buf, sdnet_u16 max)
{
    const struct nic_port *p = &w->port;
    sdnet_u8 h[2];
    sdnet_u32 rsr, flen;
    int k;

    for (k = 0; k < W5X00_RX_SKIP; k++) {
        rsr = rd16(p, B_S0, regs(w)->s_rx_rsr);
        if (rsr > BUF_SIZE) {
            /* a reading the chip cannot produce: our read pointer and the chip's write pointer are out of step (a write of Sn_RX_RD that did not land,
               a chip reset).  Left alone this repeats forever and the adapter goes deaf, so after a few in a row drop everything: RX_RD = RX_WR. */
            w->st.rx_bad_rsr++;
            if (++w->rx_bad_run >= W5X00_RX_BAD_RUN) {
                w->rx_bad_run = 0;
                w->st.rx_realign++;
                w->rx_rd = rd16(p, B_S0, regs(w)->s_rx_wr);
                rx_advance(w, 0);
            }
            return 0;
        }
        w->rx_bad_run = 0;
        if (rsr < 2)                                            /* empty */
            return 0;
        h[0] = h[1] = 0;                                        /* a refused select reads as a corrupt header */
        rd_buf(w, B_RX0, w->rx_rd, h, 2);
        flen = ((sdnet_u32)h[0] << 8) | h[1];                   /* includes the 2 header bytes */
        if (flen < 2 + 14 || flen > 2 + W5X00_FRAME_MAX || flen > rsr) {
            /* corrupt header: skip everything the chip holds right now, the next frame starts at its RX_WR */
            w->st.rx_resync++;
            rx_advance(w, (sdnet_u16)rsr);
            return 0;
        }
        if (flen - 2 > max) {
            w->st.rx_dropped_big++;
            rx_advance(w, (sdnet_u16)flen);
            continue;
        }
        rd_buf(w, B_RX0, (sdnet_u16)(w->rx_rd + 2), buf, flen - 2);
        rx_advance(w, (sdnet_u16)flen);
        w->st.rx_frames++;
        return (int)(flen - 2);
    }
    return 0;
}

static int nic_send(void *ctx, const sdnet_u8 *f, sdnet_u16 len)
{
    return w5x00_send((struct w5x00 *)ctx, f, len);
}

static int nic_recv(void *ctx, sdnet_u8 *buf, sdnet_u16 max)
{
    return w5x00_recv((struct w5x00 *)ctx, buf, max);
}

void w5x00_make_nic(struct w5x00 *w, struct sdnet_nic *nic)
{
    int i;
    nic->send = nic_send;
    nic->recv = nic_recv;
    nic->ctx = w;
    for (i = 0; i < 6; i++)
        nic->mac[i] = w->mac[i];
}

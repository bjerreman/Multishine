/*
 * Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only
 *
 * ATTRIBUTION / PROVENANCE (not legal advice)
 * Project-written.  It follows, without copying source text:
 *   - Extrems' Swiss hypervisor driver cube/patches/bba/enc28j60.[ch] (Copyright (c) 2023-2025 Extrems,
 *     GPL-2.0-or-later): opcodes, register map, bank switching with BFC/BFS on ECON1, the dummy-byte rule for
 *     addresses below 0x1A, the 16 MHz / 1 MHz (SRC) EXI clocks, RX header read + ERDPT / ERXRDPT update order;
 *   - Extrems' libogc2 lwip/netif/enc28j60if.c (Copyright (C) 2023-2025 Extrems' Corner.org, zlib licence:
 *     origin not misrepresented, altered versions marked as such - this is an independent rewrite - notice kept
 *     in the upstream files): init order, buffer split, MAC/PHY register values, PHID1/PHID2 = 0x0083/0x1400,
 *     the EXI ID 0xFA050000 of a freshly reset chip, the MII read/write sequence;
 *   - Microchip ENC28J60 datasheet DS39662 and silicon errata DS80349: ERXST = 0, odd ERXRDPT, 1 ms after SRC,
 *     EPKTCNT instead of EIR.PKTIF, TXRST after a transmit error, late collision retry, status vectors.
 * Linux's (GPL-2.0-only) was not used.
 */
#include "nic_enc28j60.h"

/* SPI opcodes (3-bit opcode, 5-bit argument) */
#define OP_RCR 0x00
#define OP_RBM 0x3A
#define OP_WCR 0x40
#define OP_WBM 0x7A
#define OP_BFS 0x80
#define OP_BFC 0xA0
#define OP_SRC 0xFF

/* registers: bits 6..5 = bank, 4..0 = address; 0xE0 | a = common register (any bank) */
#define R_ERDPT    0x00
#define R_EWRPT    0x02
#define R_ETXST    0x04
#define R_ETXND    0x06
#define R_ERXST    0x08
#define R_ERXND    0x0A
#define R_ERXRDPT  0x0C
#define R_ERXFCON  0x38
#define R_EPKTCNT  0x39
#define R_MACON1   0x40
#define R_MACON3   0x42
#define R_MACON4   0x43
#define R_MABBIPG  0x44
#define R_MAIPG    0x46
#define R_MAMXFL   0x4A
#define R_MICMD    0x52
#define R_MIREGADR 0x54
#define R_MIWR     0x56
#define R_MIRD     0x58
#define R_MAADR5   0x60      /* MAADR5 MAADR6 MAADR3 MAADR4 MAADR1 MAADR2 at 0x60..0x65 */
#define R_MISTAT   0x6A
#define R_EREVID   0x72
#define R_EIE      0xFB
#define R_EIR      0xFC
#define R_ESTAT    0xFD
#define R_ECON2    0xFE
#define R_ECON1    0xFF

#define ECON1_TXRST 0x80
#define ECON1_RXRST 0x40
#define ECON1_TXRTS 0x08
#define ECON1_RXEN 0x04
#define ECON2_AUTOINC 0x80
#define ECON2_PKTDEC 0x40
#define ESTAT_LATECOL 0x10
#define ESTAT_TXABRT 0x02
#define ESTAT_CLKRDY 0x01
#define EIR_TXERIF 0x02
#define EIR_RXERIF 0x01
#define MISTAT_BUSY 0x01

#define PHY_PHCON1 0x00
#define PHY_PHID1 0x02
#define PHY_PHID2 0x03
#define PHY_PHCON2 0x10
#define PHY_PHSTAT2 0x11
#define PHY_PHLCON 0x14
#define PHSTAT2_LSTAT 0x0400

#define MII_POLLS 50

static void delay(struct enc28j60_io *io, sdnet_u32 us)
{
    if (io->p->ops->delay_us)
        io->p->ops->delay_us(io->p->ctx, us);
}

static int has_dummy(sdnet_u8 r)
{
#ifdef ENC28J60_DUMMY_DATASHEET
    sdnet_u8 b = (sdnet_u8)(r >> 5), a = (sdnet_u8)(r & 0x1F);
    return b == 2 ? a < 0x1A : b == 3 ? (a <= 0x05 || a == 0x0A) : 0;
#else
    return (r & 0x1F) < 0x1A;
#endif
}

static int sel(struct enc28j60_io *io, int freq)
{
    const struct nic_port *p = io->p;
    if (p->ops->select(p->ctx, p->ch, p->dev, freq) != 0) {
        io->fail = 1;
        return -1;
    }
    return 0;
}

static void desel(struct enc28j60_io *io)
{
    io->p->ops->deselect(io->p->ctx, io->p->ch);
}

/* one 2-byte command: opcode | arg, data */
static void cmd2(struct enc28j60_io *io, sdnet_u8 op, sdnet_u8 d)
{
    if (sel(io, io->freq))
        return;
    io->p->ops->imm_write(io->p->ctx, io->p->ch, ((sdnet_u32)op << 24) | ((sdnet_u32)d << 16), 2);
    desel(io);
}

static void bank(struct enc28j60_io *io, sdnet_u8 r)
{
    sdnet_u8 b = (sdnet_u8)(r >> 5), clr, set;
    if (b > 3 || b == io->bank)
        return;
    clr = (sdnet_u8)(io->bank & ~b & 3);
    set = (sdnet_u8)(b & ~io->bank & 3);
    if (clr)
        cmd2(io, OP_BFC | 0x1F, clr);
    if (set)
        cmd2(io, OP_BFS | 0x1F, set);
    io->bank = b;
}

static sdnet_u8 rcr(struct enc28j60_io *io, sdnet_u8 r)
{
    const struct nic_port *p = io->p;
    sdnet_u32 v;
    int n = 1 + has_dummy(r);
    bank(io, r);
    if (sel(io, io->freq))
        return 0;
    p->ops->imm_write(p->ctx, p->ch, (sdnet_u32)(OP_RCR | (r & 0x1F)) << 24, 1);
    v = p->ops->imm_read(p->ctx, p->ch, n);
    desel(io);
    return (sdnet_u8)(v >> (32 - 8 * n));      /* last byte of the read */
}

static void wcr(struct enc28j60_io *io, sdnet_u8 r, sdnet_u8 v)
{
    bank(io, r);
    cmd2(io, (sdnet_u8)(OP_WCR | (r & 0x1F)), v);
}

static void wcr16(struct enc28j60_io *io, sdnet_u8 r, sdnet_u16 v)
{
    wcr(io, r, (sdnet_u8)v);                    /* low byte first: ERXRDPT latches on the high byte */
    wcr(io, (sdnet_u8)(r + 1), (sdnet_u8)(v >> 8));
}

/* bit field set / clear: ETH registers only (never MAC/MII) */
static void bfs(struct enc28j60_io *io, sdnet_u8 r, sdnet_u8 m)
{
    bank(io, r);
    cmd2(io, (sdnet_u8)(OP_BFS | (r & 0x1F)), m);
}

static void bfc(struct enc28j60_io *io, sdnet_u8 r, sdnet_u8 m)
{
    bank(io, r);
    cmd2(io, (sdnet_u8)(OP_BFC | (r & 0x1F)), m);
}

static int mii_wait(struct enc28j60_io *io)
{
    int i;
    delay(io, 11);                              /* an MII operation takes 10.24 us */
    for (i = 0; i < MII_POLLS; i++) {
        if (!(rcr(io, R_MISTAT) & MISTAT_BUSY))
            return 0;
        delay(io, 2);
    }
    return ENC28J60_E_MII;
}

static int phy_read(struct enc28j60_io *io, sdnet_u8 a, sdnet_u16 *v)
{
    int rc;
    wcr(io, R_MIREGADR, a);
    wcr(io, R_MICMD, 1);                        /* MIIRD */
    rc = mii_wait(io);
    wcr(io, R_MICMD, 0);
    *v = (sdnet_u16)(rcr(io, R_MIRD) | (rcr(io, R_MIRD + 1) << 8));
    return rc;
}

static int phy_write(struct enc28j60_io *io, sdnet_u8 a, sdnet_u16 v)
{
    wcr(io, R_MIREGADR, a);
    wcr16(io, R_MIWR, v);                       /* writing MIWRH starts the transaction */
    return mii_wait(io);
}

/* ---- buffer memory ---- */
static void copy(sdnet_u8 *d, const sdnet_u8 *s, sdnet_u32 n)
{
    while (n--)
        *d++ = *s++;
}

/* Read n bytes at ERDPT (which wraps ERXND -> ERXST inside the RX ring).  With DMA the read is rounded up to 32:
   the extra bytes come from the ring (reads have no side effect; ERDPT is rewritten afterwards). */
static void rbm(struct enc28j60 *e, sdnet_u8 *dst, sdnet_u32 n)
{
    const struct nic_port *p = e->io.p;
    const struct nic_port_ops *o = p->ops;
    sdnet_u32 i, c, j, v;

    if (sel(&e->io, e->io.freq))
        return;
    o->imm_write(p->ctx, p->ch, (sdnet_u32)OP_RBM << 24, 1);
    if (o->dma_read && n >= 32) {
        sdnet_u32 bulk = (n + 31u) & ~31u;
        if (o->invalidate) o->invalidate(p->ctx, e->dmabuf, bulk);
        o->dma_read(p->ctx, p->ch, e->dmabuf, bulk);
        if (o->invalidate) o->invalidate(p->ctx, e->dmabuf, bulk);
        copy(dst, e->dmabuf, n);
    } else {
        for (i = 0; i < n; i += c) {
            c = n - i > 4 ? 4 : n - i;
            v = o->imm_read(p->ctx, p->ch, (int)c);
            for (j = 0; j < c; j++)
                dst[i + j] = (sdnet_u8)(v >> (24 - 8 * j));
        }
    }
    desel(&e->io);
}

/* Write the per-packet control byte (0: use MACON3) and the frame at EWRPT.  The DMA part is rounded DOWN to 32 and
   the tail goes out as immediates, so nothing is written past the frame (EWRPT would wrap into the RX ring). */
static void wbm_frame(struct enc28j60 *e, const sdnet_u8 *src, sdnet_u32 n)
{
    const struct nic_port *p = e->io.p;
    const struct nic_port_ops *o = p->ops;
    sdnet_u32 bulk = 0, i, c, j, v;

    if (sel(&e->io, e->io.freq))
        return;
    o->imm_write(p->ctx, p->ch, (sdnet_u32)OP_WBM << 24, 2);   /* opcode + control byte 0x00 */
    if (o->dma_write && n >= 32) {
        bulk = n & ~31u;
        copy(e->dmabuf, src, bulk);
        if (o->flush) o->flush(p->ctx, e->dmabuf, bulk);
        o->dma_write(p->ctx, p->ch, e->dmabuf, bulk);
    }
    for (i = bulk; i < n; i += c) {
        c = n - i > 4 ? 4 : n - i;
        v = 0;
        for (j = 0; j < c; j++)
            v |= (sdnet_u32)src[i + j] << (24 - 8 * j);
        o->imm_write(p->ctx, p->ch, v, (int)c);
    }
    desel(&e->io);
}

/* ---- probe ---- */
static int id_foreign(sdnet_u32 id)
{
    /* nothing on the port, or a BBA (family IDs).  An ENC28J60 answers registers 0..3 of its current bank, so no
       other pattern can be ruled out here */
    return id == 0xFFFFFFFFu || id == 0x04020200u || id == 0x04020100u || id == 0x04020300u ||
           id == 0x04220000u || id == 0x04220001u;
}

/* register checks at io->freq: reads first, the two ECON1 bit writes only when the reads look like an ENC28J60 */
static int probe_regs(struct enc28j60_io *io)
{
    sdnet_u8 estat, econ2, eir, econ1, b0, rev;

    io->fail = 0;
    io->bank = 0xFF;                            /* unknown: reads of common registers do not switch */
    estat = rcr(io, R_ESTAT);
    econ2 = rcr(io, R_ECON2);
    eir = rcr(io, R_EIR);
    econ1 = rcr(io, R_ECON1);
    if (io->fail || !(estat & ESTAT_CLKRDY) || (estat & 0x08) || (econ2 & 0x47) || (eir & 0x80))
        return 0;
    b0 = (sdnet_u8)(econ1 & 3);
    if (b0 != 3)
        cmd2(io, OP_BFS | 0x1F, (sdnet_u8)(3 & ~b0));
    io->bank = 3;
    econ1 = rcr(io, R_ECON1);
    rev = rcr(io, R_EREVID);
    if (b0 != 3)
        cmd2(io, OP_BFC | 0x1F, (sdnet_u8)(3 & ~b0));
    if (io->fail || (econ1 & 3) != 3 || (rcr(io, R_ECON1) & 3) != b0)
        return 0;
    return rev != 0 && !(rev & 0xE0);
}

int enc28j60_probe(struct nic_port *p)
{
    struct enc28j60_io io;
    sdnet_u32 id;
    int f;

    if (!p || !p->ops || !p->ops->select || !p->ops->deselect || !p->ops->imm_write || !p->ops->imm_read)
        return NIC_NONE;
    io.p = p;
    io.fail = 0;
    /* EXI ID at 1 MHz (command 0x00 0x00 = RCR ERDPTL: harmless) */
    if (sel(&io, NIC_1MHZ))
        return NIC_NONE;
    p->ops->imm_write(p->ctx, p->ch, 0, 2);
    id = p->ops->imm_read(p->ctx, p->ch, 4);
    desel(&io);
    if (id_foreign(id))
        return NIC_NONE;
    for (f = enc28j60_place_freq(p->ch, p->dev); f >= NIC_8MHZ; f--) {
        io.freq = (sdnet_u8)f;
        if (probe_regs(&io)) {
            p->freq = (sdnet_u8)f;
            return NIC_ENC28J60;
        }
        if (io.fail)
            return NIC_NONE;
    }
    return NIC_NONE;
}

int enc28j60_place_freq(int ch, int dev)
{
    return (ch == 0 && dev == 2) ? NIC_16MHZ : NIC_32MHZ;      /* Swiss menu ENC28J60_GetExiSpeed */
}

/* ---- bring-up ---- */
enum { IP_RESET = 0, IP_WAIT, IP_CONFIG, IP_DONE };

static void rx_pointers(struct enc28j60 *e)
{
    struct enc28j60_io *io = &e->io;
    wcr16(io, R_ERXST, ENC28J60_RXST);         /* (re)writing ERXST/ERXND also resets the hardware write pointer */
    wcr16(io, R_ERXND, ENC28J60_RXND);
    wcr16(io, R_ERXRDPT, ENC28J60_RXND);
    wcr16(io, R_ERDPT, ENC28J60_RXST);
    e->next = ENC28J60_RXST;
    e->erdpt_dirty = 0;
}

int enc28j60_init_begin(struct enc28j60 *e, const struct nic_port *p, const sdnet_u8 *mac)
{
    sdnet_u8 fd;
    sdnet_u32 i;

    if (!e)
        return ENC28J60_E_PARAM;
    fd = e->full_duplex;
    for (i = 0; i < (sdnet_u32)((const sdnet_u8 *)&e->dmabuf - (const sdnet_u8 *)e); i++)
        ((sdnet_u8 *)e)[i] = 0;
    e->full_duplex = fd;
    if (!p || !mac || !p->ops || !p->ops->select || !p->ops->deselect || !p->ops->imm_write || !p->ops->imm_read)
        return ENC28J60_E_PARAM;
    e->port = *p;
    e->io.p = &e->port;
    e->io.freq = p->freq;
    for (i = 0; i < 6; i++)
        e->mac[i] = mac[i];
    e->ip_phase = IP_RESET;
    return ENC28J60_OK;
}

static int init_step(struct enc28j60 *e, sdnet_u32 now_ms)
{
    struct enc28j60_io *io = &e->io;
    int rc;

    switch (e->ip_phase) {
    case IP_RESET:
        io->fail = 0;
        if (sel(io, NIC_1MHZ))
            return ENC28J60_E_SELECT;
        io->p->ops->imm_write(io->p->ctx, io->p->ch, (sdnet_u32)OP_SRC << 24, 1);
        desel(io);
        io->bank = 0;
        e->ip_t0 = now_ms;
        e->ip_wake = now_ms + 2;                /* >= 1 ms whatever the phase of the ms clock (errata) */
        e->ip_phase = IP_WAIT;
        return ENC28J60_PENDING;

    case IP_WAIT:
        if ((sdnet_s32)(now_ms - e->ip_wake) < 0)
            return ENC28J60_PENDING;
        if (!(rcr(io, R_ESTAT) & ESTAT_CLKRDY)) {
            if ((sdnet_s32)(now_ms - e->ip_t0) > 100)
                return ENC28J60_E_RESET;
            return ENC28J60_PENDING;
        }
        rc = phy_read(io, PHY_PHID1, &e->phid1);
        if (rc == 0)
            rc = phy_read(io, PHY_PHID2, &e->phid2);
        if (io->fail)
            return ENC28J60_E_SELECT;
        if (rc)
            return rc;
        if (e->phid1 != 0x0083 || (e->phid2 & 0xFC00) != 0x1400)
            return ENC28J60_E_NODEV;
        e->rev = rcr(io, R_EREVID);
        e->ip_phase = IP_CONFIG;
        return ENC28J60_PENDING;

    case IP_CONFIG: {
        sdnet_u8 fd = e->full_duplex ? 1 : 0;
        wcr(io, R_EIE, 0);                      /* polling only */
        rx_pointers(e);
        wcr16(io, R_ETXST, ENC28J60_TXST);
        wcr16(io, R_ETXND, ENC28J60_TXST);
        wcr16(io, R_EWRPT, ENC28J60_TXST);
        wcr(io, R_ERXFCON, 0xA1);               /* UCEN | CRCEN | BCEN, OR logic: unicast to us + broadcast */
        wcr(io, R_MACON1, fd ? 0x0D : 0x01);    /* MARXEN (+ TXPAUS RXPAUS in full duplex) */
        wcr(io, R_MACON3, (sdnet_u8)(0x32 | fd)); /* PADCFG=001 (pad to 60 + CRC), TXCRCEN, FRMLNEN (+ FULDPX) */
        wcr(io, R_MACON4, fd ? 0x00 : 0x40);    /* DEFER (IEEE half duplex) */
        wcr16(io, R_MAMXFL, 1518);              /* whole frame including the FCS */
        wcr(io, R_MABBIPG, fd ? 0x15 : 0x12);
        wcr16(io, R_MAIPG, 0x0C12);
        wcr(io, R_MAADR5 + 4, e->mac[0]);
        wcr(io, R_MAADR5 + 5, e->mac[1]);
        wcr(io, R_MAADR5 + 2, e->mac[2]);
        wcr(io, R_MAADR5 + 3, e->mac[3]);
        wcr(io, R_MAADR5 + 0, e->mac[4]);
        wcr(io, R_MAADR5 + 1, e->mac[5]);
        rc = phy_write(io, PHY_PHCON1, fd ? 0x0100 : 0x0000);   /* PDPXMD must match MACON3.FULDPX */
        if (rc == 0)
            rc = phy_write(io, PHY_PHCON2, fd ? 0x0000 : 0x0100); /* HDLDIS: no loopback of our own frames */
        if (rc == 0)
            rc = phy_write(io, PHY_PHLCON, 0x3476); /* LEDA link, LEDB TX/RX activity, stretched; bits 13:12 kept 1 */
        if (rc)
            return rc;
        bfs(io, R_ECON2, ECON2_AUTOINC);
        bfc(io, R_EIR, 0x7F);
        /* framing check: an ETH pointer must read back (wrong dummy-byte rule = garbage here) */
        if (rcr(io, R_ERXND) != (ENC28J60_RXND & 0xFF) || rcr(io, R_ERXND + 1) != (ENC28J60_RXND >> 8) ||
            rcr(io, R_MAADR5 + 4) != e->mac[0])
            return io->fail ? ENC28J60_E_SELECT : ENC28J60_E_SPI;
        bfs(io, R_ECON1, ECON1_RXEN);
        (void)rcr(io, R_EPKTCNT);               /* park in bank 1: the idle receive poll needs no bank switch */
        if (io->fail)
            return ENC28J60_E_SELECT;
        e->up = 1;
        e->ip_phase = IP_DONE;
        return ENC28J60_OK;
    }
    default:
        return e->up ? ENC28J60_OK : ENC28J60_E_PARAM;
    }
}

/* A chip that does not identify or read back at the clock in use is tried again from the reset one EXI step
   slower, down to 8 MHz; the working clock is left in e->port.freq. */
int enc28j60_init_step(struct enc28j60 *e, sdnet_u32 now_ms)
{
    int rc = init_step(e, now_ms);
    if ((rc == ENC28J60_E_NODEV || rc == ENC28J60_E_SPI || rc == ENC28J60_E_MII || rc == ENC28J60_E_RESET) &&
        e->io.freq > NIC_8MHZ) {
        e->io.freq--;
        e->port.freq = e->io.freq;
        e->ip_phase = IP_RESET;
        return ENC28J60_PENDING;
    }
    return rc;
}

int enc28j60_init(struct enc28j60 *e, const struct nic_port *p, const sdnet_u8 *mac)
{
    sdnet_u32 now = 0;
    int rc = enc28j60_init_begin(e, p, mac);

    if (rc != ENC28J60_OK)
        return rc;
    while ((rc = enc28j60_init_step(e, now)) == ENC28J60_PENDING && now < 500) {
        delay(&e->io, 1000);
        now++;
    }
    return rc == ENC28J60_PENDING ? ENC28J60_E_RESET : rc;
}

int enc28j60_alive(struct enc28j60 *e)
{
    /* reception still enabled: a chip reset (power dip, a board re-seated) clears ECON1.RXEN and the driver would otherwise listen into nothing.
       A refused select says nothing about the chip: count it as alive (the next check looks again). */
    sdnet_u8 v;
    if (!e->up)
        return 1;
    e->io.fail = 0;
    v = rcr(&e->io, R_ECON1);
    if (e->io.fail)
        return 1;
    return (v & ECON1_RXEN) != 0;
}

int enc28j60_link(struct enc28j60 *e)
{
    sdnet_u16 v;
    int rc;

    if (!e->up)
        return ENC28J60_E_PARAM;
    e->io.fail = 0;
    rc = phy_read(&e->io, PHY_PHSTAT2, &v);
    if (e->io.fail)
        return ENC28J60_E_SELECT;
    if (rc)
        return rc;
    e->link = (v & PHSTAT2_LSTAT) ? 1 : 0;
    return e->link;
}

/* ---- transmit ---- */
static void tx_reset(struct enc28j60 *e)
{
    /* errata: after an abort the transmit logic may stall; reset it, then clear the flags the reset may raise */
    bfs(&e->io, R_ECON1, ECON1_TXRST);
    bfc(&e->io, R_ECON1, ECON1_TXRST | ECON1_TXRTS);
    bfc(&e->io, R_ESTAT, ESTAT_TXABRT | ESTAT_LATECOL);
    bfc(&e->io, R_EIR, EIR_TXERIF);
    e->st.tx_resets++;
}

int enc28j60_tx_done(struct enc28j60 *e)
{
    struct enc28j60_io *io = &e->io;
    sdnet_u8 st, tsv[7];
    int i;

    while (e->tx_pending) {
        for (i = 0; rcr(io, R_ECON1) & ECON1_TXRTS; i++) {
            if (io->fail)
                return ENC28J60_E_SELECT;
            if (i >= ENC28J60_TX_POLLS) {
                if (++e->tx_stuck >= ENC28J60_TX_STUCK_CALLS) {   /* errata: TXRTS that never clears */
                    tx_reset(e);
                    e->tx_pending = 0;
                    e->tx_stuck = 0;
                    return 0;
                }
                e->st.tx_busy++;
                return ENC28J60_E_BUSY;
            }
            delay(io, 10);
        }
        e->tx_stuck = 0;
        st = rcr(io, R_ESTAT);
        if (!(st & ESTAT_TXABRT)) {
            e->tx_pending = 0;
            break;
        }
        /* aborted: the 7-byte transmit status vector sits right after the frame */
        wcr16(io, R_ERDPT, (sdnet_u16)(ENC28J60_TXST + e->tx_len + 1u));
        rbm(e, tsv, 7);
        e->erdpt_dirty = 1;
        e->st.tx_aborts++;
        tx_reset(e);
        if ((tsv[3] & 0x20) || (st & ESTAT_LATECOL)) {          /* TSV bit 29: late collision */
            e->st.tx_latecol++;
            if (e->tx_tries < ENC28J60_TX_RETRIES) {            /* frame is still in the buffer: send it again */
                e->tx_tries++;
                e->st.tx_retries++;
                bfs(io, R_ECON1, ECON1_TXRTS);
                continue;
            }
        }
        e->tx_pending = 0;
    }
    return io->fail ? ENC28J60_E_SELECT : 0;
}

int enc28j60_send(struct enc28j60 *e, const sdnet_u8 *frame, sdnet_u16 len)
{
    struct enc28j60_io *io = &e->io;
    int rc;

    if (!e->up || len < 14 || len > 1514)
        return ENC28J60_E_PARAM;
    io->fail = 0;
    rc = enc28j60_tx_done(e);
    if (rc)
        return rc;
    wcr16(io, R_EWRPT, ENC28J60_TXST);
    wcr16(io, R_ETXND, (sdnet_u16)(ENC28J60_TXST + len));
    wbm_frame(e, frame, len);
    bfs(io, R_ECON1, ECON1_TXRTS);
    if (io->fail) {
        e->st.sel_fail++;
        return ENC28J60_E_SELECT;
    }
    e->tx_pending = 1;
    e->tx_tries = 0;
    e->tx_len = len;
    e->st.tx_frames++;
    return 0;
}

/* ---- receive ---- */
static void rx_reset(struct enc28j60 *e)
{
    struct enc28j60_io *io = &e->io;
    int i;

    bfc(io, R_ECON1, ECON1_RXEN);
    bfs(io, R_ECON1, ECON1_RXRST);
    bfc(io, R_ECON1, ECON1_RXRST);
    rx_pointers(e);
    for (i = 0; i < 255 && rcr(io, R_EPKTCNT) && !io->fail; i++)
        bfs(io, R_ECON2, ECON2_PKTDEC);
    bfc(io, R_EIR, EIR_RXERIF);
    bfs(io, R_ECON1, ECON1_RXEN);
    e->st.rx_resync++;
}

int enc28j60_recv(struct enc28j60 *e, sdnet_u8 *buf, sdnet_u16 max)
{
    struct enc28j60_io *io = &e->io;
    sdnet_u8 h[6], cnt;
    sdnet_u32 nxt, bc, exp, len;
    int k, got;

    if (!e->up)
        return ENC28J60_E_PARAM;
    io->fail = 0;
    for (k = 0; k < ENC28J60_RX_SKIP_MAX; k++) {
        cnt = rcr(io, R_EPKTCNT);               /* errata: EIR.PKTIF is unreliable, EPKTCNT is not */
        if (io->fail) {
            e->st.sel_fail++;
            return ENC28J60_E_SELECT;
        }
        if (!cnt)
            return 0;
        if (cnt >= 2 && k == 0 && (rcr(io, R_EIR) & EIR_RXERIF)) {   /* ring was full: frames were lost */
            e->st.rx_overflow++;
            bfc(io, R_EIR, EIR_RXERIF);
        }
        if (e->erdpt_dirty) {
            wcr16(io, R_ERDPT, e->next);
            e->erdpt_dirty = 0;
        }
        rbm(e, h, 6);                           /* next packet pointer, byte count, status (little endian) */
        nxt = (sdnet_u32)h[0] | ((sdnet_u32)h[1] << 8);
        bc = (sdnet_u32)h[2] | ((sdnet_u32)h[3] << 8);
        exp = ((sdnet_u32)e->next + 6u + bc + 1u) & ~1u;
        if (exp > ENC28J60_RXND)
            exp -= ENC28J60_RXSIZE;
        if (bc > ENC28J60_RXSIZE - 8u || nxt != exp || (h[5] & 0x80) || io->fail) {
            rx_reset(e);                        /* header does not describe a packet: start the ring over */
            return io->fail ? ENC28J60_E_SELECT : ENC28J60_E_RING;
        }
        got = 0;
        len = bc >= 4 ? bc - 4u : 0;            /* strip the FCS */
        if (!(h[4] & 0x80) || len < 14)         /* RSV bit 23: received OK */
            e->st.rx_errors++;
        else if (len > max || len > ENC28J60_FRAME_MAX)
            e->st.rx_dropped_big++;
        else {
            rbm(e, buf, len);
            got = 1;
        }
        /* free the packet: ERDPT to the next one, ERXRDPT = next - 1 (odd; errata) or ERXND, then PKTDEC */
        wcr16(io, R_ERDPT, (sdnet_u16)nxt);
        wcr16(io, R_ERXRDPT, (sdnet_u16)(nxt == ENC28J60_RXST ? ENC28J60_RXND : nxt - 1u));
        bfs(io, R_ECON2, ECON2_PKTDEC);
        e->next = (sdnet_u16)nxt;
        if (io->fail) {
            e->st.sel_fail++;
            return ENC28J60_E_SELECT;
        }
        if (got) {
            e->st.rx_frames++;
            return (int)len;
        }
    }
    return 0;
}

static int nic_send(void *ctx, const sdnet_u8 *f, sdnet_u16 len)
{
    return enc28j60_send((struct enc28j60 *)ctx, f, len);
}

static int nic_recv(void *ctx, sdnet_u8 *buf, sdnet_u16 max)
{
    return enc28j60_recv((struct enc28j60 *)ctx, buf, max);
}

void enc28j60_make_nic(struct enc28j60 *e, struct sdnet_nic *nic)
{
    int i;
    nic->send = nic_send;
    nic->recv = nic_recv;
    nic->ctx = e;
    for (i = 0; i < 6; i++)
        nic->mac[i] = e->mac[i];
}

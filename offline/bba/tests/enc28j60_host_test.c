/* Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only */
/* Host test for nic_enc28j60.c: a simulated ENC28J60 (banked control registers, MAC/MII/PHY registers, 8 KB
   buffer memory with the RX ring wrap ERXND -> ERXST, 6-byte RX header, 7-byte TX status vector, EPKTCNT,
   ECON1.TXRTS, ERXFCON filters, the dummy-byte framing of nic_enc28j60.h) behind a fake nic_port, in front of a
   scripted network (DHCP server, ARP, UDP echo), driving the real sdnet stack.  Also fakes for an empty port
   (0x00 / 0xFF), a BBA and a memory card for the probe. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../nic_enc28j60.h"

static int g_fail, g_checks;
#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

#define IP4(a,b,c,d) (((sdnet_u32)(a)<<24)|((sdnet_u32)(b)<<16)|((sdnet_u32)(c)<<8)|(sdnet_u32)(d))
static void p16(unsigned char *p, unsigned v) { p[0] = v >> 8; p[1] = v; }
static void p32(unsigned char *p, unsigned long v) { p[0]=v>>24; p[1]=v>>16; p[2]=v>>8; p[3]=v; }
static unsigned g16(const unsigned char *p) { return (p[0] << 8) | p[1]; }
static unsigned long g32(const unsigned char *p) { return ((unsigned long)p[0]<<24)|(p[1]<<16)|(p[2]<<8)|p[3]; }
static unsigned csum(const unsigned char *p, int n)
{
    unsigned long s = 0; int i;
    for (i = 0; i + 1 < n; i += 2) s += (p[i] << 8) | p[i+1];
    if (n & 1) s += p[n-1] << 8;
    while (s >> 16) s = (s & 0xffff) + (s >> 16);
    return ~s & 0xffff;
}

static const unsigned char MAC_ME[6] = { 0x00, 0x09, 0xbf, 0x12, 0x34, 0x56 };
static const unsigned char MAC_SRV[6] = { 2, 0, 0, 0, 0, 0xfe };
static const unsigned char MAC_PEER[6] = { 2, 0, 0, 0, 0, 0x99 };
static const unsigned char BCAST[6] = { 255, 255, 255, 255, 255, 255 };
#define IP_SRV IP4(10,0,0,1)
#define IP_LEASE IP4(10,0,0,100)
#define IP_PEER IP4(10,0,0,50)

/* ---- chip model ---- */
enum { K_ENC = 0, K_FF, K_00, K_BBA, K_CARD };

struct sim {
    int kind;
    unsigned char bk[4][32];          /* banked registers 0x00..0x1A */
    unsigned char cm[5];              /* EIE EIR ESTAT ECON2 ECON1 (0x1B..0x1F) */
    unsigned char mem[8192];
    unsigned short phy[32];
    unsigned char rdpt_l;             /* ERXRDPTL latch */
    unsigned wr;                      /* hardware RX write pointer */
    int mii_busy;
    /* SPI transaction */
    int pos, freq; unsigned char op;
    /* transmit */
    int tx_active, tx_wait, tx_delay, late_left, excess_left, stuck_left;
    /* receive faults */
    int corrupt_next, bad_status;
    /* time */
    unsigned long now_us, reset_us; int was_reset;
    int link_up;
    /* error counters (must stay 0) */
    int early, bad_bfs, wbm_into_rx, dma_unaligned, freq_violation, mac_slow, even_rdpt, ctrl_bad, erxst_nonzero, mii_misuse;
    /* observations */
    int rx_drops, rx_stored, rx_wraps, tx_delivered, tx_aborted, short_tx, sels, writes_cmds;
    unsigned char opcodes[64]; int nops;
    /* network queue */
    unsigned char pending[64][1600]; int plen[64], ph, pc;
    unsigned char last_tx[1600]; int last_tx_len;
    unsigned char txlog[16][64]; int txlog_n;
    int echo_cnt, arp_cnt, disc, req;
    int sel_refuse;
    int max_freq;                     /* above this EXI clock the chip's SO is garbage and its SI misread */
    int fast_ops;                     /* transactions at a clock above max_freq */
    int bad_phid;
};
static struct sim C;

static int sim_dummy(unsigned char bank, unsigned char a)
{
#ifdef ENC28J60_DUMMY_DATASHEET
    return bank == 2 ? a < 0x1A : bank == 3 ? (a <= 5 || a == 0x0A) : 0;
#else
    (void)bank;
    return a < 0x1A;
#endif
}
static int is_macmii(unsigned char bank, unsigned char a)
{
    return a < 0x1B && (bank == 2 ? a < 0x1A : bank == 3 ? (a <= 5 || a == 0x0A) : 0);
}
static unsigned char *reg(unsigned char a)
{
    a &= 0x1F;
    if (a >= 0x1B) return &C.cm[a - 0x1B];
    return &C.bk[C.cm[4] & 3][a];
}
#define ECON1 C.cm[4]
#define ECON2 C.cm[3]
#define ESTAT C.cm[2]
#define EIR C.cm[1]
static unsigned g16b0(int off) { return C.bk[0][off] | (C.bk[0][off + 1] << 8); }
static void s16b0(int off, unsigned v) { C.bk[0][off] = v & 0xff; C.bk[0][off + 1] = (v >> 8) & 0x1f; }
#define ERDPT g16b0(0)
#define EWRPT g16b0(2)
#define ETXST g16b0(4)
#define ETXND g16b0(6)
#define ERXST g16b0(8)
#define ERXND g16b0(10)
#define ERXRDPT g16b0(12)
#define EPKTCNT C.bk[1][0x19]

static void sim_reset(void)
{
    memset(C.bk, 0, sizeof C.bk); memset(C.cm, 0, sizeof C.cm); memset(C.phy, 0, sizeof C.phy);
    s16b0(0, 0x05FA); s16b0(8, 0x05FA); s16b0(10, 0x1FFF); s16b0(12, 0x05FA);
    C.bk[1][0x18] = 0xA1;
    C.bk[2][0x0A] = 0x00; C.bk[2][0x0B] = 0x06;
    C.bk[3][0x12] = 0x06;              /* EREVID: B7 */
    ESTAT = 0x01;                      /* errata: CLKRDY stays set through SRC */
    ECON2 = 0x80;
    C.phy[0x02] = 0x0083; C.phy[0x03] = C.bad_phid ? 0 : 0x1400; C.phy[0x14] = 0x3422;
    C.wr = 0; C.mii_busy = 0; C.tx_active = 0; C.rdpt_l = 0xFA;
}

static void model_new(int kind)
{
    memset(&C, 0, sizeof C);
    C.kind = kind;
    C.tx_delay = 2;
    C.max_freq = NIC_32MHZ;
    C.link_up = 1;
    sim_reset();
}

static void phy_status(void)
{
    C.phy[0x01] = 0x1800 | (C.link_up ? 0x0004 : 0);
    C.phy[0x11] = C.link_up ? 0x0400 : 0;
}

/* --- receive into the ring --- */
static unsigned ring_next(unsigned p) { return p == ERXND ? ERXST : ((p + 1) & 0x1fff); }
static void ring_put(unsigned *p, unsigned char v) { C.mem[*p] = v; if (*p == ERXND) C.rx_wraps++; *p = ring_next(*p); }

static int sim_rx(const unsigned char *f, int len)
{
    unsigned char fr[1700]; int wl = len, i, bcast, ucast, mcast, ok;
    unsigned bc, need, size, freesp, p, nxt, st;
    unsigned char fcon = C.bk[1][0x18];
    if (!(ECON1 & 0x04)) { C.rx_drops++; return 0; }
    memcpy(fr, f, len);
    if (wl < 60) { memset(fr + wl, 0, 60 - wl); wl = 60; }
    bcast = !memcmp(fr, BCAST, 6);
    mcast = (fr[0] & 1) && !bcast;
    {   unsigned char ma[6] = { C.bk[3][4], C.bk[3][5], C.bk[3][2], C.bk[3][3], C.bk[3][0], C.bk[3][1] };
        ucast = !memcmp(fr, ma, 6); }
    ok = !(fcon & 0x83);
    if ((fcon & 0x80) && ucast) ok = 1;
    if ((fcon & 0x01) && bcast) ok = 1;
    if ((fcon & 0x02) && mcast) ok = 1;
    if (!ok) return 0;                 /* filtered: not ours */
    bc = wl + 4;
    need = (6 + bc + 1) & ~1u;
    size = ERXND - ERXST + 1;
    freesp = (ERXRDPT + size - C.wr) % size;
    if (need > freesp || EPKTCNT == 255) { C.rx_drops++; EIR |= 0x01; return 0; }
    nxt = C.wr + need; if (nxt > ERXND) nxt -= size;
    st = C.bad_status ? 0 : 0x80;
    p = C.wr;
    {   unsigned hn = nxt;
        if (C.corrupt_next) { hn ^= 0x0123; C.corrupt_next = 0; }
        ring_put(&p, hn & 0xff); ring_put(&p, hn >> 8); }
    ring_put(&p, bc & 0xff); ring_put(&p, bc >> 8);
    ring_put(&p, st); ring_put(&p, (bcast ? 0x02 : 0) | (mcast ? 0x01 : 0));
    for (i = 0; i < wl; i++) ring_put(&p, fr[i]);
    for (i = 0; i < 4; i++) ring_put(&p, 0xC0 + i);
    C.bad_status = 0;
    C.wr = nxt;
    C.bk[0][0x0E] = nxt & 0xff; C.bk[0][0x0F] = nxt >> 8;
    EPKTCNT++; EIR |= 0x40;
    C.rx_stored++;
    return 1;
}

static void queue(const unsigned char *f, int len)
{
    int i = (C.ph + C.pc) % 64;
    if (C.pc >= 64) return;
    memcpy(C.pending[i], f, len); C.plen[i] = len; C.pc++;
}
static void deliver(void)
{
    while (C.pc) { sim_rx(C.pending[C.ph], C.plen[C.ph]); C.ph = (C.ph + 1) % 64; C.pc--; }
}

/* --- network script --- */
static int mk_udp(unsigned char *f, const unsigned char *dm, const unsigned char *sm,
                  unsigned long sip, unsigned long dip, unsigned sp, unsigned dp,
                  const unsigned char *pay, int plen)
{
    unsigned char *ip = f + 14, *u = f + 34, tmp[1600]; unsigned ck;
    memcpy(f, dm, 6); memcpy(f+6, sm, 6); p16(f+12, 0x0800);
    ip[0]=0x45; ip[1]=0; p16(ip+2, 28+plen); p16(ip+4,1); p16(ip+6,0); ip[8]=64; ip[9]=17; p16(ip+10,0);
    p32(ip+12,sip); p32(ip+16,dip); p16(ip+10, csum(ip,20));
    p16(u,sp); p16(u+2,dp); p16(u+4,8+plen); p16(u+6,0); memcpy(u+8,pay,plen);
    memcpy(tmp,ip+12,8); tmp[8]=0; tmp[9]=17; p16(tmp+10,8+plen); memcpy(tmp+12,u,8+plen);
    ck = csum(tmp, 20+plen); p16(u+6, ck ? ck : 0xffff);
    return 42 + plen;
}

static void dhcp_reply(const unsigned char *req, int type)
{
    unsigned char m[400], f[700]; int o = 240, n;
    memset(m, 0, sizeof m);
    m[0]=2; m[1]=1; m[2]=6; memcpy(m+4, req+4, 4); memcpy(m+10, req+10, 2);
    p32(m+16, IP_LEASE); memcpy(m+28, req+28, 6); p32(m+236, 0x63825363UL);
    m[o++]=53; m[o++]=1; m[o++]=type; m[o++]=54; m[o++]=4; p32(m+o, IP_SRV); o+=4;
    m[o++]=51; m[o++]=4; p32(m+o, 86400); o+=4;
    m[o++]=1; m[o++]=4; p32(m+o, 0xffffff00UL); o+=4;
    m[o++]=3; m[o++]=4; p32(m+o, IP_SRV); o+=4;
    m[o++]=255;
    n = mk_udp(f, BCAST, MAC_SRV, IP_SRV, 0xffffffffUL, 67, 68, m, o);
    queue(f, n);
}

static void net_rx(const unsigned char *f, int len)
{
    memcpy(C.last_tx, f, len); C.last_tx_len = len;
    if (C.txlog_n < 16) memcpy(C.txlog[C.txlog_n++], f, len < 64 ? len : 64);
    if (g16(f+12) == 0x0806 && g16(f+20) == 1) {
        unsigned long tpa = g32(f+38); unsigned char r[60]; const unsigned char *mac = 0;
        C.arp_cnt++;
        if (tpa == IP_SRV) mac = MAC_SRV; else if (tpa == IP_PEER) mac = MAC_PEER;
        if (!mac) return;
        memset(r, 0, 60); memcpy(r, f+6, 6); memcpy(r+6, mac, 6); p16(r+12, 0x0806);
        p16(r+14,1); p16(r+16,0x0800); r[18]=6; r[19]=4; p16(r+20,2);
        memcpy(r+22, mac, 6); p32(r+28, tpa); memcpy(r+32, f+22, 6); memcpy(r+38, f+28, 4);
        queue(r, 60);
    } else if (g16(f+12) == 0x0800 && f[23] == 17) {
        const unsigned char *u = f + 34; unsigned dp = g16(u+2);
        int ulen = g16(u+4) - 8;
        if (dp == 67) {
            const unsigned char *p = u + 8; int i, type = 0;
            for (i = 240; i < ulen;) { int c = p[i++], l; if (c == 255) break; if (!c) continue; l = p[i++]; if (c == 53) type = p[i]; i += l; }
            if (type == 1) { C.disc++; dhcp_reply(p, 2); }
            if (type == 3) { C.req++; dhcp_reply(p, 5); }
        } else if (dp == 7) {
            unsigned char r[1600]; int n;
            C.echo_cnt++;
            n = mk_udp(r, f+6, MAC_PEER, g32(f+30), g32(f+26), 7, g16(u), u+8, ulen);
            queue(r, n);
        }
    }
}

/* --- transmit --- */
static void tx_complete(void)
{
    unsigned st = ETXST, nd = ETXND, i, len = nd - st, t;
    unsigned char fr[1700], tsv[7];
    int abort = 0, late = 0;
    C.tx_active = 0;
    if (C.mem[st] != 0) C.ctrl_bad++;
    if (len > 1600) len = 0;
    for (i = 0; i < len; i++) fr[i] = C.mem[(st + 1 + i) & 0x1fff];
    if (len < 60) {
        if (((C.bk[2][2] >> 5) & 7) == 1) { memset(fr + len, 0, 60 - len); len = 60; }
        else C.short_tx++;
    }
    memset(tsv, 0, sizeof tsv);
    if (C.late_left) { C.late_left--; abort = late = 1; }
    else if (C.excess_left) { C.excess_left--; abort = 1; }
    tsv[0] = len & 0xff; tsv[1] = len >> 8;
    if (abort) {
        tsv[3] = late ? 0x20 : 0x10;
        ESTAT |= 0x02 | (late ? 0x10 : 0); EIR |= 0x02; C.tx_aborted++;
    } else {
        tsv[2] = 0x80;
        EIR |= 0x08; C.tx_delivered++;
        net_rx(fr, len);
    }
    for (t = 0; t < 7; t++) C.mem[(nd + 1 + t) & 0x1fff] = tsv[t];
    ECON1 &= ~0x08;
}

static void tx_tick(void)
{
    if (C.tx_active && !C.stuck_left && --C.tx_wait <= 0) tx_complete();
}

/* --- register write side effects --- */
static void econ1_changed(unsigned char old)
{
    unsigned char v = ECON1;
    if ((v & 0x80) && !(old & 0x80)) {            /* TXRST: transmit logic reset */
        C.tx_active = 0; ECON1 &= ~0x08;
        if (C.stuck_left) C.stuck_left--;
    }
    if ((v & 0x40) && !(old & 0x40)) C.wr = ERXST; /* RXRST: EPKTCNT kept on purpose (the driver drains it) */
    if ((ECON1 & 0x08) && !(old & 0x08)) {
        if (ECON1 & 0x80) ECON1 &= ~0x08;
        else {
            if (ETXST != ENC28J60_TXST || ETXND < ETXST || ETXND - ETXST > 1514) C.ctrl_bad++;
            C.tx_active = 1; C.tx_wait = C.tx_delay;
        }
    }
}

static void reg_write(unsigned char a, unsigned char v, int how)   /* how: 0 WCR, 1 BFS, 2 BFC */
{
    unsigned char b = ECON1 & 3, *r = reg(a), old = *r, nv;
    a &= 0x1F;
    if (how && is_macmii(b, a)) { C.bad_bfs++; return; }
    nv = how == 0 ? v : how == 1 ? (old | v) : (old & ~v);
    if (a >= 0x1B) {
        if (a == 0x1D) {                         /* ESTAT: only clears (BFC) of TXABRT/LATECOL/BUFER */
            if (how == 2) ESTAT &= ~(v & 0x52);
            return;
        }
        if (a == 0x1C) {                         /* EIR: PKTIF/LINKIF read-only */
            EIR = (nv & ~0x50) | (old & 0x50);
            if (how != 2) EIR = old | (v & 0x2b);
            return;
        }
        if (a == 0x1E) {                         /* ECON2: PKTDEC strobe */
            if (nv & 0x40) { if (EPKTCNT) EPKTCNT--; if (!EPKTCNT) EIR &= ~0x40; }
            ECON2 = nv & ~0x40;
            return;
        }
        *r = nv;
        if (a == 0x1F) econ1_changed(old);
        return;
    }
    if (b == 0) {
        if (a == 0x0E || a == 0x0F) return;      /* ERXWRPT read-only */
        if (a == 0x0C) { C.rdpt_l = nv; return; }
        if (a == 0x0D) {
            unsigned p = C.rdpt_l | ((nv & 0x1f) << 8);
            if (!(p & 1)) C.even_rdpt++;
            s16b0(12, p);
            return;
        }
        *r = nv;
        if (a >= 0x08 && a <= 0x0B) { C.wr = 0; if (a == 0x0B && ERXST != 0) C.erxst_nonzero++; }
        return;
    }
    if (b == 1 && a == 0x19) return;             /* EPKTCNT read-only */
    if (b == 2) {
        *r = nv;
        if (a == 0x12 && (nv & 1)) {             /* MICMD.MIIRD */
            unsigned ra = C.bk[2][0x14] & 0x1f;
            if (C.mii_busy) C.mii_misuse++;
            phy_status();
            C.bk[2][0x18] = C.phy[ra] & 0xff; C.bk[2][0x19] = C.phy[ra] >> 8;
            C.mii_busy = 2;
        }
        if (a == 0x17) {                         /* MIWRH: start the PHY write */
            unsigned ra = C.bk[2][0x14] & 0x1f;
            if (C.mii_busy || (C.bk[2][0x12] & 1)) C.mii_misuse++;
            if (ra != 0x01 && ra != 0x11 && ra != 0x02 && ra != 0x03)
                C.phy[ra] = C.bk[2][0x16] | (nv << 8);
            C.mii_busy = 2;
        }
        return;
    }
    if (b == 3 && (a == 0x0A || a == 0x12)) return;  /* MISTAT, EREVID read-only */
    *r = nv;
}

static unsigned char reg_read(unsigned char a)
{
    unsigned char b = ECON1 & 3;
    a &= 0x1F;
    if (b == 3 && a == 0x0A && a < 0x1B) {       /* MISTAT */
        unsigned char v = C.mii_busy ? 1 : 0;
        if (C.mii_busy) C.mii_busy--;
        return v;
    }
    return *reg(a);
}

/* --- SPI byte --- */
static unsigned char xfer_ok(unsigned char d);
static unsigned char xfer(unsigned char d)
{
    if (C.kind == K_ENC && C.freq > C.max_freq) {   /* too fast: commands lost, read data shifted by a bit */
        unsigned char o = 0;
        if (C.pos == 0) C.fast_ops++;
        C.pos++;
        o = (unsigned char)((C.mem[C.pos & 0x1fff] >> 1) | 0x80);
        (void)d;
        return o;
    }
    return xfer_ok(d);
}
static unsigned char xfer_ok(unsigned char d)
{
    unsigned char out = 0, b = ECON1 & 3, a;
    if (C.kind != K_ENC) {
        if (C.pos == 0) { if (C.nops < 64) C.opcodes[C.nops++] = d;
            if ((d >= 0x40 && d <= 0xBF) || d == 0xFF) C.writes_cmds++; }
        if (C.kind == K_FF) out = 0xFF;
        if (C.kind == K_BBA || C.kind == K_CARD) {
            static const unsigned char bba[4] = { 4, 2, 2, 0 }, card[4] = { 0, 0, 0, 0x10 };
            out = C.kind == K_CARD ? 0xFF : 0x00;
            if (C.opcodes[C.nops - 1] == 0 && C.pos >= 2 && C.pos < 6) out = (C.kind == K_BBA ? bba : card)[C.pos - 2];
        }
        C.pos++;
        return out;
    }
    if (C.pos == 0) {
        C.op = d;
        if (C.was_reset && C.now_us < C.reset_us + 1000 && d != 0xFF) C.early++;
        if (d == 0xFF) { sim_reset(); C.was_reset = 1; C.reset_us = C.now_us; if (C.freq != NIC_1MHZ) C.ctrl_bad++; }
        C.pos++;
        return 0;
    }
    a = C.op & 0x1F;
    switch (C.op >> 5) {
    case 1:                                       /* RBM (0x3A) */
        if (C.op == 0x3A) {
            unsigned p = ERDPT;
            out = C.mem[p];
            if (ECON2 & 0x80) s16b0(0, p == ERXND ? ERXST : ((p + 1) & 0x1fff));
        }
        break;
    case 0:                                       /* RCR */
        if (is_macmii(b, a) && C.freq < NIC_8MHZ && C.freq != NIC_1MHZ) C.mac_slow++;   /* 1 MHz: the EXI ID read */
        {
            int idx = C.pos - 1;
            if (sim_dummy(b, a)) { if (idx == 0) { out = 0x5A; break; } idx--; }
            out = idx == 0 ? reg_read(a) : *reg((unsigned char)((a + idx) & 0x1F));
        }
        break;
    case 2: case 4: case 5:                       /* WCR BFS BFC */
        if (C.pos == 1) {
            if (is_macmii(b, a) && C.freq < NIC_8MHZ) C.mac_slow++;
            reg_write(a, d, (C.op >> 5) == 2 ? 0 : (C.op >> 5) == 4 ? 1 : 2);
        }
        break;
    case 3:                                       /* WBM (0x7A) */
        if (C.op == 0x7A) {
            unsigned p = EWRPT;
            if (p >= ERXST && p <= ERXND) C.wbm_into_rx++;
            C.mem[p] = d;
            if (ECON2 & 0x80) s16b0(2, (p + 1) & 0x1fff);
        }
        break;
    default: break;
    }
    C.pos++;
    return out;
}

/* ---- fake nic_port ---- */
static int x_select(void *c, int ch, int dev, int freq)
{
    (void)c; (void)ch; (void)dev;
    if (C.sel_refuse) return -1;
    C.sels++;
    C.freq = freq; C.pos = 0;
    tx_tick();
    return 0;
}
static void x_deselect(void *c, int ch) { (void)c; (void)ch; C.pos = 0; deliver(); }
static void x_imm_write(void *c, int ch, sdnet_u32 d, int len)
{
    int i; (void)c; (void)ch;
    for (i = 0; i < len; i++) xfer((unsigned char)(d >> (24 - 8 * i)));
}
static sdnet_u32 x_imm_read(void *c, int ch, int len)
{
    sdnet_u32 v = 0; int i; (void)c; (void)ch;
    for (i = 0; i < len; i++) v |= (sdnet_u32)xfer(0) << (24 - 8 * i);
    return v;
}
static void dma_check(const void *b, sdnet_u32 n) { if (((size_t)b & 31) || (n & 31) || !n) C.dma_unaligned++; }
static void x_dma_write(void *c, int ch, const void *b, sdnet_u32 n)
{
    sdnet_u32 i; (void)c; (void)ch; dma_check(b, n);
    for (i = 0; i < n; i++) xfer(((const unsigned char *)b)[i]);
}
static void x_dma_read(void *c, int ch, void *b, sdnet_u32 n)
{
    sdnet_u32 i; (void)c; (void)ch; dma_check(b, n);
    for (i = 0; i < n; i++) ((unsigned char *)b)[i] = xfer(0);
}
static void x_delay(void *c, sdnet_u32 us) { (void)c; C.now_us += us; }

static const struct nic_port_ops OPS_IMM = { x_select, x_deselect, x_imm_write, x_imm_read, 0, 0, 0, 0, x_delay };
static const struct nic_port_ops OPS_DMA = { x_select, x_deselect, x_imm_write, x_imm_read, x_dma_write, x_dma_read, 0, 0, x_delay };

static struct nic_port port_of(const struct nic_port_ops *ops)
{
    struct nic_port p;
    p.ops = ops; p.ctx = 0; p.ch = 2; p.dev = 0; p.freq = NIC_32MHZ;   /* Serial Port 2: Swiss's 32 MHz */
    return p;
}

static sdnet_u32 clk(void *c) { (void)c; return (sdnet_u32)(C.now_us / 1000); }

static struct enc28j60 E __attribute__((aligned(32)));
static struct sdnet S;

static void check_clean(void)
{
    CHECK(C.early == 0); CHECK(C.bad_bfs == 0); CHECK(C.wbm_into_rx == 0); CHECK(C.dma_unaligned == 0);
    CHECK(C.mac_slow == 0); CHECK(C.even_rdpt == 0); CHECK(C.ctrl_bad == 0);
    CHECK(C.erxst_nonzero == 0); CHECK(C.mii_misuse == 0); CHECK(C.short_tx == 0);
}

static void up(const struct nic_port_ops *ops)
{
    struct nic_port p = port_of(ops);
    memset(&E, 0, sizeof E);
    CHECK(enc28j60_init(&E, &p, MAC_ME) == ENC28J60_OK);
}

/* ---- tests ---- */
static void test_probe(void)
{
    struct nic_port p = port_of(&OPS_IMM);
    static const int kinds[4] = { K_FF, K_00, K_BBA, K_CARD };
    int i;
    printf("-- probe\n");
    model_new(K_ENC);
    {   sdnet_u32 id;                            /* EXI ID of a freshly reset chip (libogc2: 0xFA050000) */
        x_select(0, 2, 0, NIC_1MHZ); x_imm_write(0, 2, 0, 2); id = x_imm_read(0, 2, 4); x_deselect(0, 2);
#ifdef ENC28J60_DUMMY_DATASHEET
        CHECK(id == 0x05000000u);
#else
        CHECK(id == 0xFA050000u);
#endif
    }
    CHECK(enc28j60_probe(&p) == NIC_ENC28J60);
    CHECK((ECON1 & 3) == 0);
    ECON1 = 2;                                    /* left in bank 2 by a previous owner: restored */
    CHECK(enc28j60_probe(&p) == NIC_ENC28J60);
    CHECK((ECON1 & 3) == 2);
    ECON1 = 3;
    CHECK(enc28j60_probe(&p) == NIC_ENC28J60);
    CHECK((ECON1 & 3) == 3);
    C.bk[3][0x12] = 0x00;                          /* EREVID 0: not plausible */
    ECON1 = 0;
    CHECK(enc28j60_probe(&p) == NIC_NONE);
    CHECK((ECON1 & 3) == 0);
    check_clean();
    /* warm: after our init and some traffic */
    model_new(K_ENC);
    up(&OPS_DMA);
    CHECK(enc28j60_probe(&p) == NIC_ENC28J60);
    CHECK((ECON1 & 3) == E.io.bank);
    for (i = 0; i < 4; i++) {
        model_new(kinds[i]);
        CHECK(enc28j60_probe(&p) == NIC_NONE);
        CHECK(C.writes_cmds == 0);                 /* identified before any write */
        CHECK(C.nops <= 16);
    }
    model_new(K_ENC); C.sel_refuse = 1;
    CHECK(enc28j60_probe(&p) == NIC_NONE);
    p.ops = 0;
    CHECK(enc28j60_probe(&p) == NIC_NONE);
}

static void test_init(void)
{
    struct nic_port p = port_of(&OPS_IMM);
    int rc, steps = 0, pend = 0, maxsel = 0;
    printf("-- init\n");
    model_new(K_ENC);
    up(&OPS_IMM);
    CHECK(E.up && E.rev == 0x06 && E.phid1 == 0x0083 && E.phid2 == 0x1400);
    CHECK(C.was_reset);
    CHECK(ERXST == 0 && ERXND == ENC28J60_RXND && ERXRDPT == ENC28J60_RXND && ERDPT == 0);
    CHECK(ETXST == ENC28J60_TXST && EWRPT == ENC28J60_TXST);
    CHECK(C.bk[1][0x18] == 0xA1);
    CHECK(C.bk[2][0x00] == 0x01 && C.bk[2][0x02] == 0x32 && C.bk[2][0x03] == 0x40 && C.bk[2][0x04] == 0x12);
    CHECK(C.bk[2][0x06] == 0x12 && C.bk[2][0x07] == 0x0C && C.bk[2][0x0A] == 0xEE && C.bk[2][0x0B] == 0x05);
    CHECK(C.bk[3][4] == MAC_ME[0] && C.bk[3][5] == MAC_ME[1] && C.bk[3][2] == MAC_ME[2] &&
          C.bk[3][3] == MAC_ME[3] && C.bk[3][0] == MAC_ME[4] && C.bk[3][1] == MAC_ME[5]);
    CHECK(C.phy[0x00] == 0x0000 && C.phy[0x10] == 0x0100 && C.phy[0x14] == 0x3476);
    CHECK((ECON1 & 0x04) && (ECON2 & 0x80) && C.cm[0] == 0);
    CHECK((ECON1 & 3) == 1);                       /* parked in bank 1 */
    CHECK(enc28j60_alive(&E) == 1);
    { unsigned char keep = ECON1; ECON1 &= (unsigned char)~0x04; CHECK(enc28j60_alive(&E) == 0); ECON1 = keep; CHECK(enc28j60_alive(&E) == 1); }   /* a chip reset clears RXEN: the health check says so */
    check_clean();
    /* full duplex */
    model_new(K_ENC);
    memset(&E, 0, sizeof E); E.full_duplex = 1;
    CHECK(enc28j60_init(&E, &p, MAC_ME) == ENC28J60_OK);
    CHECK(E.full_duplex == 1 && C.bk[2][0x02] == 0x33 && C.bk[2][0x00] == 0x0D && C.bk[2][0x03] == 0x00);
    CHECK(C.bk[2][0x04] == 0x15 && C.phy[0x00] == 0x0100 && C.phy[0x10] == 0x0000);
    /* parameters */
    CHECK(enc28j60_init(&E, &p, 0) == ENC28J60_E_PARAM);
    CHECK(enc28j60_send(&E, MAC_ME, 20) == ENC28J60_E_PARAM);      /* not up after the failed init */
    /* no chip / wrong chip */
    model_new(K_FF); memset(&E, 0, sizeof E);
    CHECK(enc28j60_init(&E, &p, MAC_ME) < 0);
    model_new(K_00); memset(&E, 0, sizeof E);
    CHECK(enc28j60_init(&E, &p, MAC_ME) < 0);
    model_new(K_ENC); C.bad_phid = 1; memset(&E, 0, sizeof E);
    CHECK(enc28j60_init(&E, &p, MAC_ME) == ENC28J60_E_NODEV);
    model_new(K_ENC); C.sel_refuse = 1; memset(&E, 0, sizeof E);
    CHECK(enc28j60_init(&E, &p, MAC_ME) == ENC28J60_E_SELECT);
    /* non-blocking: per-step EXI work bounded, reset wait spans >= 1 ms of the caller's clock */
    model_new(K_ENC); memset(&E, 0, sizeof E);
    CHECK(enc28j60_init_begin(&E, &p, MAC_ME) == ENC28J60_OK);
    CHECK(C.sels == 0);
    for (;;) {
        int s0 = C.sels; unsigned long t0 = C.now_us;
        rc = enc28j60_init_step(&E, clk(0));
        if (C.sels - s0 > maxsel) maxsel = C.sels - s0;
        CHECK(C.now_us - t0 < 1000);               /* never spins 1 ms inside a step */
        steps++;
        if (rc != ENC28J60_PENDING || steps > 50) break;
        pend++;
        C.now_us += 250;                           /* caller: a quarter ms between calls */
    }
    CHECK(rc == ENC28J60_OK && pend >= 3 && maxsel <= 120);
    check_clean();
    printf("   non-blocking init: %d steps, at most %d EXI selects per step\n", steps, maxsel);
}

static void test_link(void)
{
    printf("-- link\n");
    model_new(K_ENC); C.link_up = 0;
    up(&OPS_IMM);
    CHECK(enc28j60_link(&E) == 0 && E.link == 0);
    C.link_up = 1;
    CHECK(enc28j60_link(&E) == 1 && E.link == 1);
    C.link_up = 0;
    CHECK(enc28j60_link(&E) == 0);
    check_clean();
}

static void run_poll(int ms)
{
    int i;
    for (i = 0; i < ms; i++) { sdnet_poll(&S); C.now_us += 1000; }
}

static void scenario(const char *name, const struct nic_port_ops *ops)
{
    static const int sizes[] = { 1, 2, 17, 18, 31, 32, 33, 63, 64, 65, 100, 255, 256, 511, 512, 513,
                                 1000, 1023, 1024, 1025, 1399, 1400 };
    struct sdnet_nic nic;
    unsigned char pay[1500], rx[1500];
    sdnet_u32 sip; sdnet_u16 sp;
    int sock, i, n, ok = 0, wraps0;

    printf("-- %s\n", name);
    model_new(K_ENC);
    up(ops);
    CHECK(enc28j60_link(&E) == 1);
    enc28j60_make_nic(&E, &nic);
    CHECK(memcmp(nic.mac, MAC_ME, 6) == 0 && nic.ctx == &E);
    sdnet_init(&S, &nic, clk, 0);
    sdnet_dhcp_start(&S);
    run_poll(100);
    CHECK(sdnet_dhcp_state(&S) == SDNET_DHCP_BOUND);
    CHECK(S.ip == IP_LEASE && S.gw == IP_SRV);
    CHECK(C.disc >= 1 && C.req >= 1);
    sock = sdnet_bind(&S, 7777, 0, 0);
    CHECK(sock >= 0);
    for (i = 0; i < 1500; i++) pay[i] = (unsigned char)(i * 7 + 1);
    n = sdnet_sendto(&S, sock, IP_PEER, 7, pay, 20);
    CHECK(n == SDNET_E_ARP);
    run_poll(5);
    CHECK(sdnet_arp_lookup(&S, IP_PEER, rx) == 1);
    for (i = 0; i < (int)(sizeof sizes / sizeof sizes[0]); i++) {
        int tries = 0, got = 0;
        pay[0] = (unsigned char)i;
        n = sdnet_sendto(&S, sock, IP_PEER, 7, pay, sizes[i]);
        CHECK(n == sizes[i]);
        run_poll(3);
        while (sdnet_pending(&S, sock) && tries++ < 8) {
            n = sdnet_recvfrom(&S, sock, rx, sizeof rx, &sip, &sp);
            if (n == sizes[i] && !memcmp(rx, pay, n) && sip == IP_PEER && sp == 7) got = 1;
        }
        if (!got) printf("   echo of %d bytes missing\n", sizes[i]);
        ok += got;
    }
    CHECK(ok == (int)(sizeof sizes / sizeof sizes[0]));
    /* many frames: the RX ring wraps many times */
    wraps0 = C.rx_wraps; ok = 0;
    for (i = 0; i < 300; i++) {
        int len = 200 + (i * 37) % 1200;
        pay[0] = (unsigned char)i; pay[1] = (unsigned char)(i >> 8);
        if (sdnet_sendto(&S, sock, IP_PEER, 7, pay, len) != len) continue;
        run_poll(2);
        while (sdnet_pending(&S, sock)) {
            n = sdnet_recvfrom(&S, sock, rx, sizeof rx, &sip, &sp);
            if (n == len && !memcmp(rx, pay, n)) ok++;
        }
    }
    if (ok != 300) printf("   %d of 300\n", ok);
    CHECK(ok == 300);
    CHECK(C.rx_wraps - wraps0 >= 20);
    CHECK(E.st.rx_resync == 0 && E.st.rx_errors == 0 && E.st.tx_aborts == 0 && C.rx_drops == 0);
    CHECK(EPKTCNT == 0);
    check_clean();
    printf("   rx frames %u, tx frames %u, ring wraps %d\n", (unsigned)E.st.rx_frames, (unsigned)E.st.tx_frames, C.rx_wraps);
}

static int mkframe(unsigned char *f, const unsigned char *dst, int len, int seq)
{
    int i;
    memcpy(f, dst, 6); memcpy(f + 6, MAC_PEER, 6); p16(f + 12, 0x88B5);
    for (i = 14; i < len; i++) f[i] = (unsigned char)(seq * 13 + i);
    f[14] = (unsigned char)seq;
    return len;
}

static void test_ring(const struct nic_port_ops *ops)
{
    unsigned char f[1700], buf[1700];
    int i, n, stored, got, seq;
    printf("-- ring full / resync / oversize (%s)\n", ops == &OPS_DMA ? "dma" : "imm");
    model_new(K_ENC);
    up(ops);
    /* filters: not ours / multicast are dropped by the chip, broadcast kept */
    {   unsigned char other[6] = { 2, 0, 0, 0, 0, 0x33 }, mc[6] = { 1, 0, 0x5e, 0, 0, 1 };
        n = C.rx_stored;
        sim_rx(f, mkframe(f, other, 100, 1));
        sim_rx(f, mkframe(f, mc, 100, 1));
        CHECK(C.rx_stored == n);
        sim_rx(f, mkframe(f, BCAST, 100, 1));
        CHECK(C.rx_stored == n + 1);
        CHECK(enc28j60_recv(&E, buf, sizeof buf) == 100 && buf[14] == 1);
    }
    /* ring full: the chip drops, the driver gets every stored frame intact, then traffic resumes */
    stored = 0;
    for (i = 0; i < 20; i++) stored += sim_rx(f, mkframe(f, MAC_ME, 1000, 10 + i));
    CHECK(stored >= 5 && stored < 20 && C.rx_drops > 0 && (EIR & 1));
    got = 0; seq = 10;
    while ((n = enc28j60_recv(&E, buf, sizeof buf)) > 0) {
        mkframe(f, MAC_ME, 1000, seq);
        if (n == 1000 && !memcmp(buf, f, 1000)) got++;
        seq++;
    }
    CHECK(n == 0 && got == stored && E.st.rx_overflow >= 1 && !(EIR & 1) && EPKTCNT == 0);
    for (i = 0; i < 3; i++) sim_rx(f, mkframe(f, MAC_ME, 300, 40 + i));
    for (i = 0; i < 3; i++) CHECK(enc28j60_recv(&E, buf, sizeof buf) == 300 && buf[14] == 40 + i);
    /* tiny frames: many in the ring at once (EPKTCNT > 1), each 60 bytes on the wire */
    for (i = 0; i < 80; i++) sim_rx(f, mkframe(f, MAC_ME, 20, i));
    CHECK(EPKTCNT == 80);
    for (i = 0; i < 80; i++) { n = enc28j60_recv(&E, buf, sizeof buf); CHECK(n == 60 && buf[14] == i); }
    CHECK(enc28j60_recv(&E, buf, sizeof buf) == 0);
    /* corrupt next-packet pointer: resync, later frames fine */
    sim_rx(f, mkframe(f, MAC_ME, 200, 50));
    C.corrupt_next = 1; sim_rx(f, mkframe(f, MAC_ME, 200, 51));
    sim_rx(f, mkframe(f, MAC_ME, 200, 52));
    CHECK(enc28j60_recv(&E, buf, sizeof buf) == 200 && buf[14] == 50);
    CHECK(enc28j60_recv(&E, buf, sizeof buf) == ENC28J60_E_RING);
    CHECK(E.st.rx_resync == 1 && EPKTCNT == 0 && E.next == 0 && ERDPT == 0 && (ECON1 & 0x04));
    CHECK(enc28j60_recv(&E, buf, sizeof buf) == 0);
    for (i = 0; i < 4; i++) sim_rx(f, mkframe(f, MAC_ME, 500, 60 + i));
    for (i = 0; i < 4; i++) CHECK(enc28j60_recv(&E, buf, sizeof buf) == 500 && buf[14] == 60 + i);
    /* oversize frames are skipped inside one call; max is never overrun */
    sim_rx(f, mkframe(f, MAC_ME, 1600, 70));
    sim_rx(f, mkframe(f, MAC_ME, 400, 71));
    n = enc28j60_recv(&E, buf, sizeof buf);
    CHECK(n == 400 && buf[14] == 71 && E.st.rx_dropped_big == 1);
    sim_rx(f, mkframe(f, MAC_ME, 200, 72));
    sim_rx(f, mkframe(f, MAC_ME, 99, 73));
    memset(buf, 0xEE, sizeof buf);
    n = enc28j60_recv(&E, buf, 100);
    CHECK(n == 99 && buf[14] == 73 && E.st.rx_dropped_big == 2);
    for (i = 100; i < (int)sizeof buf; i++) if (buf[i] != 0xEE) break;
    CHECK(i == (int)sizeof buf);
    /* bad receive status (RSV bit 23 clear): dropped, counted */
    C.bad_status = 1; sim_rx(f, mkframe(f, MAC_ME, 300, 80));
    sim_rx(f, mkframe(f, MAC_ME, 300, 81));
    CHECK(enc28j60_recv(&E, buf, sizeof buf) == 300 && buf[14] == 81 && E.st.rx_errors == 1);
    /* a run of more bad frames than one call skips: 0 now, the good one next */
    for (i = 0; i < ENC28J60_RX_SKIP_MAX + 2; i++) { C.bad_status = 1; sim_rx(f, mkframe(f, MAC_ME, 100, 90)); }
    sim_rx(f, mkframe(f, MAC_ME, 64, 91));
    CHECK(enc28j60_recv(&E, buf, sizeof buf) == 0);
    CHECK(enc28j60_recv(&E, buf, sizeof buf) == 64 && buf[14] == 91);
    CHECK(E.st.rx_resync == 1);
    /* select refused */
    C.sel_refuse = 1;
    CHECK(enc28j60_recv(&E, buf, sizeof buf) == ENC28J60_E_SELECT);
    CHECK(enc28j60_send(&E, f, 60) == ENC28J60_E_SELECT);
    C.sel_refuse = 0;
    CHECK(enc28j60_recv(&E, buf, sizeof buf) == 0);
    check_clean();
}

static void test_tx(const struct nic_port_ops *ops)
{
    unsigned char a[200], b[200];
    printf("-- tx errors (%s)\n", ops == &OPS_DMA ? "dma" : "imm");
    model_new(K_ENC);
    up(ops);
    mkframe(a, MAC_PEER, 120, 1); mkframe(b, MAC_PEER, 33, 2);
    CHECK(enc28j60_send(&E, a, 13) == ENC28J60_E_PARAM);
    CHECK(enc28j60_send(&E, a, 1515) == ENC28J60_E_PARAM);
    /* plain: short frame is padded by the chip */
    CHECK(enc28j60_send(&E, b, 33) == 0);
    CHECK(enc28j60_tx_done(&E) == 0);
    CHECK(C.tx_delivered == 1 && C.last_tx_len == 60 && !memcmp(C.last_tx, b, 33));
    /* late collision: retried once, delivered, then the next frame */
    C.txlog_n = 0;
    C.late_left = 1;
    CHECK(enc28j60_send(&E, a, 120) == 0);
    CHECK(enc28j60_send(&E, b, 33) == 0);
    CHECK(enc28j60_tx_done(&E) == 0);
    CHECK(E.st.tx_aborts == 1 && E.st.tx_latecol == 1 && E.st.tx_retries == 1);
    CHECK(C.txlog_n == 2 && C.txlog[0][14] == 1 && C.txlog[1][14] == 2);
    /* late collisions beyond the retry budget: frame given up, next one goes */
    C.txlog_n = 0;
    C.late_left = 1 + ENC28J60_TX_RETRIES;
    CHECK(enc28j60_send(&E, a, 120) == 0);
    CHECK(enc28j60_send(&E, b, 33) == 0);
    CHECK(enc28j60_tx_done(&E) == 0);
    CHECK(E.st.tx_aborts == 2 + ENC28J60_TX_RETRIES && E.st.tx_retries == 1 + ENC28J60_TX_RETRIES);
    CHECK(C.txlog_n == 1 && C.txlog[0][14] == 2);
    /* excessive collisions: abort, no retry */
    C.txlog_n = 0;
    C.excess_left = 1;
    CHECK(enc28j60_send(&E, a, 120) == 0);
    CHECK(enc28j60_send(&E, b, 33) == 0);
    CHECK(enc28j60_tx_done(&E) == 0);
    CHECK(E.st.tx_aborts == 3 + ENC28J60_TX_RETRIES && E.st.tx_latecol == 2 + ENC28J60_TX_RETRIES);
    CHECK(C.txlog_n == 1 && C.txlog[0][14] == 2 && !(ESTAT & 0x12));
    /* stuck TXRTS (errata): busy a few times, then the transmit logic is reset */
    C.txlog_n = 0;
    C.stuck_left = 1;
    CHECK(enc28j60_send(&E, a, 120) == 0);
    {   int i, busy = 0;
        for (i = 0; i < ENC28J60_TX_STUCK_CALLS - 1; i++) busy += enc28j60_send(&E, b, 33) == ENC28J60_E_BUSY;
        CHECK(busy == ENC28J60_TX_STUCK_CALLS - 1 && E.st.tx_busy == (sdnet_u32)busy);
    }
    CHECK(enc28j60_send(&E, b, 33) == 0);
    CHECK(enc28j60_tx_done(&E) == 0);
    CHECK(C.txlog_n == 1 && C.txlog[0][14] == 2);
    /* receive still fine after TSV reads moved ERDPT */
    {   unsigned char f[300], buf[300];
        sim_rx(f, mkframe(f, MAC_ME, 300, 5));
        CHECK(enc28j60_recv(&E, buf, sizeof buf) == 300 && buf[14] == 5);
    }
    /* a large frame through DMA + immediate tail */
    {   unsigned char big[1514]; int i;
        for (i = 0; i < 1514; i++) big[i] = (unsigned char)(i ^ 0x5A);
        memcpy(big, MAC_PEER, 6);
        CHECK(enc28j60_send(&E, big, 1514) == 0 && enc28j60_tx_done(&E) == 0);
        CHECK(C.last_tx_len == 1514 && !memcmp(C.last_tx, big, 1514));
    }
    check_clean();
}

static void test_speed(void)
{
    struct nic_port p = port_of(&OPS_IMM);
    int m;
    printf("-- EXI clock ladder\n");
    model_new(K_ENC);
    p.freq = NIC_1MHZ;                             /* probe ignores the caller's value and starts at Swiss's */
    CHECK(enc28j60_probe(&p) == NIC_ENC28J60 && p.freq == NIC_32MHZ);
    p.ch = 0; p.dev = 2;
    CHECK(enc28j60_probe(&p) == NIC_ENC28J60 && p.freq == NIC_16MHZ);
    CHECK(enc28j60_place_freq(0, 2) == NIC_16MHZ && enc28j60_place_freq(2, 0) == NIC_32MHZ &&
          enc28j60_place_freq(1, 0) == NIC_32MHZ && enc28j60_place_freq(0, 0) == NIC_32MHZ);
    for (m = NIC_16MHZ; m >= NIC_4MHZ; m--) {
        p = port_of(&OPS_IMM);
        model_new(K_ENC); C.max_freq = m;
        if (m >= NIC_8MHZ) {
            CHECK(enc28j60_probe(&p) == NIC_ENC28J60 && p.freq == m);
            CHECK((ECON1 & 3) == 0);
        } else
            CHECK(enc28j60_probe(&p) == NIC_NONE);
    }
    /* init at a clock the chip does not take: steps down from the reset, working clock in E.port.freq */
    for (m = NIC_16MHZ; m >= NIC_8MHZ; m--) {
        p = port_of(&OPS_DMA);
        model_new(K_ENC); C.max_freq = m;
        memset(&E, 0, sizeof E);
        {   int rc = enc28j60_init(&E, &p, MAC_ME); if (rc) printf("   init rc %d freq %d\n", rc, E.io.freq);
        CHECK(rc == ENC28J60_OK && E.port.freq == m && E.io.freq == m); }
        {   unsigned char f[400], buf[400];
            int fo = C.fast_ops;
            sim_rx(f, mkframe(f, MAC_ME, 300, 9));
            CHECK(enc28j60_recv(&E, buf, sizeof buf) == 300 && buf[14] == 9);
            CHECK(enc28j60_send(&E, f, 300) == 0 && enc28j60_tx_done(&E) == 0 && C.tx_delivered == 1);
            CHECK(C.fast_ops == fo);               /* nothing at the failed clock after init */
        }
    }
    p = port_of(&OPS_IMM);
    model_new(K_ENC); C.max_freq = NIC_4MHZ; memset(&E, 0, sizeof E);
    CHECK(enc28j60_init(&E, &p, MAC_ME) < 0);
}

int main(void)
{
    test_probe();
    test_init();
    test_link();
    scenario("imm only", &OPS_IMM);
    scenario("dma + imm tail", &OPS_DMA);
    test_ring(&OPS_IMM);
    test_ring(&OPS_DMA);
    test_tx(&OPS_IMM);
    test_tx(&OPS_DMA);
    test_speed();
    printf("%d checks, %d failures\n", g_checks, g_fail);
    return g_fail != 0;
}

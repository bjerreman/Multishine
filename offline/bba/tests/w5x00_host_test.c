/* Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only */
/* Host test for nic_w5x00.c: a simulated W5500 / W6100 (SPI frame decoder, common + socket register files,
   socket 0 RX/TX buffers with real offset wraparound, MACRAW length headers, OPEN/SEND/RECV, MAC filter,
   chip locks) behind a fake nic_port, in front of a scripted network (DHCP server, ARP, UDP echo), with the
   real sdnet on top.  Also fake "other" devices on the port (BBA, empty port) for the probe. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <unistd.h>
#include "../nic_w5x00.h"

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

static const unsigned char MAC_ME[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
static const unsigned char MAC_SRV[6] = { 2, 0, 0, 0, 0, 0xfe };
static const unsigned char MAC_PEER[6] = { 2, 0, 0, 0, 0, 0x99 };
static const unsigned char MAC_BC[6] = { 255, 255, 255, 255, 255, 255 };
#define IP_SRV IP4(10,0,0,1)
#define IP_LEASE IP4(10,0,0,100)
#define IP_PEER IP4(10,0,0,50)

/* ---- chip model ---- */
enum { DEV_CHIP = 0, DEV_ZERO, DEV_FF, DEV_BBA, DEV_NOSEL };

struct soff {                                   /* socket register offsets of the model */
    unsigned mr, cr, ir, irclr, sr, rxsz, txsz, tx_fsr, tx_rd, tx_wr, rx_rsr, rx_rd, rx_wr;
    unsigned proto_macraw;
};
static const struct soff S55 = { 0x00, 0x01, 0x02, 0x02, 0x03, 0x1E, 0x1F, 0x20, 0x22, 0x24, 0x26, 0x28, 0x2A, 0x04 };
static const struct soff S61 = { 0x00, 0x10, 0x20, 0x28, 0x30, 0x220, 0x200, 0x204, 0x208, 0x20C, 0x224, 0x228, 0x22C, 0x07 };

struct chip {
    int mode, kind;
    const struct soff *so;
    unsigned char com[0x4200];
    unsigned char sreg[8][0x240];
    unsigned char txb[16384], rxb[16384];
    unsigned rxsize, txsize;
    unsigned rx_wr, rx_rdc, tx_rd;              /* chip-internal pointers (rx_rdc = RX_RD as of the last RECV) */
    unsigned ptr0;                              /* pointer value after OPEN (to test 16-bit wrap) */
    int open, link;
    /* frame decoder */
    int selected, pos, blk, wr, om, ndata; unsigned addr;
    int freq, fmax;                             /* reads garbled while freq > fmax */
    /* behaviour */
    int reset_reads, reset_left, resets, reset_never;
    int chp, net, phy;                          /* W6100 lock states (1 = unlocked) */
    int cr_busy_cfg, cr_left; unsigned char cr_last;
    int sendok_delay, sendok_left, sendok_never, inflight;
    int drop_when_full;
    /* counters */
    int errors, send_overlap, short_tx, filtered, rx_overflow, dma_bad, dma_calls, selects, bytes_out;
    int bba_tx;                                 /* fake BBA: transactions seen */
    unsigned char ch, dev;
    unsigned long now_us;
    /* network side */
    unsigned char pending[64][1600]; int plen[64], ph, pc;
    int echo_cnt, arp_cnt, disc, req, burst;
    unsigned char cap[128][1600]; int caplen[128], capn, capture;
};
static struct chip C;

static unsigned s16(int s, unsigned off) { return (C.sreg[s][off] << 8) | C.sreg[s][off + 1]; }
static void s16w(int s, unsigned off, unsigned v) { C.sreg[s][off] = (unsigned char)(v >> 8); C.sreg[s][off + 1] = (unsigned char)v; }
static const unsigned char *own_mac(void) { return C.kind == NIC_W6100 ? C.com + 0x4120 : C.com + 0x0009; }

static void chip_regs_default(void)
{
    int s;
    memset(C.com, 0, sizeof C.com);
    memset(C.sreg, 0, sizeof C.sreg);
    for (s = 0; s < 8; s++) {
        C.sreg[s][C.so->rxsz] = 2; C.sreg[s][C.so->txsz] = 2;     /* power-on: 2 KB per socket */
        if (C.kind == NIC_W5500) C.sreg[s][0x2C] = 0xFF;          /* W5500 Sn_IMR reset value */
    }
    C.open = 0; C.inflight = 0;
}

static void do_reset(void)
{
    C.resets++;
    chip_regs_default();
    C.chp = C.net = C.phy = 0;
    C.reset_left = C.reset_never ? 1 << 30 : C.reset_reads;
}

static int chip_rx(const unsigned char *d, int len)
{   /* 1 = consumed (stored or dropped by the chip), 0 = no room yet */
    unsigned used, i, mr = C.sreg[0][C.so->mr];
    if (!C.open) return 1;
    if (mr & 0x80) {
        if (!memcmp(d, MAC_BC, 6)) ;
        else if (d[0] & 1) { if (mr & 0x20) { C.filtered++; return 1; } }
        else if (memcmp(d, own_mac(), 6)) { C.filtered++; return 1; }
    }
    used = (C.rx_wr - C.rx_rdc) & 0xffff;
    if (used + (unsigned)len + 2 > C.rxsize) {
        if (C.drop_when_full) { C.rx_overflow++; return 1; }
        return 0;
    }
    C.rxb[C.rx_wr & (C.rxsize - 1)] = (unsigned char)((len + 2) >> 8);
    C.rxb[(C.rx_wr + 1) & (C.rxsize - 1)] = (unsigned char)(len + 2);
    for (i = 0; i < (unsigned)len; i++) C.rxb[(C.rx_wr + 2 + i) & (C.rxsize - 1)] = d[i];
    C.rx_wr = (C.rx_wr + len + 2) & 0xffff;
    return 1;
}

static void deliver(void)
{
    while (C.pc && chip_rx(C.pending[C.ph], C.plen[C.ph])) { C.ph = (C.ph + 1) % 64; C.pc--; }
}

static void queue(const unsigned char *f, int len)
{
    int i = (C.ph + C.pc) % 64;
    if (C.pc >= 64) return;
    memcpy(C.pending[i], f, len); C.plen[i] = len; C.pc++;
}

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
    n = mk_udp(f, MAC_BC, MAC_SRV, IP_SRV, 0xffffffffUL, 67, 68, m, o);
    queue(f, n);
}

/* the "network": handles each transmitted frame */
static void net_rx(const unsigned char *f, int len)
{
    if (len < 60) C.short_tx++;
    if (C.capture && C.capn < 128) { memcpy(C.cap[C.capn], f, len); C.caplen[C.capn++] = len; return; }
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
            unsigned char r[1600]; int n, k;
            C.echo_cnt++;
            n = mk_udp(r, f+6, MAC_PEER, g32(f+30), g32(f+26), 7, g16(u), u+8, ulen);
            for (k = 0; k <= C.burst; k++) queue(r, n);
        }
    }
}

static void command(unsigned char c)
{
    const struct soff *so = C.so;
    C.cr_last = c; C.cr_left = C.cr_busy_cfg;
    if (c == 0x01) {                            /* OPEN */
        int s; unsigned trx = 0, ttx = 0;
        for (s = 0; s < 8; s++) { trx += C.sreg[s][so->rxsz]; ttx += C.sreg[s][so->txsz]; }
        if (trx > 16 || ttx > 16) C.errors++;
        C.rxsize = C.sreg[0][so->rxsz] * 1024u; C.txsize = C.sreg[0][so->txsz] * 1024u;
        if ((C.sreg[0][so->mr] & 0x0f) == so->proto_macraw && C.rxsize && C.txsize) {
            C.open = 1; C.sreg[0][so->sr] = 0x42;
            C.rx_wr = C.rx_rdc = C.tx_rd = C.ptr0 & 0xffff;
            s16w(0, so->rx_rd, C.ptr0); s16w(0, so->tx_wr, C.ptr0);
        }
    } else if (c == 0x20) {                     /* SEND */
        unsigned wr = s16(0, so->tx_wr), n = (wr - C.tx_rd) & 0xffff, i;
        unsigned char f[16384];
        if (!C.open || n > C.txsize) { C.errors++; return; }
        if (C.inflight) C.send_overlap++;
        for (i = 0; i < n; i++) f[i] = C.txb[(C.tx_rd + i) & (C.txsize - 1)];
        C.tx_rd = wr;
        C.inflight = 1;
        if (C.sendok_never) ;
        else if (C.sendok_delay) C.sendok_left = C.sendok_delay;
        else { C.sreg[0][so->ir] |= 0x10; C.inflight = 0; }
        net_rx(f, (int)n);
    } else if (c == 0x40) {                     /* RECV */
        C.rx_rdc = s16(0, so->rx_rd);
        if (((C.rx_wr - C.rx_rdc) & 0xffff) > C.rxsize) C.errors++;
    } else
        C.errors++;
}

static unsigned char reg_read(int blk, unsigned a)
{
    const struct soff *so = C.so;
    if (blk == 0) {
        if (C.kind == NIC_W5500) {
            if (a == 0x00) { if (C.reset_left) { C.reset_left--; return 0x80; } return C.com[0]; }
            if (a == 0x2E) return (unsigned char)(0xB8 | (C.link ? 7 : 0));
            if (a == 0x37) return 0x78;
            if (a == 0x38) return 0x25;
            if (a == 0x39) return 0x04;
            return a < 0x40 ? C.com[a] : 0;
        }
        if (a <= 4) { static const unsigned char id[5] = { 0x61, 0x00, 0x46, 0x61, 0x10 };
            if (C.reset_left) { C.reset_left--; return 0; }       /* busy in reset: reads as zero */
            return id[a]; }
        if (a == 0x3000) return (unsigned char)(C.link ? 0x0f : 0x80);
        return a < sizeof C.com ? C.com[a] : 0;
    }
    if (blk == 1) {
        unsigned v;
        if (a == so->cr) { if (C.cr_left) { C.cr_left--; return C.cr_last; } return 0; }
        if (a == so->ir && C.sendok_left) { if (--C.sendok_left == 0) { C.sreg[0][so->ir] |= 0x10; C.inflight = 0; } }
        if ((a & ~1u) == so->rx_rsr) { v = (C.rx_wr - C.rx_rdc) & 0xffff; return (unsigned char)(a & 1 ? v : v >> 8); }
        if ((a & ~1u) == so->rx_wr) { v = C.rx_wr; return (unsigned char)(a & 1 ? v : v >> 8); }
        if ((a & ~1u) == so->tx_rd) { v = C.tx_rd; return (unsigned char)(a & 1 ? v : v >> 8); }
        if ((a & ~1u) == so->tx_fsr) { v = C.txsize - ((s16(0, so->tx_wr) - C.tx_rd) & 0xffff); return (unsigned char)(a & 1 ? v : v >> 8); }
        return a < 0x240 ? C.sreg[0][a] : 0;
    }
    if (blk == 2) return C.txsize ? C.txb[a & (C.txsize - 1)] : 0;
    if (blk == 3) return C.rxsize ? C.rxb[a & (C.rxsize - 1)] : 0;
    if ((blk & 3) == 1 && a < 0x240) return C.sreg[blk >> 2][a];
    return 0;
}

static void reg_write(int blk, unsigned a, unsigned char v)
{
    const struct soff *so = C.so;
    if (blk == 0) {
        if (C.kind == NIC_W5500) {
            if (a == 0x00 && (v & 0x80)) { do_reset(); return; }
            if (a >= 0x39) { C.errors++; return; }
            if (a < 0x40) C.com[a] = v;
            return;
        }
        if (a == 0x41F4) { C.chp = v == 0xCE; return; }
        if (a == 0x41F5) { C.net = v == 0x3A; return; }
        if (a == 0x41F6) { C.phy = v == 0x53; return; }
        if (a == 0x2004) { if (!C.chp) { C.errors++; return; } if (!(v & 0x80)) do_reset(); return; }
        if (a >= 0x4120 && a < 0x4126 && !C.net) { C.errors++; return; }
        if ((a == 0x301C || a == 0x301D) && !C.phy) { C.errors++; return; }
        if (a < 0x10) { C.errors++; return; }
        if (a < sizeof C.com) C.com[a] = v;
        return;
    }
    if (blk == 1) {
        if (a == so->cr) { command(v); return; }
        if (C.kind == NIC_W5500 && a == so->ir) { C.sreg[0][a] &= (unsigned char)~v; return; }
        if (C.kind == NIC_W6100 && a == so->irclr) { C.sreg[0][so->ir] &= (unsigned char)~v; return; }
        if (C.kind == NIC_W6100 && a == so->ir) { C.errors++; return; }
        if (a < 0x240) C.sreg[0][a] = v;
        return;
    }
    if (blk == 2) { if (C.txsize) C.txb[a & (C.txsize - 1)] = v; else C.errors++; return; }
    if (blk == 3) { C.errors++; return; }
    if ((blk & 3) == 1 && a < 0x240) { C.sreg[blk >> 2][a] = v; return; }
    if (blk != 31) C.errors++;               /* 31: the EXI ID read's control byte (MOSI idle high) */
}

static unsigned char xfer(unsigned char mosi)
{
    static const int omlen[4] = { 1 << 30, 1, 2, 4 };
    unsigned char miso;
    if (!C.selected) { C.errors++; return 0; }
    if (C.pos < 3) {
        if (C.pos == 0) C.addr = (unsigned)mosi << 8;
        else if (C.pos == 1) C.addr |= mosi;
        else { C.blk = mosi >> 3; C.wr = (mosi >> 2) & 1; C.om = mosi & 3; C.ndata = 0; }
        return (unsigned char)(++C.pos);       /* WIZnet chips shift out 0x01 0x02 0x03 during the header */
    }
    if (++C.ndata > omlen[C.om]) C.errors++;
    if (C.wr) { reg_write(C.blk, C.addr, mosi); miso = 0; }
    else {
        miso = reg_read(C.blk, C.addr);
        if (C.freq > C.fmax) miso = (unsigned char)(miso ^ 0xA5);
    }
    C.addr = (C.addr + 1) & 0xffff;
    return miso;
}

/* ---- fake nic_port ---- */
static int x_select(void *c, int ch, int dev, int freq)
{
    (void)c;
    if (C.selected) C.errors++;
    if (C.mode == DEV_NOSEL || ch != C.ch || dev != C.dev) return -1;
    C.selects++; C.selected = 1; C.pos = 0; C.freq = freq;
    if (C.mode == DEV_BBA) C.bba_tx++;
    return 0;
}
static void x_deselect(void *c, int ch) { (void)c; (void)ch; C.selected = 0; C.pos = 0; deliver(); }
static unsigned char byte_io(unsigned char mosi, int out)
{
    if (out) C.bytes_out++;
    switch (C.mode) {
    case DEV_ZERO: return 0;
    case DEV_FF: return 0xff;
    case DEV_BBA: {   /* command 0x00 then ID 04 02 02 00 */
        static const unsigned char id[4] = { 0x04, 0x02, 0x02, 0x00 };
        int p = C.pos++;
        return p >= 2 && p < 6 ? id[p - 2] : 0; }
    default: return xfer(mosi);
    }
}
static void x_imm_write(void *c, int ch, sdnet_u32 d, int len)
{
    int i; (void)c; (void)ch;
    if (len < 1 || len > 4) C.errors++;
    for (i = 0; i < len; i++) byte_io((unsigned char)(d >> (24 - 8 * i)), 1);
}
static sdnet_u32 x_imm_read(void *c, int ch, int len)
{
    sdnet_u32 v = 0; int i; (void)c; (void)ch;
    if (len < 1 || len > 4) C.errors++;
    for (i = 0; i < len; i++) v |= (sdnet_u32)byte_io(0xff, 0) << (24 - 8 * i);
    return v;
}
static void dma_check(const void *b, sdnet_u32 n) { C.dma_calls++; if (((unsigned long)b & 31) || (n & 31) || !n) C.dma_bad++; }
static void x_dma_write(void *c, int ch, const void *b, sdnet_u32 n)
{ sdnet_u32 i; (void)c; (void)ch; dma_check(b, n); for (i = 0; i < n; i++) byte_io(((const unsigned char *)b)[i], 1); }
static void x_dma_read(void *c, int ch, void *b, sdnet_u32 n)
{ sdnet_u32 i; (void)c; (void)ch; dma_check(b, n); for (i = 0; i < n; i++) ((unsigned char *)b)[i] = byte_io(0xff, 0); }
static void x_delay(void *c, sdnet_u32 us) { (void)c; C.now_us += us; }

static const struct nic_port_ops OPS_IMM = { x_select, x_deselect, x_imm_write, x_imm_read, 0, 0, 0, 0, x_delay };
static const struct nic_port_ops OPS_DMA = { x_select, x_deselect, x_imm_write, x_imm_read, x_dma_write, x_dma_read, 0, 0, x_delay };

static sdnet_u32 clk(void *c) { (void)c; return (sdnet_u32)(C.now_us / 1000); }

static void chip_setup(int mode, int kind)
{
    memset(&C, 0, sizeof C);
    C.mode = mode; C.kind = kind; C.so = kind == NIC_W6100 ? &S61 : &S55;
    C.ch = 0; C.dev = 2; C.fmax = NIC_32MHZ; C.link = 1; C.ptr0 = 0;
    chip_regs_default();
}
static struct nic_port port_of(const struct nic_port_ops *ops)
{
    struct nic_port p; p.ops = ops; p.ctx = 0; p.ch = C.ch; p.dev = C.dev; p.freq = NIC_32MHZ; return p;
}

static struct w5x00 W;
static struct sdnet S;
static void run_poll(int ms) { int i; for (i = 0; i < ms; i++) { sdnet_poll(&S); C.now_us += 1000; } }

static const char *kname(int k) { return k == NIC_W5500 ? "W5500" : k == NIC_W6100 ? "W6100" : "none"; }

/* ---- tests ---- */
static void test_probe(void)
{
    struct nic_port p; int k;
    printf("-- probe\n");
    for (k = NIC_W5500; k <= NIC_W6100; k++) {
        chip_setup(DEV_CHIP, k); p = port_of(&OPS_IMM);
        CHECK(w5x00_probe(&p) == k);
        CHECK(p.freq == NIC_32MHZ && C.resets == 0 && C.errors == 0 && C.selects <= 6);
        /* chip unreliable at 32 MHz: probe settles on 16 MHz */
        chip_setup(DEV_CHIP, k); C.fmax = NIC_16MHZ; p = port_of(&OPS_IMM);
        CHECK(w5x00_probe(&p) == k && p.freq == NIC_16MHZ);
        chip_setup(DEV_CHIP, k); C.fmax = NIC_8MHZ; p = port_of(&OPS_IMM);
        CHECK(w5x00_probe(&p) == NIC_NONE);
        CHECK(C.selects <= 12 && C.errors == 0);
    }
    chip_setup(DEV_ZERO, 0); p = port_of(&OPS_IMM);
    CHECK(w5x00_probe(&p) == NIC_NONE && C.selects == 1 && C.bytes_out == 2);
    chip_setup(DEV_FF, 0); p = port_of(&OPS_IMM);
    CHECK(w5x00_probe(&p) == NIC_NONE && C.selects == 1 && C.bytes_out == 2);
    chip_setup(DEV_BBA, 0); p = port_of(&OPS_IMM);
    CHECK(w5x00_probe(&p) == NIC_NONE && C.bba_tx == 1 && C.bytes_out == 2);   /* only the ID command, nothing written */
    chip_setup(DEV_NOSEL, 0); p = port_of(&OPS_IMM);
    CHECK(w5x00_probe(&p) == NIC_NONE);
    chip_setup(DEV_CHIP, NIC_W5500); p = port_of(&OPS_IMM); p.dev = 0;   /* chip sits in another place */
    CHECK(w5x00_probe(&p) == NIC_NONE);
}

static void check_init_state(int kind, const unsigned char *mac)
{
    const struct soff *so = C.so; int s;
    CHECK(C.resets == 1 && C.errors == 0);
    CHECK(memcmp(own_mac(), mac, 6) == 0 && memcmp(W.mac, mac, 6) == 0);
    CHECK(C.sreg[0][so->rxsz] == 16 && C.sreg[0][so->txsz] == 16);
    for (s = 1; s < 8; s++) CHECK(C.sreg[s][so->rxsz] == 0 && C.sreg[s][so->txsz] == 0);
    CHECK(C.open && C.sreg[0][so->sr] == 0x42);
    if (kind == NIC_W5500) {
        CHECK(C.sreg[0][so->mr] == 0xA4);       /* MFEN | MMB | MACRAW */
        CHECK(C.com[0x18] == 0 && C.sreg[0][0x2C] == 0);
    } else {
        CHECK(C.sreg[0][so->mr] == 0xB7);       /* MF | MMB | MMB6 | MACRAW */
        CHECK(C.com[0x2114] == 0 && C.com[0x301C] == 0x00 && C.com[0x301D] == 0x08);
        CHECK(!C.chp && !C.net && !C.phy);      /* every lock closed again */
    }
    CHECK(W.kind == kind);
}

static void bringup(int kind, const struct nic_port_ops *ops, const unsigned char *mac)
{
    struct sdnet_nic nic; struct nic_port p;
    chip_setup(DEV_CHIP, kind);
    p = port_of(ops);
    CHECK(w5x00_init(&W, &p, NIC_NONE, mac) == W5X00_OK);
    check_init_state(kind, mac);
    CHECK(w5x00_link(&W) == 1);
    w5x00_make_nic(&W, &nic);
    CHECK(memcmp(nic.mac, mac, 6) == 0);
    sdnet_init(&S, &nic, clk, 0);
    sdnet_dhcp_start(&S);
}

static void test_init(int kind)
{
    struct nic_port p; int rc, steps = 0, maxsel = 0, sel0; sdnet_u32 now = 0;
    unsigned char m1[6], m2[6];
    printf("-- init %s\n", kname(kind));
    /* non-blocking: the reset takes several reads; every step stays short */
    chip_setup(DEV_CHIP, kind); C.reset_reads = 5; p = port_of(&OPS_DMA);
    CHECK(w5x00_init_begin(&W, &p, kind, MAC_ME) == W5X00_OK && C.selects == 0);
    do {
        sel0 = C.selects;
        rc = w5x00_init_step(&W, now);
        if (C.selects - sel0 > maxsel) maxsel = C.selects - sel0;
        now++; steps++;
    } while (rc == W5X00_PENDING && steps < 1000);
    CHECK(rc == W5X00_OK && steps >= 3);
    CHECK(maxsel <= 64);                        /* a step is a few dozen short transactions at most */
    check_init_state(kind, MAC_ME);
    printf("   %d steps, at most %d EXI transactions per step\n", steps, maxsel);
    /* reset never completes: bounded failure */
    chip_setup(DEV_CHIP, kind); C.reset_never = 1; p = port_of(&OPS_IMM);
    CHECK(w5x00_init(&W, &p, kind, MAC_ME) == W5X00_E_RESET);
    CHECK(C.now_us <= (W5X00_RESET_TIMEOUT_MS + 5) * 1000ul);
    /* wrong kind asked for */
    chip_setup(DEV_CHIP, kind); p = port_of(&OPS_IMM);
    CHECK(w5x00_init(&W, &p, kind == NIC_W5500 ? NIC_W6100 : NIC_W5500, MAC_ME) == W5X00_E_NODEV && C.resets == 0);
    /* no chip */
    chip_setup(DEV_FF, 0); p = port_of(&OPS_IMM);
    CHECK(w5x00_init(&W, &p, NIC_NONE, MAC_ME) == W5X00_E_NODEV);
    /* default MAC: locally administered, stable for a seed, differs with the seed */
    chip_setup(DEV_CHIP, kind); p = port_of(&OPS_IMM);
    W.mac_seed = 0x12345678u;
    CHECK(w5x00_init(&W, &p, NIC_NONE, 0) == W5X00_OK);
    memcpy(m1, W.mac, 6);
    CHECK(m1[0] == 0x02 && m1[1] == 0x4D && m1[2] == 0x53 && memcmp(own_mac(), m1, 6) == 0);
    chip_setup(DEV_CHIP, kind); W.mac_seed = 0x12345679u;
    CHECK(w5x00_init(&W, &p, NIC_NONE, 0) == W5X00_OK);
    memcpy(m2, W.mac, 6);
    CHECK(memcmp(m1, m2, 6) != 0);
    /* command register slow to clear: still works; one that never clears is counted, never hangs */
    chip_setup(DEV_CHIP, kind); C.cr_busy_cfg = 3; p = port_of(&OPS_IMM);
    CHECK(w5x00_init(&W, &p, NIC_NONE, MAC_ME) == W5X00_OK && W.st.cmd_timeouts == 0);
    chip_setup(DEV_CHIP, kind); C.cr_busy_cfg = 1000; p = port_of(&OPS_IMM);
    CHECK(w5x00_init(&W, &p, NIC_NONE, MAC_ME) == W5X00_OK && W.st.cmd_timeouts == 1);
    /* link */
    chip_setup(DEV_CHIP, kind); C.link = 0; p = port_of(&OPS_IMM);
    CHECK(w5x00_init(&W, &p, NIC_NONE, MAC_ME) == W5X00_OK);
    CHECK(w5x00_link(&W) == 0);
    C.link = 1; CHECK(w5x00_link(&W) == 1);
    C.link = 0; CHECK(w5x00_link(&W) == 0);
    /* 32 MHz unreliable: init runs at 16 MHz */
    chip_setup(DEV_CHIP, kind); C.fmax = NIC_16MHZ; p = port_of(&OPS_DMA);
    CHECK(w5x00_init(&W, &p, NIC_NONE, MAC_ME) == W5X00_OK && W.port.freq == NIC_16MHZ && W.st.speed_drops == 1);
    check_init_state(kind, MAC_ME);
}

static void scenario(int kind, const struct nic_port_ops *ops, const char *name)
{
    int sock, i, ok = 0, n, sizes = 0;
    static unsigned char pay[1472], rx[1500];
    sdnet_u32 sip; sdnet_u16 sp;

    printf("-- %s %s\n", kname(kind), name);
    bringup(kind, ops, MAC_ME);
    run_poll(100);
    CHECK(sdnet_dhcp_state(&S) == SDNET_DHCP_BOUND);
    CHECK(S.ip == IP_LEASE && S.gw == IP_SRV && C.disc >= 1 && C.req >= 1);
    sock = sdnet_bind(&S, 7777, 0, 0);
    CHECK(sock >= 0);
    for (i = 0; i < 1472; i++) pay[i] = (unsigned char)(i * 7 + 1);
    n = sdnet_sendto(&S, sock, IP_PEER, 7, pay, 20);
    CHECK(n == SDNET_E_ARP);
    run_poll(5);
    CHECK(sdnet_arp_lookup(&S, IP_PEER, rx) == 1);
    while (sdnet_pending(&S, sock)) sdnet_recvfrom(&S, sock, rx, sizeof rx, &sip, &sp);
    for (i = 1; i <= 1400; i++) {
        int tries = 0;
        pay[0] = (unsigned char)i;
        n = sdnet_sendto(&S, sock, IP_PEER, 7, pay, (sdnet_u16)i);
        CHECK(n == i);
        sizes++;
        run_poll(2);
        while (sdnet_pending(&S, sock) && tries++ < 4) {
            n = sdnet_recvfrom(&S, sock, rx, sizeof rx, &sip, &sp);
            if (n == i && !memcmp(rx, pay, n) && sip == IP_PEER && sp == 7) ok++;
        }
    }
    CHECK(ok == 1400);
    CHECK(C.echo_cnt == 1401);
    CHECK(C.errors == 0 && C.send_overlap == 0 && C.short_tx == 0 && C.dma_bad == 0);
    CHECK(W.st.rx_resync == 0 && W.st.rx_dropped_big == 0 && W.st.tx_busy == 0 && W.st.cmd_timeouts == 0);
#if W5X00_DMA_BUF > 0
    if (ops->dma_read) CHECK(C.dma_calls > 0); else CHECK(C.dma_calls == 0);
#else
    CHECK(C.dma_calls == 0);                    /* DMA compiled out: immediate transfers even when the port has DMA */
#endif
    printf("   ip=%u.%u.%u.%u echoes ok=%d/%d rx_frames=%u tx_frames=%u dma_calls=%d\n",
           (unsigned)(S.ip>>24), (unsigned)(S.ip>>16)&255, (unsigned)(S.ip>>8)&255, (unsigned)S.ip&255,
           ok, sizes, W.st.rx_frames, W.st.tx_frames, C.dma_calls);
}

static void fresh(int kind, const struct nic_port_ops *ops, unsigned ptr0)
{
    struct nic_port p;
    chip_setup(DEV_CHIP, kind); C.ptr0 = ptr0; p = port_of(ops);
    CHECK(w5x00_init(&W, &p, NIC_NONE, MAC_ME) == W5X00_OK);
}

/* RX and TX buffer wrap, 16-bit pointer wrap, backpressure */
static void test_wrap(int kind, const struct nic_port_ops *ops)
{
    static unsigned char f[1600], pay[1100], out[1600];
    int i, n, got = 0, bad = 0;
    printf("-- %s wrap %s\n", kname(kind), ops->dma_read ? "dma" : "imm");
    fresh(kind, ops, 0xFF00);                   /* pointers start just below 0x10000 */
    for (i = 0; i < 1100; i++) pay[i] = (unsigned char)(i ^ 0x5a);
    for (i = 0; i < 300; i++) {
        pay[0] = (unsigned char)i;
        n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 700 + (i * 37) % 400);
        queue(f, n); deliver();
        while ((n = w5x00_recv(&W, out, 1536)) > 0) {
            int pl = (int)g16(out + 38) - 8;
            if (n != 42 + pl || out[42] != (unsigned char)got || memcmp(out + 43, pay + 1, pl - 1)) bad++;
            got++;
        }
    }
    CHECK(got == 300 && bad == 0 && C.errors == 0 && W.st.rx_resync == 0);
    /* backpressure: 40 frames of ~1 KB queued at once, the 16 KB buffer takes 15, the rest follow as it drains */
    for (i = 0; i < 40; i++) {
        pay[0] = (unsigned char)i;
        n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 1000);
        queue(f, n);
    }
    deliver();
    CHECK(C.pc == 40 - 15);
    got = 0;
    for (i = 0; i < 100 && got < 40; i++)
        while ((n = w5x00_recv(&W, out, 1536)) > 0) { if (out[42] != (unsigned char)got || n != 1042) bad++; got++; }
    CHECK(got == 40 && bad == 0 && C.pc == 0);
    /* a chip that drops when full: driver stays consistent */
    C.drop_when_full = 1;
    for (i = 0; i < 30; i++) { pay[0] = (unsigned char)i; n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 1000); queue(f, n); }
    deliver();
    CHECK(C.rx_overflow == 15);
    got = 0;
    while ((n = w5x00_recv(&W, out, 1536)) > 0) { if (out[42] != (unsigned char)got) bad++; got++; }
    CHECK(got == 15 && bad == 0 && W.st.rx_resync == 0);
    /* TX: frames of many sizes across the TX buffer wrap reach the wire intact */
    C.capture = 1;
    for (i = 0; i < 100; i++) {
        int len = 60 + (i * 131) % 1455, j;
        for (j = 0; j < len; j++) f[j] = (unsigned char)(i + j * 3);
        CHECK(w5x00_send(&W, f, (sdnet_u16)len) == 0);
        if (C.capn == i + 1) { if (C.caplen[i] != len || memcmp(C.cap[i], f, len)) bad++; } else bad++;
    }
    CHECK(bad == 0 && C.send_overlap == 0 && C.errors == 0 && W.st.tx_frames == 100);
    /* short frame is padded to 60 */
    C.capn = 0;
    CHECK(w5x00_send(&W, f, 14) == 0 && C.caplen[0] == 60 && C.short_tx == 0);
    CHECK(w5x00_send(&W, f, 13) == W5X00_E_PARAM && w5x00_send(&W, f, 1515) == W5X00_E_PARAM);
    CHECK(C.dma_bad == 0);
}

static void put_raw(const unsigned char *bytes, unsigned n)      /* write raw bytes into the RX buffer as if the chip did */
{
    unsigned i;
    for (i = 0; i < n; i++) C.rxb[(C.rx_wr + i) & (C.rxsize - 1)] = bytes[i];
    C.rx_wr = (C.rx_wr + n) & 0xffff;
}

static void test_errors(int kind, const struct nic_port_ops *ops)
{
    static unsigned char f[1600], pay[1500], out[1600], junk[300];
    int n, i;
    sdnet_u32 t0;
    printf("-- %s errors %s\n", kname(kind), ops->dma_read ? "dma" : "imm");
    fresh(kind, ops, 0x3FF0);
    for (i = 0; i < 1500; i++) pay[i] = (unsigned char)i;
    /* oversize for the caller: skipped, the next frame comes out of the same call */
    n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 1000); queue(f, n);
    n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 100); queue(f, n);
    deliver();
    memset(out, 0xEE, sizeof out);
    n = w5x00_recv(&W, out, 600);
    CHECK(n == 142 && W.st.rx_dropped_big == 1 && out[600] == 0xEE);
    CHECK(w5x00_recv(&W, out, 600) == 0);
    /* boundary: a frame of exactly max bytes is delivered, max - 1 is skipped without writing past it */
    n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 100); queue(f, n); deliver();
    memset(out, 0xEE, sizeof out);
    CHECK(w5x00_recv(&W, out, 141) == 0 && W.st.rx_dropped_big == 2 && out[0] == 0xEE);
    queue(f, n); deliver();
    CHECK(w5x00_recv(&W, out, 142) == 142 && out[142] == 0xEE);
    /* corrupt length headers: too long, too short, longer than what the chip holds; each resyncs, the next good frame arrives */
    for (i = 0; i < 3; i++) {
        unsigned hl = i == 0 ? 0x7FFF : i == 1 ? 5 : 250;
        memset(junk, 0xAB, sizeof junk);
        junk[0] = (unsigned char)(hl >> 8); junk[1] = (unsigned char)hl;
        put_raw(junk, 200);
        CHECK(w5x00_recv(&W, out, 1536) == 0);
        CHECK(W.st.rx_resync == (unsigned)i + 1);
        n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 50 + i); queue(f, n); deliver();
        CHECK(w5x00_recv(&W, out, 1536) == 92 + i && out[42] == pay[0]);
    }
    /* a frame longer than any Ethernet frame (chip garbage): resync, not a 1600-byte copy */
    { static unsigned char big[1700]; memset(big, 1, sizeof big); big[0] = (1602 >> 8); big[1] = 1602 & 255; put_raw(big, 1602); }
    memset(out, 0xEE, sizeof out);
    CHECK(w5x00_recv(&W, out, 1600) == 0 && W.st.rx_resync == 4 && out[0] == 0xEE);
    CHECK(C.errors == 0);
    /* MAC filter in the chip: other unicast and multicast never arrive, broadcast does */
    { static const unsigned char other[6] = { 2, 9, 9, 9, 9, 9 }, mc[6] = { 0x01, 0x00, 0x5e, 0, 0, 1 };
      n = mk_udp(f, other, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 30); queue(f, n);
      n = mk_udp(f, mc, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 30); queue(f, n);
      n = mk_udp(f, MAC_BC, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 30); queue(f, n);
      deliver();
      CHECK(C.filtered == 2 && w5x00_recv(&W, out, 1536) == 72 && w5x00_recv(&W, out, 1536) == 0); }
    /* SENDOK late: the next send waits (bounded) and goes out */
    C.sendok_delay = 5;
    CHECK(w5x00_send(&W, f, 100) == 0);
    t0 = (sdnet_u32)C.now_us;
    CHECK(w5x00_send(&W, f, 100) == 0);
    CHECK(C.send_overlap == 0 && C.now_us - t0 < 200);
    /* SENDOK never: refused quickly (about 1 ms each), then given up on after W5X00_TX_GIVEUP refusals */
    C.sendok_delay = 0; C.sendok_never = 1;
    CHECK(w5x00_send(&W, f, 100) == 0);       /* takes the SENDOK of the previous one */
    for (i = 0; i < 7; i++) {
        t0 = (sdnet_u32)C.now_us;
        CHECK(w5x00_send(&W, f, 100) == W5X00_E_TXBUSY);
        CHECK(C.now_us - t0 <= 1100);
    }
    CHECK(w5x00_send(&W, f, 100) == 0 && W.st.tx_forced == 1 && W.st.tx_busy == 8);
    CHECK(C.dma_bad == 0);
}

static void test_unhook(int kind, const struct nic_port_ops *ops)
{
    static unsigned char f[1600], pay[200], out[1600];
    int n, i;
    printf("-- %s unhook %s\n", kname(kind), ops->dma_read ? "dma" : "imm");
    fresh(kind, ops, 0x3FF0);
    for (i = 0; i < 200; i++) pay[i] = (unsigned char)i;
    CHECK(w5x00_alive(&W) == 1);
    /* our read pointer and the chip's out of step (a write of Sn_RX_RD that never landed): the chip's RX_RD jumps far from ours, RSR reads impossible */
    n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 60); queue(f, n); deliver();
    C.rx_rdc = (C.rx_wr + 0x8000u) & 0xffff;
    s16w(0, C.so->rx_rd, C.rx_rdc);
    for (i = 0; i < W5X00_RX_BAD_RUN - 1; i++) CHECK(w5x00_recv(&W, out, 1536) == 0);
    CHECK(W.st.rx_bad_rsr == (unsigned)W5X00_RX_BAD_RUN - 1 && W.st.rx_realign == 0);
    CHECK(w5x00_recv(&W, out, 1536) == 0 && W.st.rx_realign == 1);
    /* realigned: the next frame arrives again (before the fix the adapter stayed deaf here) */
    n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 70); queue(f, n); deliver();
    CHECK(w5x00_recv(&W, out, 1536) == 112 && out[42] == pay[0]);
    CHECK(w5x00_recv(&W, out, 1536) == 0 && C.errors == 0);
    /* the chip reset under us (power dip, board re-seated): socket 0 closed, the health check says so; a fresh bring-up works again */
    do_reset(); C.reset_left = 0; C.open = 0;
    CHECK(w5x00_alive(&W) == 0);
    fresh(kind, ops, 0x3FF0);
    CHECK(w5x00_alive(&W) == 1);
    n = mk_udp(f, MAC_ME, MAC_PEER, IP_PEER, IP_LEASE, 7, 7777, pay, 80); queue(f, n); deliver();
    CHECK(w5x00_recv(&W, out, 1536) == 122);
}

static void on_alarm(int sig) { (void)sig; printf("FAIL: test did not terminate\n"); _exit(2); }

int main(void)
{
    int k;
    signal(SIGALRM, on_alarm);
    alarm(120);
    printf("struct w5x00: %u bytes\n", (unsigned)sizeof(struct w5x00));
    test_probe();
    for (k = NIC_W5500; k <= NIC_W6100; k++) {
        test_init(k);
        scenario(k, &OPS_IMM, "imm only");
        scenario(k, &OPS_DMA, "dma + imm tail");
        test_wrap(k, &OPS_IMM);
        test_wrap(k, &OPS_DMA);
        test_errors(k, &OPS_IMM);
        test_errors(k, &OPS_DMA);
        test_unhook(k, &OPS_IMM);
        test_unhook(k, &OPS_DMA);
    }
    printf("%d checks, %d failures\n", g_checks, g_fail);
    return g_fail != 0;
}

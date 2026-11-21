/* Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only */
/* nic_scan host test: fake devices in the four places answer the EXI ID read (and nothing else: every SPI read returns what a
   floating or silent bus gives).  Checks the classification, the pick order and that no write reaches a memory card. */
#include <stdio.h>
#include <string.h>
#include "../nic_scan.h"

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); } } while (0)

/* per (ch,dev): the 4 bytes the device returns to the ID read; anything else reads as `idle` */
struct fake { sdnet_u32 id[3][3]; sdnet_u8 idle[3][3]; int sel_ch, sel_dev, after_cmd; int writes_to_card; int card_ch, card_dev; };
static struct fake F;

static int f_select(void *c, int ch, int dev, int freq) { (void)c; (void)freq; F.sel_ch = ch; F.sel_dev = dev; F.after_cmd = 0; return 0; }
static void f_deselect(void *c, int ch) { (void)c; (void)ch; F.sel_ch = -1; }
static void f_imm_write(void *c, int ch, sdnet_u32 d, int len)
{
    (void)c; (void)ch;
    if (F.sel_ch == F.card_ch && F.sel_dev == F.card_dev && !(len == 2 && d == 0)) {
        /* the ID command (0x0000) is the only thing a card may see before it is identified; reads of an SPI chip's registers send
           command bytes too, so count only bytes that are SPI *write* commands: W5500 control byte with the RW bit, ENC28J60 WCR/BFS/BFC/WBM/SRC */
        sdnet_u32 b0 = d >> 24;
        if (len >= 1 && ((b0 & 0xE0) == 0x40 || (b0 & 0xE0) == 0x80 || (b0 & 0xE0) == 0xA0 || b0 == 0x7A || b0 == 0xFF)) F.writes_to_card++;
    }
    F.after_cmd = (len == 2 && d == 0) ? 1 : 2;
}
static sdnet_u32 f_imm_read(void *c, int ch, int len)
{
    sdnet_u32 v;
    (void)c; (void)ch;
    if (F.sel_ch < 0 || F.sel_ch > 2 || F.sel_dev > 2) return 0xFFFFFFFFu;
    v = F.after_cmd == 1 && len == 4 ? F.id[F.sel_ch][F.sel_dev] : F.idle[F.sel_ch][F.sel_dev] * 0x01010101u;
    return len == 4 ? v : (v & (0xFFFFFFFFu << (8 * (4 - len))));
}
static const struct nic_port_ops OPS = { f_select, f_deselect, f_imm_write, f_imm_read, 0, 0, 0, 0, 0 };

static void reset(void) { memset(&F, 0, sizeof F); memset(F.idle, 0xFF, sizeof F.idle); memset(F.id, 0xFF, sizeof F.id); F.card_ch = F.card_dev = -1; F.sel_ch = -1; }

int main(void)
{
    struct nic_found f[NIC_PLACES];
    int n;

    /* BBA in SP1, memory card in slot A, nothing else */
    reset();
    F.id[0][2] = 0x04020200u;
    F.id[0][0] = 0x00000010u; F.card_ch = 0; F.card_dev = 0; F.idle[0][0] = 0x00;
    n = nic_scan(&OPS, 0, f);
    CHECK(n == 1);
    CHECK(f[NIC_SP1].seen == NIC_SEEN_ADAPTER && f[NIC_SP1].kind == NIC_BBA);
    CHECK(f[NIC_SLOT_A].seen == NIC_SEEN_CARD);
    CHECK(f[NIC_SP2].seen == NIC_SEEN_EMPTY && f[NIC_SLOT_B].seen == NIC_SEEN_EMPTY);
    CHECK(nic_pick(f) == NIC_SP1);
    CHECK(F.writes_to_card == 0);

    /* nothing at all */
    reset();
    n = nic_scan(&OPS, 0, f);
    CHECK(n == 0 && nic_pick(f) == -1);

    /* cards in both slots: never written */
    reset();
    F.id[0][0] = 0x00000004u; F.id[1][0] = 0x00000080u; F.idle[0][0] = F.idle[1][0] = 0x00;
    F.card_ch = 1; F.card_dev = 0;
    n = nic_scan(&OPS, 0, f);
    CHECK(n == 0 && f[NIC_SLOT_A].seen == NIC_SEEN_CARD && f[NIC_SLOT_B].seen == NIC_SEEN_CARD);
    CHECK(F.writes_to_card == 0);

    /* an unknown device answering a non-card ID: left alone, reported as other */
    reset();
    F.id[2][0] = 0x12345678u;
    n = nic_scan(&OPS, 0, f);
    CHECK(n == 0 && f[NIC_SP2].seen == NIC_SEEN_OTHER);

    /* names */
    CHECK(strcmp(nic_place_name(NIC_SP2), "Serial Port 2") == 0);
    CHECK(strcmp(nic_kind_name(NIC_W5500), "W5500") == 0);
    CHECK(nic_kind_freq(NIC_ENC28J60, NIC_SP1) == NIC_16MHZ && nic_kind_freq(NIC_ENC28J60, NIC_SP2) == NIC_32MHZ);

    printf(fails ? "nic_scan host tests FAILED (%d)\n" : "nic_scan host tests passed.\n", fails);
    return fails != 0;
}

#include <stdlib.h>
#include <string.h>

#include "check.h"
#include "isotp.h"
#include "vbus.h"

#define TESTER_ID    0x7E0
#define ECU_ID       0x7E8
#define TEST_BUF_MAX 16384u

/* ── harness: two links on a simulated 500 kbit/s bus (CAN FD: 2 Mbit/s data) */

typedef struct {
    vbus_t bus;
    isotp_link_t tester, ecu;
    uint8_t tester_rx[TEST_BUF_MAX], ecu_rx[TEST_BUF_MAX];
} pair_t;

/* tester_dl / ecu_dl are each side's TX_DL; anything above 8 puts the
 * pair on a CAN FD bus. */
static void pair_init_dl(pair_t *p, uint8_t bs, uint8_t stmin, uint32_t ecu_cap, uint8_t tester_dl,
                         uint8_t ecu_dl)
{
    if (tester_dl > 8 || ecu_dl > 8)
        vbus_init_fd(&p->bus, 500000, 2000000);
    else
        vbus_init(&p->bus, 500000);
    isotp_config_t a = { .tx_id = TESTER_ID, .rx_id = ECU_ID, .rx_buf = p->tester_rx,
                         .rx_cap = TEST_BUF_MAX, .padding = 0xCC, .tx_dl = tester_dl };
    isotp_config_t b = { .tx_id = ECU_ID, .rx_id = TESTER_ID, .rx_buf = p->ecu_rx, .rx_cap = ecu_cap,
                         .block_size = bs, .st_min = stmin, .padding = 0xCC, .tx_dl = ecu_dl };
    vbus_node_t *na = vbus_attach(&p->bus, &a, ECU_ID);
    vbus_node_t *nb = vbus_attach(&p->bus, &b, TESTER_ID);
    isotp_init(&p->tester, &a);
    isotp_init(&p->ecu, &b);
    vbus_bind(na, &p->tester);
    vbus_bind(nb, &p->ecu);
}

static void pair_init(pair_t *p, uint8_t bs, uint8_t stmin, uint32_t ecu_cap)
{
    pair_init_dl(p, bs, stmin, ecu_cap, 8, 8);
}

/* Runs until the transfer settles or the deadline passes. */
static void run_until_idle(pair_t *p, uint32_t max_us)
{
    const uint32_t end = p->bus.now_us + max_us;
    while ((int32_t)(end - p->bus.now_us) > 0) {
        vbus_step(&p->bus);
        if (isotp_tx_status(&p->tester) != ISOTP_BUSY && isotp_rx_status(&p->ecu) != ISOTP_BUSY &&
            p->bus.busy_node < 0 && !p->bus.nodes[0].pending && !p->bus.nodes[1].pending)
            break;
    }
}

static uint8_t msg[TEST_BUF_MAX];

static void fill(uint32_t len, unsigned seed)
{
    srand(seed);
    for (uint32_t i = 0; i < len; i++) msg[i] = (uint8_t)rand();
}

static int transfer_dl(uint32_t len, uint8_t bs, uint8_t stmin, uint8_t tx_dl)
{
    pair_t p;
    pair_init_dl(&p, bs, stmin, TEST_BUF_MAX, tx_dl, 8);
    fill(len, len * 31u + bs);
    isotp_send(&p.tester, msg, len, p.bus.now_us);
    run_until_idle(&p, 20000000);
    const int32_t got = isotp_rx_take(&p.ecu);
    return isotp_tx_status(&p.tester) == ISOTP_DONE && got == (int32_t)len && memcmp(p.ecu_rx, msg, len) == 0;
}

static int transfer(uint32_t len, uint8_t bs, uint8_t stmin) { return transfer_dl(len, bs, stmin, 8); }

/* ── tests ───────────────────────────────────────────────────────────────── */

static void stmin_encoding(void)
{
    CHECK_EQ(isotp_stmin_to_us(0x00), 0);
    CHECK_EQ(isotp_stmin_to_us(0x7F), 127000);
    CHECK_EQ(isotp_stmin_to_us(0xF1), 100);
    CHECK_EQ(isotp_stmin_to_us(0xF9), 900);
    CHECK_EQ(isotp_stmin_to_us(0x80), 127000); /* reserved */
    CHECK_EQ(isotp_stmin_to_us(0xFA), 127000); /* reserved */
}

static void single_frames(void)
{
    for (uint16_t len = 1; len <= 7; len++)
        CHECK(transfer(len, 0, 0));
}

static void multi_frame_sizes(void)
{
    const uint16_t sizes[] = { 8, 9, 13, 14, 15, 62, 111, 112, 113, 1000, 4094, 4095 };
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++)
        CHECK(transfer(sizes[i], 0, 0));
}

static void block_size_and_stmin_matrix(void)
{
    const uint8_t bss[] = { 0, 1, 2, 8, 15 };
    const uint8_t sts[] = { 0x00, 0xF3, 0x01, 0x05 };
    for (size_t i = 0; i < sizeof(bss); i++)
        for (size_t j = 0; j < sizeof(sts); j++)
            CHECK(transfer(300, bss[i], sts[j]));
}

static void sequence_number_wraps(void)
{
    /* 4095 bytes = 1 FF + 585 CFs: SN wraps 0..15 thirty-six times. */
    CHECK(transfer(4095, 0, 0));
}

/* Inter-frame gap of consecutive frames on the wire honours STmin. */
static uint32_t last_cf_us, min_gap_us;
static int gap_probe(void *user, const vbus_frame_t *f, uint32_t seq)
{
    vbus_t *b = user;
    (void)seq;
    if (f->id == TESTER_ID && (f->data[0] >> 4) == 2) {
        if (last_cf_us && b->now_us - last_cf_us < min_gap_us) min_gap_us = b->now_us - last_cf_us;
        last_cf_us = b->now_us;
    }
    return 0;
}

static void stmin_is_respected(void)
{
    /* BS = 4 also checks the gap across block boundaries, where an FC sits
     * between two consecutive frames. */
    for (uint8_t bs = 0; bs <= 4; bs = (uint8_t)(bs + 4)) {
        pair_t p;
        pair_init(&p, bs, 0x02, TEST_BUF_MAX); /* 2 ms */
        p.bus.drop = gap_probe;
        p.bus.drop_user = &p.bus;
        last_cf_us = 0;
        min_gap_us = UINT32_MAX;
        fill(200, 1);
        isotp_send(&p.tester, msg, 200, p.bus.now_us);
        run_until_idle(&p, 5000000);
        CHECK_EQ(isotp_tx_status(&p.tester), ISOTP_DONE);
        CHECK(min_gap_us >= 2000);
    }
}

static void receiver_overflow(void)
{
    pair_t p;
    pair_init(&p, 0, 0, 100);
    fill(500, 2);
    isotp_send(&p.tester, msg, 500, p.bus.now_us);
    run_until_idle(&p, 1000000);
    CHECK_EQ(isotp_tx_status(&p.tester), ISOTP_ERR_OVERFLOW);
    CHECK_EQ(isotp_rx_status(&p.ecu), ISOTP_ERR_OVERFLOW);
    CHECK_EQ(isotp_rx_take(&p.ecu), -1);
    CHECK_EQ(isotp_rx_status(&p.ecu), ISOTP_IDLE);
}

static int drop_seq_n(void *user, const vbus_frame_t *f, uint32_t seq)
{
    (void)f;
    return seq == *(uint32_t *)user;
}

static void lost_flow_control_times_out(void)
{
    pair_t p;
    uint32_t drop = 1; /* frame 0 = FF, frame 1 = FC */
    pair_init(&p, 0, 0, TEST_BUF_MAX);
    p.bus.drop = drop_seq_n;
    p.bus.drop_user = &drop;
    fill(100, 3);
    isotp_send(&p.tester, msg, 100, p.bus.now_us);
    vbus_run_for(&p.bus, 999000);
    CHECK_EQ(isotp_tx_status(&p.tester), ISOTP_BUSY);
    vbus_run_for(&p.bus, 2000);
    CHECK_EQ(isotp_tx_status(&p.tester), ISOTP_ERR_TIMEOUT_BS);
}

static void lost_consecutive_frame_is_detected(void)
{
    pair_t p;
    uint32_t drop = 5; /* FF, FC, CF1, CF2, CF3 -> CF3 lost */
    pair_init(&p, 0, 0, TEST_BUF_MAX);
    p.bus.drop = drop_seq_n;
    p.bus.drop_user = &drop;
    fill(100, 4);
    isotp_send(&p.tester, msg, 100, p.bus.now_us);
    run_until_idle(&p, 2000000);
    CHECK_EQ(isotp_rx_status(&p.ecu), ISOTP_ERR_WRONG_SN);
}

static void lost_last_frame_times_out(void)
{
    pair_t p;
    uint32_t drop = 3; /* 20 bytes: FF, FC, CF1, CF2(last) */
    pair_init(&p, 0, 0, TEST_BUF_MAX);
    p.bus.drop = drop_seq_n;
    p.bus.drop_user = &drop;
    fill(20, 5);
    isotp_send(&p.tester, msg, 20, p.bus.now_us);
    vbus_run_for(&p.bus, 500000);
    CHECK_EQ(isotp_rx_status(&p.ecu), ISOTP_BUSY);
    vbus_run_for(&p.bus, 600000);
    CHECK_EQ(isotp_rx_status(&p.ecu), ISOTP_ERR_TIMEOUT_CR);
}

static void full_duplex(void)
{
    pair_t p;
    pair_init(&p, 4, 0, TEST_BUF_MAX);
    static uint8_t a[700], b[900];
    for (int i = 0; i < 700; i++) a[i] = (uint8_t)(i * 7);
    for (int i = 0; i < 900; i++) b[i] = (uint8_t)(i * 13 + 1);
    isotp_send(&p.tester, a, 700, p.bus.now_us);
    isotp_send(&p.ecu, b, 900, p.bus.now_us);
    vbus_run_for(&p.bus, 2000000);
    CHECK_EQ(isotp_tx_status(&p.tester), ISOTP_DONE);
    CHECK_EQ(isotp_tx_status(&p.ecu), ISOTP_DONE);
    CHECK_EQ(isotp_rx_take(&p.ecu), 700);
    CHECK_EQ(isotp_rx_take(&p.tester), 900);
    CHECK(memcmp(p.ecu_rx, a, 700) == 0);
    CHECK(memcmp(p.tester_rx, b, 900) == 0);
}

/* ── raw frame tests: craft the peer's frames by hand ───────────────────── */

typedef struct { uint8_t data[64][64]; uint8_t len[64]; int n; int full; } capture_t;

static int capture_send(void *user, uint32_t id, const uint8_t *d, uint8_t len)
{
    capture_t *c = user;
    (void)id;
    if (c->full) return -1;
    memcpy(c->data[c->n], d, len);
    c->len[c->n++] = len;
    return 0;
}

static void raw_link_dl(isotp_link_t *l, capture_t *c, uint8_t *buf, uint32_t cap, uint8_t tx_dl)
{
    memset(c, 0, sizeof(*c));
    isotp_config_t cfg = { .tx_id = 1, .rx_id = 2, .send = capture_send, .user = c, .rx_buf = buf,
                           .rx_cap = cap, .padding = ISOTP_NO_PADDING, .wft_max = 2, .tx_dl = tx_dl };
    isotp_init(l, &cfg);
}

static void raw_link(isotp_link_t *l, capture_t *c, uint8_t *buf, uint32_t cap)
{
    raw_link_dl(l, c, buf, cap, 8);
}

static void flow_control_wait(void)
{
    isotp_link_t l;
    capture_t c;
    uint8_t buf[8];
    raw_link(&l, &c, buf, sizeof(buf));
    fill(30, 6);
    isotp_send(&l, msg, 30, 0);
    const uint8_t wait[] = { 0x31, 0, 0 }, cts[] = { 0x30, 0, 0 };
    isotp_on_frame(&l, wait, 3, 900000);
    isotp_poll(&l, 1500000); /* N_Bs restarted by WAIT: not expired */
    CHECK_EQ(isotp_tx_status(&l), ISOTP_BUSY);
    isotp_on_frame(&l, cts, 3, 1600000);
    CHECK_EQ(isotp_tx_status(&l), ISOTP_DONE);
    CHECK_EQ(c.n, 1 + 4); /* FF + 4 CFs */
    CHECK_EQ(c.len[4], 1 + 3); /* no padding: last CF is short */

    /* Exceeding wft_max aborts. */
    raw_link(&l, &c, buf, sizeof(buf));
    isotp_send(&l, msg, 30, 0);
    for (int i = 0; i < 3; i++) isotp_on_frame(&l, wait, 3, 1000);
    CHECK_EQ(isotp_tx_status(&l), ISOTP_ERR_WFT_OVRN);
}

static void mailbox_full_is_retried(void)
{
    isotp_link_t l;
    capture_t c;
    uint8_t buf[8];
    raw_link(&l, &c, buf, sizeof(buf));
    fill(30, 7);
    isotp_send(&l, msg, 30, 0);
    c.full = 1;
    const uint8_t cts[] = { 0x30, 0, 0 };
    isotp_on_frame(&l, cts, 3, 10);
    CHECK_EQ(c.n, 1);
    c.full = 0;
    isotp_poll(&l, 20);
    CHECK_EQ(c.n, 5);
    CHECK_EQ(isotp_tx_status(&l), ISOTP_DONE);
}

static void invalid_frames_are_ignored(void)
{
    isotp_link_t l;
    capture_t c;
    uint8_t buf[64];
    raw_link(&l, &c, buf, sizeof(buf));
    const uint8_t sf0[] = { 0x00, 1, 2 }, sf8[] = { 0x08, 1, 2, 3, 4, 5, 6, 7 };
    const uint8_t sf_short[] = { 0x05, 1, 2 }, ff_small[] = { 0x10, 0x05, 1, 2, 3, 4, 5, 6 };
    const uint8_t cf_stray[] = { 0x21, 1, 2, 3, 4, 5, 6, 7 }, fc_stray[] = { 0x30, 0, 0 };
    isotp_on_frame(&l, sf0, 3, 0);
    isotp_on_frame(&l, sf8, 8, 0);
    isotp_on_frame(&l, sf_short, 3, 0);
    isotp_on_frame(&l, ff_small, 8, 0);
    isotp_on_frame(&l, cf_stray, 8, 0);
    isotp_on_frame(&l, fc_stray, 3, 0);
    CHECK_EQ(isotp_rx_status(&l), ISOTP_IDLE);
    CHECK_EQ(c.n, 0);
    CHECK_EQ(isotp_send(&l, msg, 0, 0), ISOTP_ERR_INVALID);
    CHECK_EQ(isotp_send(&l, msg, (uint32_t)ISOTP_MAX_LEN + 1u, 0), ISOTP_ERR_INVALID);
}

static void untaken_message_is_not_overwritten(void)
{
    isotp_link_t l;
    capture_t c;
    uint8_t buf[64];
    raw_link(&l, &c, buf, sizeof(buf));
    const uint8_t a[] = { 0x03, 'a', 'b', 'c' }, b[] = { 0x03, 'x', 'y', 'z' };
    isotp_on_frame(&l, a, 4, 0);
    isotp_on_frame(&l, b, 4, 0);
    CHECK_EQ(isotp_rx_take(&l), 3);
    CHECK(memcmp(buf, "abc", 3) == 0);
}

static void timer_wraparound(void)
{
    /* The microsecond clock wraps every 71.6 minutes. */
    isotp_link_t l;
    capture_t c;
    uint8_t buf[8];
    raw_link(&l, &c, buf, sizeof(buf));
    fill(30, 8);
    const uint32_t t0 = UINT32_MAX - 100000; /* 0.1 s before wrap */
    isotp_send(&l, msg, 30, t0);
    isotp_poll(&l, t0 + 500000);              /* wrapped, 0.5 s elapsed */
    CHECK_EQ(isotp_tx_status(&l), ISOTP_BUSY);
    isotp_poll(&l, t0 + 1000001);
    CHECK_EQ(isotp_tx_status(&l), ISOTP_ERR_TIMEOUT_BS);
}

static void fuzz_random_frames(void)
{
    /* Random garbage must never crash, overrun rx_buf or hang. Runs under
     * ASan/UBSan in CI. */
    isotp_link_t l;
    capture_t c;
    static uint8_t buf[100];
    raw_link(&l, &c, buf, sizeof(buf));
    srand(9);
    uint8_t f[8];
    for (int i = 0; i < 200000; i++) {
        const uint8_t len = (uint8_t)(rand() % 9);
        for (int k = 0; k < 8; k++) f[k] = (uint8_t)rand();
        if (len) f[0] = (uint8_t)((f[0] & 0x3F) | ((rand() % 4) << 4)); /* bias towards valid PCIs */
        isotp_on_frame(&l, f, len, (uint32_t)i * 100u);
        isotp_poll(&l, (uint32_t)i * 100u);
        if (c.n > 60) c.n = 0;
        if (rand() % 50 == 0) isotp_rx_take(&l);
    }
    CHECK(1);
}


/* ── CAN FD (ISO 15765-2:2016) ───────────────────────────────────────────── */

static const uint8_t fd_dls[] = { 12, 16, 20, 24, 32, 48, 64 };

static void can_dl_rounding(void)
{
    CHECK_EQ(isotp_can_dl(0), 0);
    CHECK_EQ(isotp_can_dl(8), 8);
    CHECK_EQ(isotp_can_dl(9), 12);
    CHECK_EQ(isotp_can_dl(12), 12);
    CHECK_EQ(isotp_can_dl(13), 16);
    CHECK_EQ(isotp_can_dl(21), 24);
    CHECK_EQ(isotp_can_dl(25), 32);
    CHECK_EQ(isotp_can_dl(33), 48);
    CHECK_EQ(isotp_can_dl(49), 64);
    CHECK_EQ(isotp_can_dl(64), 64);
}

static void fd_single_frames(void)
{
    for (size_t i = 0; i < sizeof(fd_dls); i++)
        for (uint16_t len = 1; len <= fd_dls[i] - 2; len++)
            CHECK(transfer_dl(len, 0, 0, fd_dls[i]));
}

static void fd_single_frame_layout(void)
{
    isotp_link_t l;
    capture_t c;
    uint8_t buf[8];

    /* Up to 7 bytes: classic SF, also on an FD link. */
    raw_link_dl(&l, &c, buf, sizeof(buf), 64);
    fill(7, 10);
    CHECK_EQ(isotp_send(&l, msg, 7, 0), ISOTP_DONE);
    CHECK_EQ(c.len[0], 8);
    CHECK_EQ(c.data[0][0], 0x07);

    /* 8 bytes: escape SF 00 08, CAN_DL 12, padded with 0xCC. */
    raw_link_dl(&l, &c, buf, sizeof(buf), 64);
    fill(8, 11);
    CHECK_EQ(isotp_send(&l, msg, 8, 0), ISOTP_DONE);
    CHECK_EQ(c.len[0], 12);
    CHECK_EQ(c.data[0][0], 0x00);
    CHECK_EQ(c.data[0][1], 8);
    CHECK(memcmp(&c.data[0][2], msg, 8) == 0);
    CHECK_EQ(c.data[0][10], 0xCC);
    CHECK_EQ(c.data[0][11], 0xCC);

    /* 62 bytes: largest SF, a full 64-byte frame. */
    raw_link_dl(&l, &c, buf, sizeof(buf), 64);
    fill(62, 12);
    CHECK_EQ(isotp_send(&l, msg, 62, 0), ISOTP_DONE);
    CHECK_EQ(c.len[0], 64);
    CHECK_EQ(c.data[0][1], 62);

    /* 11 bytes with TX_DL 12 no longer fit a single frame. */
    raw_link_dl(&l, &c, buf, sizeof(buf), 12);
    fill(11, 13);
    CHECK_EQ(isotp_send(&l, msg, 11, 0), ISOTP_BUSY);
    CHECK_EQ(c.len[0], 12);
    CHECK_EQ(c.data[0][0], 0x10);
    CHECK_EQ(c.data[0][1], 11);
}

static void fd_multi_frame_sizes(void)
{
    for (size_t i = 0; i < sizeof(fd_dls); i++) {
        const uint16_t dl = fd_dls[i];
        /* first FF, one CF exactly full / one byte into the next CF, ... */
        const uint16_t sizes[] = { (uint16_t)(dl - 1), dl, (uint16_t)(2 * dl - 3), (uint16_t)(2 * dl - 2),
                                   (uint16_t)(2 * dl - 1), 1000, 4094, 4095 };
        for (size_t j = 0; j < sizeof(sizes) / sizeof(sizes[0]); j++)
            CHECK(transfer_dl(sizes[j], 0, 0, (uint8_t)dl));
    }
}

static void fd_block_size_and_stmin(void)
{
    const uint8_t bss[] = { 0, 1, 3 };
    const uint8_t sts[] = { 0x00, 0xF2, 0x01 };
    for (size_t i = 0; i < sizeof(bss); i++)
        for (size_t j = 0; j < sizeof(sts); j++) {
            CHECK(transfer_dl(1500, bss[i], sts[j], 64));
            CHECK(transfer_dl(1500, bss[i], sts[j], 20));
        }
}

static void fd_frame_layout(void)
{
    /* 200 bytes, TX_DL 64: FF (62) + CF (63) + CF (63) + CF (12, padded to 16). */
    isotp_link_t l;
    capture_t c;
    uint8_t buf[8];
    raw_link_dl(&l, &c, buf, sizeof(buf), 64);
    fill(200, 14);
    CHECK_EQ(isotp_send(&l, msg, 200, 0), ISOTP_BUSY);
    CHECK_EQ(c.len[0], 64);
    CHECK_EQ(c.data[0][0], 0x10);
    CHECK_EQ(c.data[0][1], 200);
    CHECK(memcmp(&c.data[0][2], msg, 62) == 0);
    const uint8_t cts[] = { 0x30, 0, 0 };
    isotp_on_frame(&l, cts, 3, 10);
    CHECK_EQ(isotp_tx_status(&l), ISOTP_DONE);
    CHECK_EQ(c.n, 4);
    CHECK_EQ(c.len[1], 64);
    CHECK_EQ(c.data[1][0], 0x21);
    CHECK(memcmp(&c.data[1][1], msg + 62, 63) == 0);
    CHECK_EQ(c.len[2], 64);
    CHECK_EQ(c.data[2][0], 0x22);
    CHECK_EQ(c.len[3], 16);
    CHECK_EQ(c.data[3][0], 0x23);
    CHECK(memcmp(&c.data[3][1], msg + 188, 12) == 0);
    CHECK_EQ(c.data[3][13], 0xCC);
    CHECK_EQ(c.data[3][15], 0xCC);

    /* Last CF of 5 bytes stays a short classic-length frame without padding. */
    raw_link_dl(&l, &c, buf, sizeof(buf), 64);
    isotp_send(&l, msg, 130, 0); /* 62 + 63 + 5 */
    isotp_on_frame(&l, cts, 3, 10);
    CHECK_EQ(c.n, 3);
    CHECK_EQ(c.len[2], 6);
}

static void fd_mixed_peers(void)
{
    /* The receiver takes RX_DL from each first frame: an FD tester (TX_DL 64)
     * and a classic-frame ECU (TX_DL 8) talk both ways at once. */
    pair_t p;
    pair_init_dl(&p, 4, 0, TEST_BUF_MAX, 64, 8);
    static uint8_t a[2000], b[300];
    for (int i = 0; i < 2000; i++) a[i] = (uint8_t)(i * 7);
    for (int i = 0; i < 300; i++) b[i] = (uint8_t)(i * 13 + 1);
    isotp_send(&p.tester, a, 2000, p.bus.now_us);
    isotp_send(&p.ecu, b, 300, p.bus.now_us);
    vbus_run_for(&p.bus, 2000000);
    CHECK_EQ(isotp_tx_status(&p.tester), ISOTP_DONE);
    CHECK_EQ(isotp_tx_status(&p.ecu), ISOTP_DONE);
    CHECK_EQ(isotp_rx_take(&p.ecu), 2000);
    CHECK_EQ(isotp_rx_take(&p.tester), 300);
    CHECK(memcmp(p.ecu_rx, a, 2000) == 0);
    CHECK(memcmp(p.tester_rx, b, 300) == 0);

    /* Next message from the same tester, now with classic frames. */
    p.tester.cfg.tx_dl = 8;
    isotp_send(&p.tester, b, 300, p.bus.now_us);
    vbus_run_for(&p.bus, 1000000);
    CHECK_EQ(isotp_rx_take(&p.ecu), 300);
    CHECK(memcmp(p.ecu_rx, b, 300) == 0);
}

static void fd_receiver_overflow(void)
{
    pair_t p;
    pair_init_dl(&p, 0, 0, 100, 64, 8);
    fill(500, 15);
    isotp_send(&p.tester, msg, 500, p.bus.now_us);
    run_until_idle(&p, 1000000);
    CHECK_EQ(isotp_tx_status(&p.tester), ISOTP_ERR_OVERFLOW);
    CHECK_EQ(isotp_rx_status(&p.ecu), ISOTP_ERR_OVERFLOW);

    /* An FD single frame larger than rx_cap. */
    pair_init_dl(&p, 0, 0, 20, 64, 8);
    isotp_send(&p.tester, msg, 40, p.bus.now_us);
    run_until_idle(&p, 100000);
    CHECK_EQ(isotp_rx_status(&p.ecu), ISOTP_ERR_OVERFLOW);
}

static void fd_invalid_frames_are_ignored(void)
{
    isotp_link_t l;
    capture_t c;
    static uint8_t buf[300], f[64];
    raw_link(&l, &c, buf, sizeof(buf));

    /* invalid CAN FD data lengths */
    memset(f, 0, sizeof(f));
    f[1] = 8;
    isotp_on_frame(&l, f, 9, 0);
    isotp_on_frame(&l, f, 13, 0);
    isotp_on_frame(&l, f, 65, 0);
    /* escape SF: length that fits a classic SF, longer than the frame, or
     * a non-zero low nibble */
    f[1] = 5;
    isotp_on_frame(&l, f, 12, 0);
    f[1] = 11;
    isotp_on_frame(&l, f, 12, 0);
    f[0] = 0x08;
    f[1] = 9;
    isotp_on_frame(&l, f, 12, 0);
    /* FD first frame with FF_DL < RX_DL - 1 (would fit an SF) */
    f[0] = 0x10;
    f[1] = 62;
    isotp_on_frame(&l, f, 64, 0);
    /* 32-bit FF_DL escape with a length <= 4095 */
    f[1] = 0;
    f[2] = 0; f[3] = 0; f[4] = 0; f[5] = 100;
    isotp_on_frame(&l, f, 64, 0);
    CHECK_EQ(isotp_rx_status(&l), ISOTP_IDLE);
    CHECK_EQ(c.n, 0);

    /* A valid escape SF of 10 bytes in a 12-byte frame is accepted. */
    f[0] = 0x00;
    f[1] = 10;
    for (int i = 0; i < 10; i++) f[2 + i] = (uint8_t)(0xA0 + i);
    isotp_on_frame(&l, f, 12, 0);
    CHECK_EQ(isotp_rx_take(&l), 10);
    CHECK_EQ(buf[9], 0xA9);

    /* 32-bit FF_DL escape above rx_cap (300) is refused with FC.OVFLW. */
    memset(f, 0, sizeof(f));
    f[0] = 0x10;
    f[4] = 0x20; /* 8192 */
    isotp_on_frame(&l, f, 64, 0);
    CHECK_EQ(c.n, 1);
    CHECK_EQ(c.data[0][0], 0x32);
    CHECK_EQ(isotp_rx_status(&l), ISOTP_ERR_OVERFLOW);
    isotp_rx_take(&l);
}

/* ── 32-bit FF_DL (> 4095) and Extended / Mixed Addressing tests ─────────── */

static void ff32_wire_layout_and_stmin(void)
{
    isotp_link_t l;
    capture_t c;
    uint8_t buf[8];

    /* Classic CAN (TX_DL 8), 5000 bytes: 10 00 00 00 13 88 + 2 data bytes. */
    raw_link_dl(&l, &c, buf, sizeof(buf), 8);
    fill(5000u, 21u);
    CHECK_EQ(isotp_send(&l, msg, 5000u, 1000u), ISOTP_BUSY);
    CHECK_EQ(c.n, 1);
    CHECK_EQ(c.len[0], 8);
    CHECK_EQ(c.data[0][0], 0x10);
    CHECK_EQ(c.data[0][1], 0x00);
    CHECK_EQ(c.data[0][2], 0x00);
    CHECK_EQ(c.data[0][3], 0x00);
    CHECK_EQ(c.data[0][4], 0x13);
    CHECK_EQ(c.data[0][5], 0x88);
    CHECK_EQ(c.data[0][6], msg[0]);
    CHECK_EQ(c.data[0][7], msg[1]);

    /* Verify STmin after 32-bit FF does NOT falsely stall CF #1. */
    const uint8_t cts_5ms[] = { 0x30, 0x00, 0x05 };
    isotp_on_frame(&l, cts_5ms, 3, 1500u);
    CHECK_EQ(c.n, 2); /* CF #1 sent immediately */
    CHECK_EQ(c.data[1][0], 0x21);
    CHECK_EQ(c.data[1][1], msg[2]);

    /* CAN FD (TX_DL 64), 4096 bytes: 10 00 00 00 10 00 + 58 data bytes. */
    raw_link_dl(&l, &c, buf, sizeof(buf), 64);
    fill(4096u, 22u);
    CHECK_EQ(isotp_send(&l, msg, 4096u, 0u), ISOTP_BUSY);
    CHECK_EQ(c.len[0], 64);
    CHECK_EQ(c.data[0][0], 0x10);
    CHECK_EQ(c.data[0][1], 0x00);
    CHECK_EQ(c.data[0][2], 0x00);
    CHECK_EQ(c.data[0][3], 0x00);
    CHECK_EQ(c.data[0][4], 0x10);
    CHECK_EQ(c.data[0][5], 0x00);
    CHECK(memcmp(&c.data[0][6], msg, 58u) == 0);
}

static void ff32_classic_and_fd_transfers(void)
{
    const uint32_t sizes[] = { 4096u, 4097u, 5000u, 8192u, 16384u };
    for (size_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        CHECK(transfer_dl(sizes[i], 0, 0, 64));
        CHECK(transfer_dl(sizes[i], 8, 0xF2, 12));
    }
    /* Classic CAN 32-bit FF_DL end-to-end (5000 bytes). */
    CHECK(transfer_dl(5000u, 16, 0, 8));
}

static int pair_transfer_addr(isotp_addr_mode_t mode, uint32_t len, uint8_t tx_dl)
{
    pair_t p;
    if (tx_dl > 8u)
        vbus_init_fd(&p.bus, 500000u, 2000000u);
    else
        vbus_init(&p.bus, 500000u);

    isotp_config_t a = {
        .tx_id = TESTER_ID, .rx_id = ECU_ID, .rx_buf = p.tester_rx, .rx_cap = TEST_BUF_MAX,
        .padding = 0xCC, .tx_dl = tx_dl, .addr_mode = mode, .tx_addr = 0xF1u, .rx_addr = 0x55u,
    };
    isotp_config_t b = {
        .tx_id = ECU_ID, .rx_id = TESTER_ID, .rx_buf = p.ecu_rx, .rx_cap = TEST_BUF_MAX,
        .block_size = 8u, .st_min = 0xF1u, .padding = 0xCC, .tx_dl = tx_dl,
        .addr_mode = mode, .tx_addr = 0x55u, .rx_addr = 0xF1u,
    };
    vbus_node_t *na = vbus_attach(&p.bus, &a, ECU_ID);
    vbus_node_t *nb = vbus_attach(&p.bus, &b, TESTER_ID);
    isotp_init(&p.tester, &a);
    isotp_init(&p.ecu, &b);
    vbus_bind(na, &p.tester);
    vbus_bind(nb, &p.ecu);

    fill(len, len * 17u + (unsigned)mode);
    isotp_send(&p.tester, msg, len, p.bus.now_us);
    run_until_idle(&p, 20000000u);
    const int32_t got = isotp_rx_take(&p.ecu);
    return isotp_tx_status(&p.tester) == ISOTP_DONE && got == (int32_t)len &&
           memcmp(p.ecu_rx, msg, len) == 0;
}

static void extended_and_mixed_addressing(void)
{
    /* Table 12/13/14 boundaries with N_TA / N_AE:
     * Classic SF 1..6, FD escape SF 7..61 (61 max for TX_DL=64), 12-bit FF, and 32-bit FF. */
    const uint32_t classic_sizes[] = { 1u, 6u, 7u, 15u, 200u, 4096u };
    for (size_t i = 0; i < sizeof(classic_sizes) / sizeof(classic_sizes[0]); i++) {
        CHECK(pair_transfer_addr(ISOTP_ADDR_EXTENDED, classic_sizes[i], 8u));
        CHECK(pair_transfer_addr(ISOTP_ADDR_MIXED, classic_sizes[i], 8u));
    }

    const uint32_t fd_sizes[] = { 1u, 6u, 7u, 9u, 10u, 61u, 62u, 63u, 500u, 4095u, 4096u, 8192u };
    for (size_t i = 0; i < sizeof(fd_sizes) / sizeof(fd_sizes[0]); i++) {
        CHECK(pair_transfer_addr(ISOTP_ADDR_EXTENDED, fd_sizes[i], 64u));
        CHECK(pair_transfer_addr(ISOTP_ADDR_MIXED, fd_sizes[i], 64u));
    }

    /* Raw wire layout + foreign address byte filtering for Extended Addressing. */
    isotp_link_t l;
    capture_t c;
    static uint8_t buf[64];
    memset(&c, 0, sizeof(c));
    isotp_config_t cfg = {
        .tx_id = 1u, .rx_id = 2u, .send = capture_send, .user = &c,
        .rx_buf = buf, .rx_cap = sizeof(buf), .padding = 0xCC, .tx_dl = 64u,
        .addr_mode = ISOTP_ADDR_EXTENDED, .tx_addr = 0xAAu, .rx_addr = 0xBBu,
    };
    isotp_init(&l, &cfg);

    /* 7-byte payload with EXT addressing requires FD escape SF [AA 00 07 ...], CAN_DL=12. */
    fill(7u, 99u);
    CHECK_EQ(isotp_send(&l, msg, 7u, 0u), ISOTP_DONE);
    CHECK_EQ(c.len[0], 12);
    CHECK_EQ(c.data[0][0], 0xAAu);
    CHECK_EQ(c.data[0][1], 0x00u);
    CHECK_EQ(c.data[0][2], 7u);
    CHECK(memcmp(&c.data[0][3], msg, 7u) == 0);

    /* Foreign N_TA (0x99 != 0xBB) is ignored; matching N_TA (0xBB) is accepted. */
    const uint8_t foreign_sf[] = { 0x99u, 0x02u, 0x10u, 0x03u, 0xCCu, 0xCCu, 0xCCu, 0xCCu };
    const uint8_t match_sf[] = { 0xBBu, 0x02u, 0x10u, 0x03u, 0xCCu, 0xCCu, 0xCCu, 0xCCu };
    isotp_on_frame(&l, foreign_sf, 8u, 0u);
    CHECK_EQ(isotp_rx_take(&l), -1);
    isotp_on_frame(&l, match_sf, 8u, 10u);
    CHECK_EQ(isotp_rx_take(&l), 2);
}

static void strict_2016_conformance_checks(void)
{
    isotp_link_t l;
    capture_t c;
    static uint8_t buf[300], f[64];

    /* 1. Over-padded CAN FD SF (SF_DL=10 sent in CAN_DL=64 instead of 12) must be ignored. */
    raw_link_dl(&l, &c, buf, sizeof(buf), 64u);
    memset(f, 0xCC, sizeof(f));
    f[0] = 0x00u;
    f[1] = 10u;
    isotp_on_frame(&l, f, 64u, 0u);
    CHECK_EQ(isotp_rx_take(&l), -1);

    /* 2. Over-padded last CAN FD CF (12 bytes left sent in CAN_DL=64 instead of 16) is ignored. */
    memset(f, 0xAA, sizeof(f));
    f[0] = 0x10u;
    f[1] = 74u; /* 62 bytes in FF + 12 bytes in CF1 */
    isotp_on_frame(&l, f, 64u, 0u);
    f[0] = 0x21u;
    isotp_on_frame(&l, f, 64u, 1u); /* should be CAN_DL=16, not 64 */
    CHECK_EQ(isotp_rx_status(&l), ISOTP_BUSY);
    isotp_on_frame(&l, f, 16u, 2u); /* exact CAN_DL=16 succeeds */
    CHECK_EQ(isotp_rx_take(&l), 74);

    /* 3. Reserved FlowStatus (FS = 3..15) aborts TX with ISOTP_ERR_INVALID_FS. */
    raw_link_dl(&l, &c, buf, sizeof(buf), 8u);
    fill(30u, 55u);
    CHECK_EQ(isotp_send(&l, msg, 30u, 0u), ISOTP_BUSY);
    const uint8_t fc_reserved[] = { 0x33u, 0x00u, 0x00u };
    isotp_on_frame(&l, fc_reserved, 3u, 10u);
    CHECK_EQ(isotp_tx_status(&l), ISOTP_ERR_INVALID_FS);
}

static void fd_consecutive_frame_length_checks(void)
{
    isotp_link_t l;
    capture_t c;
    static uint8_t buf[300], f[64];
    raw_link(&l, &c, buf, sizeof(buf));

    /* FF_DL 63 with RX_DL 64 is the smallest valid FD first frame. */
    memset(f, 0, sizeof(f));
    f[0] = 0x10;
    f[1] = 200;
    for (int i = 2; i < 64; i++) f[i] = (uint8_t)i;
    isotp_on_frame(&l, f, 64, 0);
    CHECK_EQ(isotp_rx_status(&l), ISOTP_BUSY);
    CHECK_EQ(c.n, 1); /* FC.CTS */

    /* A CF shorter than RX_DL that is not the last one is ignored... */
    memset(f, 0x11, sizeof(f));
    f[0] = 0x21;
    isotp_on_frame(&l, f, 32, 1);
    /* ...and so is one longer than RX_DL (none here) or a classic 8-byte one. */
    isotp_on_frame(&l, f, 8, 2);
    CHECK_EQ(isotp_rx_status(&l), ISOTP_BUSY);

    /* Correct frames complete the message: 62 + 63 + 63 + 12. */
    isotp_on_frame(&l, f, 64, 3);
    f[0] = 0x22;
    isotp_on_frame(&l, f, 64, 4);
    f[0] = 0x23;
    isotp_on_frame(&l, f, 12, 5); /* last CF too short for 12 bytes: ignored */
    CHECK_EQ(isotp_rx_status(&l), ISOTP_BUSY);
    isotp_on_frame(&l, f, 16, 6);
    CHECK_EQ(isotp_rx_take(&l), 200);
    CHECK_EQ(buf[61], 63);
    CHECK_EQ(buf[62], 0x11);
    CHECK_EQ(buf[199], 0x11);

    /* Classic RX_DL: a 12-byte CF is longer than RX_DL and ignored. */
    raw_link(&l, &c, buf, sizeof(buf));
    const uint8_t ff[] = { 0x10, 20, 1, 2, 3, 4, 5, 6 };
    isotp_on_frame(&l, ff, 8, 0);
    memset(f, 0x22, sizeof(f));
    f[0] = 0x21;
    isotp_on_frame(&l, f, 12, 1);
    CHECK_EQ(isotp_rx_status(&l), ISOTP_BUSY);
    isotp_on_frame(&l, f, 8, 2);
    f[0] = 0x22;
    isotp_on_frame(&l, f, 8, 3);
    CHECK_EQ(isotp_rx_take(&l), 20);
}

static void fd_invalid_tx_dl(void)
{
    isotp_link_t l;
    capture_t c;
    uint8_t buf[8];
    const uint8_t bad[] = { 1, 7, 9, 10, 40, 63, 65, 255 };
    for (size_t i = 0; i < sizeof(bad); i++) {
        raw_link_dl(&l, &c, buf, sizeof(buf), bad[i]);
        CHECK_EQ(isotp_send(&l, msg, 3, 0), ISOTP_ERR_INVALID);
    }
    CHECK_EQ(c.n, 0);
}

static void fd_fuzz_random_frames(void)
{
    isotp_link_t l;
    capture_t c;
    static uint8_t buf[100];
    raw_link_dl(&l, &c, buf, sizeof(buf), 64);
    srand(19);
    static const uint8_t lens[] = { 0, 1, 3, 7, 8, 9, 12, 16, 20, 24, 32, 48, 64 };
    uint8_t f[64];
    for (int i = 0; i < 200000; i++) {
        const uint8_t len = lens[rand() % (int)sizeof(lens)];
        for (int k = 0; k < 64; k++) f[k] = (uint8_t)rand();
        if (len) f[0] = (uint8_t)((f[0] & (rand() % 2 ? 0x30 : 0x3F)) | ((rand() % 4) << 4));
        if (len > 1 && rand() % 2) f[1] = (uint8_t)(rand() % 70);
        isotp_on_frame(&l, f, len, (uint32_t)i * 100u);
        isotp_poll(&l, (uint32_t)i * 100u);
        if (c.n > 60) c.n = 0;
        if (rand() % 50 == 0) isotp_rx_take(&l);
    }
    CHECK(1);
}

int main(void)
{
    RUN(stmin_encoding);
    RUN(single_frames);
    RUN(multi_frame_sizes);
    RUN(block_size_and_stmin_matrix);
    RUN(sequence_number_wraps);
    RUN(stmin_is_respected);
    RUN(receiver_overflow);
    RUN(lost_flow_control_times_out);
    RUN(lost_consecutive_frame_is_detected);
    RUN(lost_last_frame_times_out);
    RUN(full_duplex);
    RUN(flow_control_wait);
    RUN(mailbox_full_is_retried);
    RUN(invalid_frames_are_ignored);
    RUN(untaken_message_is_not_overwritten);
    RUN(timer_wraparound);
    RUN(fuzz_random_frames);
    RUN(can_dl_rounding);
    RUN(fd_single_frames);
    RUN(fd_single_frame_layout);
    RUN(fd_multi_frame_sizes);
    RUN(fd_block_size_and_stmin);
    RUN(fd_frame_layout);
    RUN(fd_mixed_peers);
    RUN(fd_receiver_overflow);
    RUN(fd_invalid_frames_are_ignored);
    RUN(fd_consecutive_frame_length_checks);
    RUN(fd_invalid_tx_dl);
    RUN(fd_fuzz_random_frames);
    RUN(ff32_wire_layout_and_stmin);
    RUN(ff32_classic_and_fd_transfers);
    RUN(extended_and_mixed_addressing);
    RUN(strict_2016_conformance_checks);
    return CHECK_DONE();
}

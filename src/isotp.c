#include "isotp.h"

#include <string.h>

enum { PCI_SF = 0x0, PCI_FF = 0x1, PCI_CF = 0x2, PCI_FC = 0x3 };
enum { FS_CTS = 0, FS_WAIT = 1, FS_OVFLW = 2 };
enum { TX_IDLE, TX_WAIT_FC, TX_SEND_CF };
enum { RX_IDLE, RX_RECEIVING, RX_DONE };

#if ISOTP_MAX_DL != 8 && ISOTP_MAX_DL != 64
#error "ISOTP_MAX_DL must be 8 (classic CAN) or 64 (CAN FD)"
#endif

/* Fill byte for CAN FD frames over 8 bytes when the link has no padding
 * configured: ISO 15765-2:2016 requires them padded, 0xCC recommended. */
#define FD_FILL 0xCCu

/* Wrap-safe "now has reached t" for a free-running 32-bit microsecond clock. */
static bool reached(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

/* Address information prefix size: 0 for normal addressing, 1 for N_TA/N_AE. */
static uint8_t addr_off(const isotp_link_t *l)
{
    return (uint8_t)(l->cfg.addr_mode == ISOTP_ADDR_NORMAL ? 0u : 1u);
}

static void put_addr(const isotp_link_t *l, uint8_t *f)
{
    if (l->cfg.addr_mode != ISOTP_ADDR_NORMAL)
        f[0] = l->cfg.tx_addr;
}

uint32_t isotp_stmin_to_us(uint8_t raw)
{
    if (raw <= 0x7F) return (uint32_t)raw * 1000u;
    if (raw >= 0xF1 && raw <= 0xF9) return (uint32_t)(raw - 0xF0) * 100u;
    return 127000u;
}

uint8_t isotp_can_dl(uint8_t n)
{
    if (n <= 8) return n;
    if (n <= 24) return (uint8_t)((n + 3u) & ~3u); /* 12, 16, 20, 24 */
    if (n <= 32) return 32;
    if (n <= 48) return 48;
    return 64;
}

static bool valid_can_dl(uint8_t n) { return n <= ISOTP_MAX_DL && isotp_can_dl(n) == n; }

/* Sends f[0..used): frames up to 8 bytes are padded to 8 if configured,
 * longer (FD) frames always up to the next valid CAN FD length. f must
 * hold ISOTP_MAX_DL bytes. */
static int emit(isotp_link_t *l, uint8_t *f, uint8_t used)
{
    uint8_t len = used;
    if (used > 8) {
        len = isotp_can_dl(used);
        memset(f + used, l->cfg.padding >= 0 ? (uint8_t)l->cfg.padding : FD_FILL, (size_t)(len - used));
    } else if (l->cfg.padding >= 0) {
        memset(f + used, (uint8_t)l->cfg.padding, (size_t)(8 - used));
        len = 8;
    }
    return l->cfg.send(l->cfg.user, l->cfg.tx_id, f, len);
}

static int send_fc(isotp_link_t *l, uint8_t fs)
{
    const uint8_t ai = addr_off(l);
    uint8_t f[ISOTP_MAX_DL];
    put_addr(l, f);
    f[ai] = (uint8_t)(PCI_FC << 4 | fs);
    f[ai + 1u] = l->cfg.block_size;
    f[ai + 2u] = l->cfg.st_min;
    return emit(l, f, (uint8_t)(ai + 3u));
}

void isotp_init(isotp_link_t *l, const isotp_config_t *cfg)
{
    memset(l, 0, sizeof(*l));
    l->cfg = *cfg;
    if (!l->cfg.n_bs_ms) l->cfg.n_bs_ms = 1000;
    if (!l->cfg.n_cr_ms) l->cfg.n_cr_ms = 1000;
    if (!l->cfg.wft_max) l->cfg.wft_max = 8;
    if (!l->cfg.tx_dl) l->cfg.tx_dl = 8;
}

/* Payload bytes per frame for 12-bit FF, 32-bit escape FF, and CF. */
static uint8_t ff12_payload(uint8_t dl, uint8_t ai) { return (uint8_t)(dl - 2u - ai); }
static uint8_t ff32_payload(uint8_t dl, uint8_t ai) { return (uint8_t)(dl - 6u - ai); }
static uint8_t cf_payload(uint8_t dl, uint8_t ai) { return (uint8_t)(dl - 1u - ai); }

/* ── transmitter ─────────────────────────────────────────────────────────── */

static void tx_pump(isotp_link_t *l, uint32_t now)
{
    const uint8_t ai = addr_off(l);
    const uint8_t max = cf_payload(l->cfg.tx_dl, ai);

    while (l->tx_state == TX_SEND_CF && reached(now, l->tx_due_us)) {
        uint8_t f[ISOTP_MAX_DL];
        const uint32_t left = l->tx_len - l->tx_off;
        const uint8_t n = left < max ? (uint8_t)left : max;
        put_addr(l, f);
        f[ai] = (uint8_t)(PCI_CF << 4 | l->tx_sn);
        memcpy(&f[ai + 1u], l->tx_data + l->tx_off, n);
        if (emit(l, f, (uint8_t)(ai + 1u + n)) != 0)
            return; /* mailbox full: retry on next poll */

        l->tx_sent_cf = 1;
        l->tx_off += n;
        l->tx_sn = (uint8_t)((l->tx_sn + 1u) & 0x0Fu);
        l->tx_last_cf_us = now;
        if (l->tx_off >= l->tx_len) {
            l->tx_state = TX_IDLE;
            l->tx_status = ISOTP_DONE;
            return;
        }
        if (l->tx_bs && --l->tx_bs_left == 0) {
            l->tx_state = TX_WAIT_FC;
            l->tx_deadline_us = now + (uint32_t)l->cfg.n_bs_ms * 1000u;
            return;
        }
        l->tx_due_us = now + l->tx_st_us;
        if (l->tx_st_us)
            return; /* honour STmin: next CF on a later poll */
    }
}

isotp_status_t isotp_send(isotp_link_t *l, const uint8_t *data, uint32_t len, uint32_t now_us)
{
    if (!l)
        return ISOTP_ERR_INVALID;
    if (l->tx_state != TX_IDLE)
        return ISOTP_BUSY;
    const uint8_t dl = l->cfg.tx_dl;
    if (len == 0 || len > ISOTP_MAX_LEN || !data || dl < 8 || !valid_can_dl(dl) ||
        (unsigned)l->cfg.addr_mode > (unsigned)ISOTP_ADDR_MIXED)
        return ISOTP_ERR_INVALID;

    const uint8_t ai = addr_off(l);
    uint8_t f[ISOTP_MAX_DL];
    put_addr(l, f);

    if (len <= (uint32_t)(7u - ai)) {
        /* Up to (7 - ai) bytes: 1-byte SF PCI, CAN_DL <= 8 (also on CAN FD). */
        f[ai] = (uint8_t)(PCI_SF << 4 | len);
        memcpy(&f[ai + 1u], data, (size_t)len);
        if (emit(l, f, (uint8_t)(ai + 1u + len)) != 0)
            return ISOTP_BUSY; /* caller may retry */
        return l->tx_status = ISOTP_DONE;
    }
#if ISOTP_MAX_DL > 8
    if (dl > 8 && len <= (uint32_t)(dl - 2u - ai)) {
        /* CAN FD single frame: SF_DL escape, 0x00 then an 8-bit length;
         * emit() pads to the smallest CAN FD length that fits (Table 13). */
        f[ai] = PCI_SF << 4;
        f[ai + 1u] = (uint8_t)len;
        memcpy(&f[ai + 2u], data, (size_t)len);
        if (emit(l, f, (uint8_t)(ai + 2u + len)) != 0)
            return ISOTP_BUSY;
        return l->tx_status = ISOTP_DONE;
    }
#endif

    /* First frame, always a full TX_DL frame: the receiver takes RX_DL
     * from its length. Use 12-bit FF_DL up to 4095, 32-bit escape above. */
    uint8_t n;
    if (len <= ISOTP_MAX_LEN_12BIT) {
        n = ff12_payload(dl, ai);
        f[ai] = (uint8_t)(PCI_FF << 4 | (len >> 8));
        f[ai + 1u] = (uint8_t)(len & 0xFFu);
        memcpy(&f[ai + 2u], data, n);
    } else {
        n = ff32_payload(dl, ai);
        f[ai] = PCI_FF << 4;
        f[ai + 1u] = 0u;
        f[ai + 2u] = (uint8_t)(len >> 24);
        f[ai + 3u] = (uint8_t)(len >> 16);
        f[ai + 4u] = (uint8_t)(len >> 8);
        f[ai + 5u] = (uint8_t)(len & 0xFFu);
        memcpy(&f[ai + 6u], data, n);
    }
    if (emit(l, f, dl) != 0)
        return ISOTP_BUSY;

    l->tx_data = data;
    l->tx_len = len;
    l->tx_off = n;
    l->tx_sn = 1;
    l->tx_wft = 0;
    l->tx_sent_cf = 0;
    l->tx_state = TX_WAIT_FC;
    l->tx_deadline_us = now_us + (uint32_t)l->cfg.n_bs_ms * 1000u;
    return l->tx_status = ISOTP_BUSY;
}

static void on_fc(isotp_link_t *l, const uint8_t *d, uint8_t len, uint32_t now)
{
    const uint8_t ai = addr_off(l);
    if (l->tx_state != TX_WAIT_FC || len < (uint8_t)(ai + 3u))
        return;
    switch (d[ai] & 0x0Fu) {
    case FS_CTS:
        l->tx_bs = d[ai + 1u];
        l->tx_bs_left = d[ai + 1u];
        l->tx_st_us = isotp_stmin_to_us(d[ai + 2u]);
        l->tx_wft = 0;
        l->tx_state = TX_SEND_CF;
        /* STmin separates consecutive frames, also across a block
         * boundary; the very first CF after the FF may go immediately. */
        l->tx_due_us = !l->tx_sent_cf ? now : l->tx_last_cf_us + l->tx_st_us;
        if (reached(now, l->tx_due_us))
            l->tx_due_us = now;
        tx_pump(l, now);
        break;
    case FS_WAIT:
        if (++l->tx_wft > l->cfg.wft_max) {
            l->tx_state = TX_IDLE;
            l->tx_status = ISOTP_ERR_WFT_OVRN;
        } else {
            l->tx_deadline_us = now + (uint32_t)l->cfg.n_bs_ms * 1000u;
        }
        break;
    case FS_OVFLW:
        l->tx_state = TX_IDLE;
        l->tx_status = ISOTP_ERR_OVERFLOW;
        break;
    default:
        /* ISO 15765-2:2016 Clause 9.6.5.2: reserved FS aborts transmission. */
        l->tx_state = TX_IDLE;
        l->tx_status = ISOTP_ERR_INVALID_FS;
        break;
    }
}

/* ── receiver ────────────────────────────────────────────────────────────── */

static void rx_fail(isotp_link_t *l, isotp_status_t why)
{
    l->rx_state = RX_IDLE;
    l->rx_fc_pending = 0;
    l->rx_status = why;
}

static void rx_flow(isotp_link_t *l, uint8_t fs)
{
    l->rx_fc_pending = send_fc(l, fs) ? (uint8_t)(fs + 1u) : 0u;
}

static void on_sf(isotp_link_t *l, const uint8_t *d, uint8_t len)
{
    const uint8_t ai = addr_off(l);
    uint8_t n = (uint8_t)(d[ai] & 0x0Fu);
    uint8_t off = (uint8_t)(ai + 1u);

    if (len > 8u) {
        /* CAN FD single frame (Table 13): low nibble 0 escapes to an 8-bit
         * SF_DL, minimum (8 - ai), padded to the exact smallest valid CAN_DL. */
        if (n != 0u || len < (uint8_t)(ai + 2u))
            return;
        n = d[ai + 1u];
        off = (uint8_t)(ai + 2u);
        if (n < (uint8_t)(8u - ai) || n > (uint8_t)(len - off) ||
            isotp_can_dl((uint8_t)(off + n)) != len)
            return;
    } else if (n == 0u || n > (uint8_t)(7u - ai) || len < (uint8_t)(off + n)) {
        return;
    }

    if (n > l->cfg.rx_cap) {
        rx_fail(l, ISOTP_ERR_OVERFLOW);
        return;
    }
    l->rx_fc_pending = 0;
    memcpy(l->cfg.rx_buf, &d[off], n);
    l->rx_len = n;
    l->rx_state = RX_DONE;
    l->rx_status = ISOTP_DONE;
}

static void on_ff(isotp_link_t *l, const uint8_t *d, uint8_t len, uint32_t now)
{
    /* The first frame's length is RX_DL for the whole message. */
    if (len < 8u)
        return;

    const uint8_t ai = addr_off(l);
    uint32_t total = (uint32_t)(((uint32_t)(d[ai] & 0x0Fu) << 8) | d[ai + 1u]);
    uint8_t off;

    if (total == 0u) {
        /* 32-bit FF_DL escape (Clause 9.6.3.2): only legal for FF_DL > 4095. */
        if (len < (uint8_t)(ai + 6u))
            return;
        total = ((uint32_t)d[ai + 2u] << 24) | ((uint32_t)d[ai + 3u] << 16) |
                ((uint32_t)d[ai + 4u] << 8) | (uint32_t)d[ai + 5u];
        if (total <= ISOTP_MAX_LEN_12BIT)
            return;
        off = (uint8_t)(ai + 6u);
    } else {
        /* Table 14 FF_DLmin: (8 - ai) on classic CAN, (RX_DL - 1 - ai) on FD. */
        const uint32_t ff_min =
            (len == 8u) ? (uint32_t)(8u - ai) : (uint32_t)(len - 1u - ai);
        if (total < ff_min)
            return;
        off = (uint8_t)(ai + 2u);
    }

    if (total > ISOTP_MAX_LEN || total > l->cfg.rx_cap) {
        rx_fail(l, ISOTP_ERR_OVERFLOW);
        rx_flow(l, FS_OVFLW);
        return;
    }

    const uint8_t n = (uint8_t)(len - off);
    memcpy(l->cfg.rx_buf, &d[off], n);
    l->rx_dl = len;
    l->rx_len = total;
    l->rx_off = n;
    l->rx_sn = 1;
    l->rx_bs_count = 0;
    l->rx_fc_pending = 0;
    l->rx_state = RX_RECEIVING;
    l->rx_status = ISOTP_BUSY;
    l->rx_deadline_us = now + (uint32_t)l->cfg.n_cr_ms * 1000u;
    rx_flow(l, FS_CTS);
}

static void on_cf(isotp_link_t *l, const uint8_t *d, uint8_t len, uint32_t now)
{
    if (l->rx_state != RX_RECEIVING)
        return;

    const uint8_t ai = addr_off(l);
    if ((d[ai] & 0x0Fu) != l->rx_sn) {
        rx_fail(l, ISOTP_ERR_WRONG_SN);
        return;
    }

    const uint32_t left = l->rx_len - l->rx_off;
    const uint8_t max = cf_payload(l->rx_dl, ai);
    const uint8_t n = left < max ? (uint8_t)left : max;
    const uint8_t min_used = (uint8_t)(ai + 1u + n);

    /* Non-last CFs must fill RX_DL; the last CF must carry at least all remaining
     * bytes, and when > 8 bytes must match the smallest valid CAN FD CAN_DL. */
    if (len > l->rx_dl || len < min_used || (len > 8u && isotp_can_dl(min_used) != len))
        return;

    memcpy(l->cfg.rx_buf + l->rx_off, &d[ai + 1u], n);
    l->rx_off += n;
    l->rx_sn = (uint8_t)((l->rx_sn + 1u) & 0x0Fu);
    l->rx_deadline_us = now + (uint32_t)l->cfg.n_cr_ms * 1000u;

    if (l->rx_off >= l->rx_len) {
        l->rx_state = RX_DONE;
        l->rx_status = ISOTP_DONE;
    } else if (l->cfg.block_size && ++l->rx_bs_count == l->cfg.block_size) {
        l->rx_bs_count = 0;
        rx_flow(l, FS_CTS);
    }
}

void isotp_on_frame(isotp_link_t *l, const uint8_t *data, uint8_t len, uint32_t now_us)
{
    if (!l || !data || len == 0 || !valid_can_dl(len))
        return;

    const uint8_t ai = addr_off(l);
    if (ai != 0u) {
        if (len < 2u || data[0] != l->cfg.rx_addr)
            return;
    }

    const uint8_t pci = (uint8_t)(data[ai] >> 4);
    if (pci == PCI_FC) {
        on_fc(l, data, len, now_us);
        return;
    }
    /* An untaken message is never overwritten: the application reads
     * rx_buf after isotp_rx_take() without copying it. */
    if (l->rx_state == RX_DONE)
        return;

    switch (pci) {
    case PCI_SF: on_sf(l, data, len); break;          /* also aborts a reception in progress */
    case PCI_FF: on_ff(l, data, len, now_us); break;  /* likewise restarts reception */
    case PCI_CF: on_cf(l, data, len, now_us); break;
    default: break;
    }
}

void isotp_poll(isotp_link_t *l, uint32_t now_us)
{
    if (l->tx_state == TX_WAIT_FC && reached(now_us, l->tx_deadline_us)) {
        l->tx_state = TX_IDLE;
        l->tx_status = ISOTP_ERR_TIMEOUT_BS;
    }
    tx_pump(l, now_us);

    if (l->rx_fc_pending)
        rx_flow(l, (uint8_t)(l->rx_fc_pending - 1u));
    if (l->rx_state == RX_RECEIVING && reached(now_us, l->rx_deadline_us))
        rx_fail(l, ISOTP_ERR_TIMEOUT_CR);
}

isotp_status_t isotp_tx_status(const isotp_link_t *l) { return l->tx_status; }
isotp_status_t isotp_rx_status(const isotp_link_t *l) { return l->rx_status; }

int32_t isotp_rx_take(isotp_link_t *l)
{
    if (l->rx_state == RX_DONE) {
        l->rx_state = RX_IDLE;
        l->rx_status = ISOTP_IDLE;
        return (int32_t)l->rx_len;
    }
    if (l->rx_state == RX_IDLE && l->rx_status != ISOTP_IDLE)
        l->rx_status = ISOTP_IDLE; /* clear a reported error */
    return -1;
}

const char *isotp_status_str(isotp_status_t s)
{
    switch (s) {
    case ISOTP_IDLE: return "idle";
    case ISOTP_BUSY: return "busy";
    case ISOTP_DONE: return "done";
    case ISOTP_ERR_TIMEOUT_BS: return "timeout N_Bs";
    case ISOTP_ERR_TIMEOUT_CR: return "timeout N_Cr";
    case ISOTP_ERR_WRONG_SN: return "wrong sequence number";
    case ISOTP_ERR_OVERFLOW: return "buffer overflow";
    case ISOTP_ERR_WFT_OVRN: return "too many FC.WAIT";
    case ISOTP_ERR_INVALID_FS: return "invalid flow status";
    case ISOTP_ERR_INVALID: return "invalid argument";
    }
    return "?";
}

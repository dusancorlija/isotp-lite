/*
 * isotp.h - ISO 15765-2:2016 (ISO-TP) transport layer for classic CAN and CAN FD.
 *
 * - Normal, extended (N_TA), and mixed (N_AE) addressing, full duplex:
 *   a link can send and receive a message at the same time.
 * - No dynamic memory, no global state, no OS dependency. The caller owns
 *   the buffers and supplies the time in microseconds.
 * - Messages up to ISOTP_MAX_LEN (2^31 - 1 bytes via 32-bit FF_DL escape).
 * - Classic CAN (8-byte frames) and CAN FD (up to 64-byte frames) per
 *   ISO 15765-2:2016: TX_DL is configured per link, RX_DL is taken from each
 *   received first frame, so a link receives classic and FD peers alike.
 * - Supports block size, STmin (ms and 100 us ranges), FC.WAIT, FC.OVFLW,
 *   reserved FS abort, N_Bs / N_Cr timeouts, SN checking, and frame padding.
 *
 * Integration:
 *   1. isotp_init() once.
 *   2. Call isotp_on_frame() for every received CAN frame whose ID equals
 *      cfg.rx_id (from the RX interrupt or a queue).
 *   3. Call isotp_poll() periodically (e.g. every 1 ms, or when a TX mailbox
 *      frees up): it sends due consecutive frames and checks timeouts.
 *   4. isotp_send() starts a transmission; isotp_rx_take() collects a
 *      completed reception.
 *
 * Not thread-safe: call all functions from one context, or guard the link.
 */
#ifndef ISOTP_H
#define ISOTP_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ISOTP_MAX_LEN_12BIT 4095u
#define ISOTP_MAX_LEN       0x7FFFFFFFu /* 32-bit FF_DL escape; fits non-negative int32_t */
#define ISOTP_NO_PADDING    (-1)

/* Largest CAN frame this build handles: 64 for CAN FD, or define it as 8
 * for a classic-CAN-only build (smaller stack frames, FD frames ignored). */
#ifndef ISOTP_MAX_DL
#define ISOTP_MAX_DL 64
#endif

/* ISO 15765-2:2016 addressing formats. */
typedef enum {
    ISOTP_ADDR_NORMAL = 0,   /* 11-bit or 29-bit normal / normal-fixed (no prefix byte) */
    ISOTP_ADDR_EXTENDED = 1, /* byte 0 = N_TA (target address), N_PCI starts at byte 1 */
    ISOTP_ADDR_MIXED = 2,    /* byte 0 = N_AE (address extension), N_PCI starts at byte 1 */
} isotp_addr_mode_t;

/* Return 0 if the frame was queued, non-zero if the TX mailbox is full; the
 * link will retry on the next isotp_poll(). len is 1..8 on classic CAN; with
 * tx_dl > 8 it may also be 12, 16, 20, 24, 32, 48 or 64, which the driver
 * must send as a CAN FD frame (with bit-rate switching if desired). */
typedef int (*isotp_send_fn)(void *user, uint32_t can_id, const uint8_t *data, uint8_t len);

typedef enum {
    ISOTP_IDLE = 0,
    ISOTP_BUSY,
    ISOTP_DONE,
    ISOTP_ERR_TIMEOUT_BS,  /* sender: no flow control within N_Bs */
    ISOTP_ERR_TIMEOUT_CR,  /* receiver: no consecutive frame within N_Cr */
    ISOTP_ERR_WRONG_SN,    /* receiver: consecutive frame out of sequence */
    ISOTP_ERR_OVERFLOW,    /* receiver buffer too small / peer reported overflow */
    ISOTP_ERR_WFT_OVRN,    /* sender: too many FC.WAIT in a row */
    ISOTP_ERR_INVALID_FS,  /* sender: flow control with reserved FS (3..15) */
    ISOTP_ERR_INVALID,     /* bad arguments */
} isotp_status_t;

typedef struct {
    uint32_t tx_id;          /* identifier this node transmits on */
    uint32_t rx_id;          /* identifier this node listens to (informational) */
    isotp_send_fn send;
    void *user;

    uint8_t *rx_buf;         /* reassembly buffer */
    uint32_t rx_cap;

    uint8_t block_size;      /* BS we ask the peer for (0 = no limit) */
    uint8_t st_min;          /* STmin we ask the peer for, raw ISO encoding */
    uint8_t tx_dl;           /* TX_DL: 8 (classic, also when 0) or 12..64 (CAN FD) */
    int16_t padding;         /* fill byte for frames up to 8 bytes, or ISOTP_NO_PADDING;
                              * FD frames over 8 bytes are always padded (0xCC if none) */
    uint16_t n_bs_ms;        /* sender timeout waiting for FC (default 1000) */
    uint16_t n_cr_ms;        /* receiver timeout waiting for CF (default 1000) */
    uint8_t wft_max;         /* max consecutive FC.WAIT accepted (default 8) */
    isotp_addr_mode_t addr_mode; /* normal, extended (N_TA), or mixed (N_AE) */
    uint8_t tx_addr;         /* byte 0 N_TA/N_AE placed on every TX frame when addr_mode != NORMAL */
    uint8_t rx_addr;         /* byte 0 N_TA/N_AE expected on every RX frame when addr_mode != NORMAL */
} isotp_config_t;

typedef struct {
    isotp_config_t cfg;

    /* transmitter */
    const uint8_t *tx_data;
    uint32_t tx_len, tx_off;
    uint8_t tx_state, tx_sn, tx_bs, tx_bs_left, tx_wft, tx_sent_cf;
    uint32_t tx_st_us;       /* peer-requested separation time */
    uint32_t tx_due_us;      /* earliest time for next CF */
    uint32_t tx_last_cf_us;  /* when the previous CF was queued */
    uint32_t tx_deadline_us; /* N_Bs */
    isotp_status_t tx_status;

    /* receiver */
    uint32_t rx_len, rx_off;
    uint8_t rx_state, rx_sn, rx_bs_count;
    uint8_t rx_dl;           /* RX_DL learned from the first frame */
    uint8_t rx_fc_pending;   /* FC that could not be sent yet: 0 none, else FS+1 */
    uint32_t rx_deadline_us; /* N_Cr */
    isotp_status_t rx_status;
} isotp_link_t;

void isotp_init(isotp_link_t *l, const isotp_config_t *cfg);

/* Starts sending len bytes. data must stay valid until the status is no
 * longer ISOTP_BUSY. Returns ISOTP_BUSY, ISOTP_DONE (single frame sent),
 * or an error (ISOTP_ERR_INVALID also for an unsupported cfg.tx_dl). */
isotp_status_t isotp_send(isotp_link_t *l, const uint8_t *data, uint32_t len, uint32_t now_us);

void isotp_on_frame(isotp_link_t *l, const uint8_t *data, uint8_t len, uint32_t now_us);
void isotp_poll(isotp_link_t *l, uint32_t now_us);

isotp_status_t isotp_tx_status(const isotp_link_t *l);
isotp_status_t isotp_rx_status(const isotp_link_t *l);

/* If a message has been received, returns its length and re-arms the
 * receiver; the data is in cfg.rx_buf. Returns -1 if nothing is ready.
 * Any receive error is reported once through rx_status and cleared here. */
int32_t isotp_rx_take(isotp_link_t *l);

/* Smallest valid CAN / CAN FD data length >= n (n <= 64): 0..8, 12, 16,
 * 20, 24, 32, 48, 64. */
uint8_t isotp_can_dl(uint8_t n);

/* STmin raw byte -> microseconds. Reserved values map to 127 ms as the
 * standard requires. */
uint32_t isotp_stmin_to_us(uint8_t raw);

const char *isotp_status_str(isotp_status_t s);

#ifdef __cplusplus
}
#endif

#endif /* ISOTP_H */

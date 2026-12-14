#pragma once

/* The speedo's side of the update protocol (gu_protocol.h): takes a set of
 * images to their gauges, has them all installed together, and checks that
 * each gauge comes back on its new version. Plain C. Used by the speedo and
 * by the desktop test; the gauges don't call it.
 *
 * Until GU_TX_APPLYING nothing has been written to any gauge's flash, so
 * stopping there leaves every gauge as it was. */

#include "gu_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    GU_TX_IDLE,
    GU_TX_QUERY,      /* is every gauge there? */
    GU_TX_SENDING,
    GU_TX_APPLYING,
    GU_TX_WAITING,    /* for the gauges to restart and confirm */
    GU_TX_DONE,       /* every image installed */
    GU_TX_FAILED,     /* see each gauge's error */
};

typedef struct {
    /* What the gauge last said, updated in every phase */
    bool         seen;
    uint32_t     seen_ms;
    uint8_t      protocol, state, reported_error;
    bool         unconfirmed;
    gu_version_t version;

    /* The job, when there is one */
    bool           wanted;
    const uint8_t *header, *payload;
    gu_version_t   new_version;
    uint32_t       size, acked;     /* stream bytes */
    uint8_t        error;           /* GU_OK unless this gauge failed */
    bool           answered, ready, applied, finished;
} gu_tx_gauge_t;

/* Queues one frame; false if the transmit queue is full. */
typedef bool (*gu_tx_send_t)(uint16_t id, const uint8_t *data, uint8_t len);

typedef struct {
    gu_tx_send_t  send;
    uint8_t       phase, session, current;       /* current: target being sent */
    uint8_t       step;
    uint32_t      pos, block_end;
    uint32_t      phase_ms, step_ms, heard_ms;   /* when each began or last happened */
    gu_tx_gauge_t gauge[GU_GAUGE_COUNT + 1];     /* by target, [0] unused */
} gu_tx_t;

void gu_tx_init(gu_tx_t *t, gu_tx_send_t send);

/* Choose the images, then start. `header` and `payload` must stay valid until
 * the phase is DONE or FAILED. */
void gu_tx_clear(gu_tx_t *t);
bool gu_tx_add(gu_tx_t *t, const uint8_t *header, const uint8_t *payload);
void gu_tx_start(gu_tx_t *t, uint8_t session, uint32_t now_ms);   /* session != 0 */

bool gu_tx_busy(const gu_tx_t *t);
/* Stops if nothing has been installed yet; returns false if it is too late. */
bool gu_tx_abort(gu_tx_t *t);

/* Call every millisecond while busy. Sends at most `burst` data frames. */
void gu_tx_poll(gu_tx_t *t, uint32_t now_ms, int burst);
/* Feed every frame received. Returns true if it was a gauge's reply. */
bool gu_tx_frame(gu_tx_t *t, uint16_t id, const uint8_t *data, uint8_t len, uint32_t now_ms);
/* Ask every gauge for its version, when not busy. */
void gu_tx_query(gu_tx_t *t);

int gu_tx_percent(const gu_tx_t *t, uint8_t target);

#ifdef __cplusplus
}
#endif

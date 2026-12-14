#include "gu_sender.h"
#include <string.h>

#define QUERY_EVERY_MS     200
#define QUERY_TIMEOUT_MS   2000
#define START_EVERY_MS     100
#define SYNC_EVERY_MS      30      /* a block not acknowledged by then lost a frame */
#define CHECK_EVERY_MS     200
#define REPLY_TIMEOUT_MS   3000    /* no answer at all from the gauge being sent to */
#define CHECK_TIMEOUT_MS   20000   /* hashing and decompressing */
#define APPLY_EVERY_MS     100
#define APPLY_TIMEOUT_MS   3000
#define RESTART_EVERY_MS   1000
#define RESTART_TIMEOUT_MS 120000  /* install, restart, and up to 60 s on trial */

enum { STEP_START, STEP_BLOCK, STEP_ACK, STEP_CHECK };

void gu_tx_init(gu_tx_t *t, gu_tx_send_t send) {
    memset(t, 0, sizeof(*t));
    t->send = send;
}

bool gu_tx_busy(const gu_tx_t *t) {
    return t->phase >= GU_TX_QUERY && t->phase <= GU_TX_WAITING;
}

static bool command(gu_tx_t *t, uint8_t op, uint8_t target) {
    uint8_t d[3] = { op, target, op == GU_CMD_QUERY ? 0 : t->session };
    return t->send(GU_ID_COMMAND, d, sizeof(d));
}

static void enter(gu_tx_t *t, uint8_t phase, uint32_t now) {
    t->phase    = phase;
    t->phase_ms = now;
    t->step_ms  = now;
}

void gu_tx_clear(gu_tx_t *t) {
    if (gu_tx_busy(t)) return;
    for (int i = 1; i <= GU_GAUGE_COUNT; i++) {
        gu_tx_gauge_t *g = &t->gauge[i];
        g->wanted = g->answered = g->ready = g->applied = g->finished = false;
        g->header = g->payload = NULL;
        g->size = g->acked = 0;
        g->error = GU_OK;
    }
    t->current = 0;
    t->phase   = GU_TX_IDLE;
}

bool gu_tx_add(gu_tx_t *t, const uint8_t *header, const uint8_t *payload) {
    gu_header_t h;
    if (gu_tx_busy(t) || !gu_header_parse(header, &h) || h.target > GU_GAUGE_COUNT) return false;
    gu_tx_gauge_t *g = &t->gauge[h.target];
    g->wanted      = true;
    g->header      = header;
    g->payload     = payload;
    g->new_version = h.version;
    g->size        = GU_HEADER_SIZE + h.comp_size;
    return true;
}

void gu_tx_start(gu_tx_t *t, uint8_t session, uint32_t now) {
    if (gu_tx_busy(t)) return;
    t->session = session;
    enter(t, GU_TX_QUERY, now);
    command(t, GU_CMD_QUERY, GU_TARGET_ALL);
}

void gu_tx_query(gu_tx_t *t) {
    if (!gu_tx_busy(t)) command(t, GU_CMD_QUERY, GU_TARGET_ALL);
}

/* Before APPLY: one failure stops everything, and no gauge has changed. */
static void fail(gu_tx_t *t, uint8_t target, uint8_t error) {
    if (target) t->gauge[target].error = error;
    for (int i = 0; i < 3; i++) command(t, GU_CMD_ABORT, GU_TARGET_ALL);
    t->phase = GU_TX_FAILED;
}

bool gu_tx_abort(gu_tx_t *t) {
    if (!gu_tx_busy(t)) return true;
    if (t->phase >= GU_TX_APPLYING) return false;
    for (int i = 1; i <= GU_GAUGE_COUNT; i++)
        if (t->gauge[i].wanted) t->gauge[i].error = GU_ERR_ABORTED;
    fail(t, 0, GU_OK);
    return true;
}

static void step(gu_tx_t *t, uint8_t s, uint32_t now) {
    t->step    = s;
    t->step_ms = now;
}

static void send_start(gu_tx_t *t) {
    uint8_t d[8] = { GU_CMD_START, t->current, t->session, GU_PROTOCOL };
    gu_put_u32(d + 4, t->gauge[t->current].size);
    t->send(GU_ID_COMMAND, d, sizeof(d));
}

/* Move to the next gauge that still needs its image, or on to APPLY. */
static void next_gauge(gu_tx_t *t, uint32_t now) {
    for (uint8_t i = 1; i <= GU_GAUGE_COUNT; i++) {
        if (t->gauge[i].wanted && !t->gauge[i].ready) {
            t->current  = i;
            t->pos      = 0;
            t->heard_ms = now;
            step(t, STEP_START, now);
            send_start(t);
            return;
        }
    }
    t->current = 0;
    enter(t, GU_TX_APPLYING, now);
    command(t, GU_CMD_APPLY, GU_TARGET_ALL);
}

static void send_from(gu_tx_t *t, uint32_t offset, uint32_t now) {
    uint32_t size = t->gauge[t->current].size;
    uint32_t end  = (offset / GU_BLOCK_BYTES + 1) * GU_BLOCK_BYTES;
    t->pos       = offset;
    t->block_end = end < size ? end : size;
    step(t, STEP_BLOCK, now);
}

static bool send_data(gu_tx_t *t) {
    const gu_tx_gauge_t *g = &t->gauge[t->current];
    uint8_t  d[8];
    uint32_t left = t->block_end - t->pos;
    uint8_t  n    = (uint8_t)(left < GU_FRAME_BYTES ? left : GU_FRAME_BYTES);
    d[0] = gu_sequence(t->pos);
    for (uint8_t i = 0; i < n; i++) {
        uint32_t at = t->pos + i;
        d[1 + i] = at < GU_HEADER_SIZE ? g->header[at] : g->payload[at - GU_HEADER_SIZE];
    }
    if (!t->send(GU_ID_DATA, d, (uint8_t)(n + 1))) return false;
    t->pos += n;
    return true;
}

static bool due(gu_tx_t *t, uint32_t now, uint32_t every) {
    if (now - t->step_ms < every) return false;
    t->step_ms = now;
    return true;
}

static void poll_sending(gu_tx_t *t, uint32_t now, int burst) {
    if (t->step != STEP_BLOCK && now - t->heard_ms > REPLY_TIMEOUT_MS) {
        fail(t, t->current, GU_ERR_NO_REPLY);
        return;
    }
    switch (t->step) {
        case STEP_START:
            if (due(t, now, START_EVERY_MS)) send_start(t);
            break;
        case STEP_BLOCK:
            while (burst-- > 0 && t->pos < t->block_end && send_data(t)) { }
            if (t->pos == t->block_end) {
                t->heard_ms = now;      /* the gauge has been given nothing to answer until now */
                step(t, STEP_ACK, now);
            }
            break;
        case STEP_ACK:
            if (due(t, now, SYNC_EVERY_MS)) command(t, GU_CMD_SYNC, t->current);
            break;
        case STEP_CHECK:
            if (now - t->phase_ms > CHECK_TIMEOUT_MS) fail(t, t->current, GU_ERR_NO_REPLY);
            else if (due(t, now, CHECK_EVERY_MS)) command(t, GU_CMD_SYNC, t->current);
            break;
    }
}

static void finish_gauge(gu_tx_gauge_t *g, uint8_t error) {
    g->finished = true;
    g->error    = error;
}

void gu_tx_poll(gu_tx_t *t, uint32_t now, int burst) {
    int waiting = 0, failed = 0;
    switch (t->phase) {
        case GU_TX_QUERY:
            for (int i = 1; i <= GU_GAUGE_COUNT; i++)
                if (t->gauge[i].wanted && !t->gauge[i].answered) waiting++;
            if (!waiting) {
                enter(t, GU_TX_SENDING, now);
                next_gauge(t, now);
            } else if (now - t->phase_ms > QUERY_TIMEOUT_MS) {
                for (int i = 1; i <= GU_GAUGE_COUNT; i++)
                    if (t->gauge[i].wanted && !t->gauge[i].answered) t->gauge[i].error = GU_ERR_NO_REPLY;
                fail(t, 0, GU_OK);
            } else if (due(t, now, QUERY_EVERY_MS)) {
                command(t, GU_CMD_QUERY, GU_TARGET_ALL);
            }
            break;

        case GU_TX_SENDING:
            poll_sending(t, now, burst);
            break;

        case GU_TX_APPLYING:
            for (int i = 1; i <= GU_GAUGE_COUNT; i++)
                if (t->gauge[i].wanted && !t->gauge[i].applied) waiting++;
            if (waiting && now - t->phase_ms <= APPLY_TIMEOUT_MS) {
                if (due(t, now, APPLY_EVERY_MS)) command(t, GU_CMD_APPLY, GU_TARGET_ALL);
                break;
            }
            for (int i = 1; i <= GU_GAUGE_COUNT; i++)
                if (t->gauge[i].wanted && !t->gauge[i].applied) finish_gauge(&t->gauge[i], GU_ERR_NO_REPLY);
            if (waiting) command(t, GU_CMD_ABORT, GU_TARGET_ALL);   /* installing gauges ignore it */
            enter(t, GU_TX_WAITING, now);
            break;

        case GU_TX_WAITING:
            for (int i = 1; i <= GU_GAUGE_COUNT; i++) {
                gu_tx_gauge_t *g = &t->gauge[i];
                if (!g->wanted) continue;
                if (!g->finished && now - t->phase_ms > RESTART_TIMEOUT_MS) finish_gauge(g, GU_ERR_NO_REPLY);
                if (!g->finished) waiting++;
                else if (g->error) failed++;
            }
            if (!waiting) t->phase = failed ? GU_TX_FAILED : GU_TX_DONE;
            else if (due(t, now, RESTART_EVERY_MS)) command(t, GU_CMD_QUERY, GU_TARGET_ALL);
            break;

        default:
            break;
    }
}

static void on_version(gu_tx_t *t, gu_tx_gauge_t *g, const uint8_t *d, uint32_t now) {
    g->seen           = true;
    g->seen_ms        = now;
    g->protocol       = d[1];
    g->state          = d[2] & (uint8_t)~GU_UNCONFIRMED;
    g->unconfirmed    = (d[2] & GU_UNCONFIRMED) != 0;
    g->version.major  = d[3];
    g->version.minor  = d[4];
    g->version.patch  = (uint16_t)(d[5] | (d[6] << 8));
    g->reported_error = d[7];
    if (!g->wanted) return;

    if (t->phase == GU_TX_QUERY) {
        g->answered = true;
    } else if (t->phase == GU_TX_WAITING && g->applied && !g->finished &&
               g->state == GU_STATE_IDLE && !g->unconfirmed) {
        /* It has restarted and settled, or it failed to install */
        if (g->reported_error)                                  finish_gauge(g, g->reported_error);
        else if (!gu_version_equal(g->version, g->new_version)) finish_gauge(g, GU_ERR_NOT_APPLIED);
        else                                                    finish_gauge(g, GU_OK);
    }
}

static void on_ack(gu_tx_t *t, uint8_t target, gu_tx_gauge_t *g, const uint8_t *d, uint32_t now) {
    if (d[1] != t->session || !g->wanted) return;
    uint8_t  state = d[2], error = d[3];
    uint32_t next  = gu_get_u32(d + 4);

    if (t->phase == GU_TX_APPLYING) {
        if (state == GU_STATE_INSTALLING) g->applied = true;
        return;
    }
    if (t->phase != GU_TX_SENDING || target != t->current) return;
    t->heard_ms = now;
    if (state == GU_STATE_IDLE) {
        fail(t, target, error ? error : GU_ERR_NO_SESSION);
        return;
    }
    if (state == GU_STATE_RECEIVING) {
        if (next >= g->size) return;
        /* While a block is going out an ACK can only be a late one. */
        if (t->step == STEP_START || t->step == STEP_ACK) {
            g->acked = next;
            send_from(t, next, now);
        }
        return;
    }
    if (t->step == STEP_START) return;      /* left over from something else */
    g->acked = g->size;
    if (state == GU_STATE_READY) {
        g->ready = true;
        next_gauge(t, now);
    } else if (state == GU_STATE_CHECKING && t->step != STEP_CHECK) {
        t->phase_ms = now;
        step(t, STEP_CHECK, now);
    }
}

bool gu_tx_frame(gu_tx_t *t, uint16_t id, const uint8_t *d, uint8_t len, uint32_t now) {
    if (id <= GU_ID_REPLY_BASE || id > GU_ID_REPLY_BASE + GU_GAUGE_COUNT) return false;
    if (len != 8) return true;
    uint8_t        target = (uint8_t)(id - GU_ID_REPLY_BASE);
    gu_tx_gauge_t *g      = &t->gauge[target];
    if (d[0] == GU_REPLY_VERSION)  on_version(t, g, d, now);
    else if (d[0] == GU_REPLY_ACK) on_ack(t, target, g, d, now);
    return true;
}

int gu_tx_percent(const gu_tx_t *t, uint8_t target) {
    const gu_tx_gauge_t *g = &t->gauge[target];
    return g->size ? (int)((uint64_t)g->acked * 100 / g->size) : 0;
}

#include "live.h"

#include <string.h>

#define ID_OPMODE   2002
#define ID_LASTERR  2004
#define ID_STATUS   2005
#define ID_DERATE   2102
#define ID_UPTIME   2113    // came in together with PWMCONFIGERROR

bool live_frame(live_t *live, uint32_t id, const uint8_t *data, uint8_t len, uint32_t now_ms) {
    live_frame_t *frame = id == LIGHT_STATUS_ID ? &live->light : id == LIGHT_THERMAL_ID ? &live->thermal : NULL;
    if (!frame) return false;
    if (len == sizeof(frame->data)) {
        memcpy(frame->data, data, sizeof(frame->data));
        frame->ms   = now_ms;
        frame->seen = true;
    }
    return true;
}

// Zero if this version doesn't have it. False once there is no answer at all.
static bool ask(const zombie_ops_t *ops, uint16_t id, int32_t *value, zombie_result_t *r) {
    *value = 0;
    *r = zombie_read(ops, id, value);
    *value /= ZOMBIE_ONE;
    return *r != ZOMBIE_NO_ANSWER;
}

zombie_result_t live_ask(live_t *live, const zombie_ops_t *ops) {
    zombie_result_t r, ignored;
    int32_t opmode, status = 0, derate = 0, last_error = 0, uptime;
    bool    answered = ask(ops, ID_OPMODE, &opmode, &r);
    if (r == ZOMBIE_OK)
        answered = ask(ops, ID_STATUS, &status, &ignored) && ask(ops, ID_DERATE, &derate, &ignored) &&
                   ask(ops, ID_LASTERR, &last_error, &ignored) && ask(ops, ID_UPTIME, &uptime, &r);
    const bool old_errors = r == ZOMBIE_UNKNOWN;
    if (old_errors) r = ZOMBIE_OK;

    uint8_t errors[ZOMBIE_ERROR_COUNT] = { 0 };
    for (int i = 0; answered && r == ZOMBIE_OK && i < ZOMBIE_ERROR_COUNT; i++) {
        zombie_result_t e = zombie_read_error(ops, (uint8_t)i, &errors[i]);
        if (e == ZOMBIE_NO_ANSWER) answered = false;
        if (e != ZOMBIE_OK || errors[i] == 0) break;
    }
    if (!answered) r = ZOMBIE_NO_ANSWER;
    live->result = (uint8_t)r;
    if (r != ZOMBIE_OK) return r;
    live->opmode     = (uint8_t)opmode;
    live->status     = (uint16_t)status;
    live->derate     = (uint8_t)derate;
    live->last_error = (uint8_t)last_error;
    live->old_errors = old_errors;
    memcpy(live->errors, errors, sizeof(errors));
    return r;
}

static bool recent(const live_frame_t *frame, uint32_t now_ms) {
    return frame->seen && now_ms - frame->ms <= LIGHT_TIMEOUT_MS;
}

void live_pack(const live_t *live, uint8_t brightness, uint32_t now_ms, uint8_t out[LIVE_SIZE]) {
    memset(out, 0, LIVE_SIZE);
    out[0] = 1;
    out[1] = live->result;
    out[2] = live->opmode;
    out[4] = (uint8_t)live->status;
    out[5] = (uint8_t)(live->status >> 8);
    out[6] = live->derate;
    out[7] = live->last_error;
    out[8] = brightness;
    if (live->old_errors) out[3] |= LIVE_FLAG_OLD_ERRORS;
    if (recent(&live->light, now_ms)) {
        out[3] |= LIVE_FLAG_LIGHT_ECU;
        memcpy(out + 12, live->light.data, 8);
    }
    if (recent(&live->thermal, now_ms)) {
        out[3] |= LIVE_FLAG_THERMAL;
        memcpy(out + 20, live->thermal.data, 8);
    }
    memcpy(out + 28, live->errors, ZOMBIE_ERROR_COUNT);
}

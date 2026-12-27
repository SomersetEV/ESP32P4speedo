#include "light_test.h"

#define SEND_MS     200             // the screens wait LIGHT_TIMEOUT_MS for the next one
#define SIDE_LIGHTS 0x01            // byte 0, IN1. IN3 in the same byte is the style button: leave it at 0

void light_test_heard(light_test_t *t, uint32_t id) {
    if (id != LIGHT_STATUS_ID) return;
    t->real_ms   = t->can->now_ms();    // before the flag: the reader looks at the flag first
    t->real_seen = true;
    t->on = t->sending = false;         // it says for itself whether they are on
}

zombie_result_t light_test_set(light_test_t *t, bool on) {
    bool     seen = t->real_seen;
    uint32_t at   = t->real_ms;
    if (on && seen && t->can->now_ms() - at <= LIGHT_TIMEOUT_MS) return ZOMBIE_REFUSED;
    t->on = on;
    return ZOMBIE_OK;
}

void light_test_send(light_test_t *t) {
    const bool     on  = t->on;
    const uint32_t now = t->can->now_ms();
    if (on ? t->sending && now - t->sent < SEND_MS : !t->sending) return;
    const uint8_t data[8] = { on ? SIDE_LIGHTS : 0 };       // once with 0, or they stay dim for another second
    t->can->send(LIGHT_STATUS_ID, data);
    t->sending = on;
    t->sent    = now;
}

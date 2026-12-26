#include "charge_test.h"

#define ID_OPMODE       2002
#define SEND_MS         250             // Power waits only 1 s for the next one
#define ASK_MS          3000
#define HEARD_MS        3000
#define SOC_START       60
#define SOC_STEP_MS     2000            // a percent more
#define TEST_MA         20000           // a 7 kW AC charger
#define TEST_W          7200

static bool recent(bool seen, uint32_t at, uint32_t now) { return seen && now - at < HEARD_MS; }

void charge_test_heard(charge_test_t *t, uint32_t id) {
    // The time first: the reader looks at the flag first.
    if (id == CHARGE_PORT_ID)     { t->port_ms = t->can->now_ms(); t->port_seen = true; }
    else if (id == CHARGE_SOC_ID) { t->soc_ms  = t->can->now_ms(); t->soc_seen  = true; }
    else if (id == CHARGE_AMPS_ID || id == CHARGE_POWER_ID) { t->shunt_ms = t->can->now_ms(); t->shunt_seen = true; }
}

static bool real_port(const charge_test_t *t) {
    bool     seen = t->port_seen;
    uint32_t at   = t->port_ms;
    return recent(seen, at, t->can->now_ms());
}

static void send_port(const charge_test_t *t, uint8_t state) {
    const uint8_t data[8] = { 0, 0, 0, state };
    t->can->send(CHARGE_PORT_ID, data);
}

static void send_shunt(const charge_test_t *t, uint16_t id, uint32_t value) {
    const uint8_t data[8] = { 0, 0, (uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16) };
    t->can->send(id, data);
}

void charge_test_asked(charge_test_t *t, zombie_result_t answer) {
    t->asked = t->can->now_ms();
    if (answer != ZOMBIE_NO_ANSWER) t->on = false;
}

zombie_result_t charge_test_start(charge_test_t *t) {
    int32_t mode;
    if (real_port(t) || zombie_read(t->can, ID_OPMODE, &mode) != ZOMBIE_NO_ANSWER) return ZOMBIE_REFUSED;
    t->started = t->asked = t->can->now_ms();
    t->sent    = t->started - SEND_MS;
    t->on      = true;
    return ZOMBIE_OK;
}

void charge_test_stop(charge_test_t *t) {
    if (!t->on) return;
    t->on = false;
    send_port(t, 0);                    // or the screens stay as they are for another 2 s
}

void charge_test_tick(charge_test_t *t) {
    if (!t->on) return;
    uint32_t now = t->can->now_ms();
    if (real_port(t)) {
        t->on = false;
        return;
    }
    if (now - t->started >= CHARGE_TEST_LIMIT_MS) {
        charge_test_stop(t);
        return;
    }
    if (now - t->asked >= ASK_MS) {
        int32_t mode;
        charge_test_asked(t, zombie_read(t->can, ID_OPMODE, &mode));
    }
}

void charge_test_send(charge_test_t *t) {
    if (!t->on) return;
    uint32_t now = t->can->now_ms();
    if (now - t->sent < SEND_MS) return;
    t->sent = now;
    send_port(t, 3);
    // There may well be a real BMS or shunt on the bench.
    bool     seen = t->soc_seen;
    uint32_t at   = t->soc_ms;
    if (!recent(seen, at, now)) {
        uint32_t soc = SOC_START + (now - t->started) / SOC_STEP_MS;
        const uint8_t data[8] = { (uint8_t)(soc > 100 ? 100 : soc) };
        t->can->send(CHARGE_SOC_ID, data);
    }
    seen = t->shunt_seen;
    at   = t->shunt_ms;
    if (!recent(seen, at, now)) {
        send_shunt(t, CHARGE_AMPS_ID, TEST_MA);
        send_shunt(t, CHARGE_POWER_ID, TEST_W);
    }
}

// Desktop test for charge_test.c. Not part of the firmware. From this folder:
//   gcc -Wall -Wextra test_charge_test.c charge_test.c zombie.c -o test_charge_test && ./test_charge_test
#include "charge_test.h"
#include <stdio.h>
#include <string.h>

static int s_failed;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); s_failed++; } } while (0)

static bool     s_zombie, s_has_reply;
static uint32_t s_now = 0xFFFF0000u;        // wraps during the test
static uint8_t  s_reply[8], s_port, s_soc;
static int      s_ports, s_socs, s_shunts;
static uint32_t s_port_ms, s_longest;

static charge_test_t t;
static bool fake_send(uint16_t id, const uint8_t d[8]) {
    if (id == CHARGE_PORT_ID) {
        if (s_ports++ && s_now - s_port_ms > s_longest) s_longest = s_now - s_port_ms;
        s_port_ms = s_now;
        s_port    = d[3];
    } else if (id == CHARGE_SOC_ID) {
        s_socs++;
        s_soc = d[0];
        CHECK(d[1] == 0);
    } else if (id == CHARGE_AMPS_ID || id == CHARGE_POWER_ID) {
        s_shunts++;
        CHECK((d[2] | d[3] << 8 | d[4] << 16 | d[5] << 24) == (id == CHARGE_AMPS_ID ? 20000 : 7200));
    } else {
        CHECK(id == ZOMBIE_REQUEST_ID && d[0] == 0x40);
        if (s_zombie) { memcpy(s_reply, d, 8); s_reply[0] = 0x43; s_has_reply = true; }
    }
    return true;
}
static bool fake_receive(uint8_t d[8], uint32_t timeout) {
    if (!s_has_reply) {         // the CAN task goes on meanwhile
        for (; timeout >= 50; timeout -= 50) { s_now += 50; charge_test_send(&t); }
        return false;
    }
    memcpy(d, s_reply, 8);
    s_has_reply = false;
    return true;
}
static uint32_t fake_now(void) { return s_now; }
static const zombie_ops_t OPS = { fake_send, fake_receive, fake_now };

static void run(uint32_t ms) {
    for (uint32_t start = s_now; s_now - start < ms; s_now += 50) { charge_test_tick(&t); charge_test_send(&t); }
}
static void fresh(void) {
    memset(&t, 0, sizeof(t));
    t.can    = &OPS;
    s_zombie = false;
    s_ports  = s_socs = s_shunts = 0;
    s_longest = 0;
}

int main(void) {
    fresh();
    run(5000);
    CHECK(!t.on && s_ports == 0 && s_socs == 0);

    // Charging, with the level going up, and never quiet for long
    CHECK(charge_test_start(&t) == ZOMBIE_OK && t.on);
    charge_test_send(&t);
    CHECK(s_ports == 1 && s_port == 3 && s_soc == 60 && s_shunts == 2);
    run(20000);
    CHECK(t.on && s_soc >= 69 && s_soc <= 70 && s_longest < 500);
    run(120000);
    CHECK(s_soc == 100);
    charge_test_stop(&t);
    CHECK(!t.on && s_port == 0);
    int n = s_ports;
    charge_test_stop(&t);
    run(5000);
    CHECK(s_ports == n);

    // By itself after ten minutes
    fresh(); charge_test_start(&t); run(9 * 60000);
    CHECK(t.on);
    run(61000);
    CHECK(!t.on && s_port == 0);

    // Not in the car, and it ends when put there. The real port has the last word.
    fresh(); s_zombie = true;
    CHECK(charge_test_start(&t) == ZOMBIE_REFUSED && !t.on && s_ports == 0);
    fresh(); charge_test_heard(&t, CHARGE_PORT_ID);
    CHECK(charge_test_start(&t) == ZOMBIE_REFUSED && !t.on && s_ports == 0);
    fresh(); charge_test_start(&t); s_zombie = true; run(3600);
    CHECK(!t.on && s_port == 3);
    fresh(); charge_test_start(&t); charge_test_heard(&t, CHARGE_PORT_ID); n = s_ports; run(3000);
    CHECK(!t.on && s_ports == n);
    fresh(); charge_test_start(&t); charge_test_asked(&t, ZOMBIE_NO_ANSWER);
    CHECK(t.on);
    charge_test_asked(&t, ZOMBIE_OK);
    CHECK(!t.on);

    // A real BMS or shunt on the bench is left to speak for itself
    fresh(); charge_test_heard(&t, CHARGE_SOC_ID);
    charge_test_heard(&t, CHARGE_POWER_ID);
    CHECK(charge_test_start(&t) == ZOMBIE_OK);
    charge_test_send(&t);
    CHECK(s_socs == 0 && s_shunts == 0 && s_ports == 1);
    charge_test_heard(&t, 0x123);
    run(4000);
    CHECK(t.on && s_socs > 0 && s_shunts > 0);

    puts(s_failed ? "FAILED" : "all passed");
    return s_failed != 0;
}

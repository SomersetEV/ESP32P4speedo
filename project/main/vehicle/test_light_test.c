// Desktop test for light_test.c. Not part of the firmware. From this folder:
//   gcc -Wall -Wextra test_light_test.c light_test.c -o test_light_test && ./test_light_test
#include "light_test.h"
#include <stdio.h>
#include <string.h>

static int s_failed;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); s_failed++; } } while (0)

static uint32_t s_now = 0xFFFFF000u, s_last, s_longest;     // wraps during the test
static int      s_sent;
static uint8_t  s_inputs;

static bool fake_send(uint16_t id, const uint8_t d[8]) {
    CHECK(id == 0x310 && (d[0] & ~1) == 0);         // never the style button
    for (int i = 1; i < 8; i++) CHECK(d[i] == 0);
    if (s_sent++ && s_now - s_last > s_longest) s_longest = s_now - s_last;
    s_last   = s_now;
    s_inputs = d[0];
    return true;
}
static uint32_t fake_now(void) { return s_now; }
static const zombie_ops_t OPS = { fake_send, NULL, fake_now };
static light_test_t t = { .can = &OPS };

static void run(uint32_t ms) {
    for (uint32_t start = s_now; s_now - start < ms; s_now += 100) light_test_send(&t);
}

int main(void) {
    run(3000);
    CHECK(s_sent == 0);
    CHECK(light_test_set(&t, false) == ZOMBIE_OK);
    run(1000);
    CHECK(s_sent == 0);

    // On at once and kept up, off at once and then quiet
    CHECK(light_test_set(&t, true) == ZOMBIE_OK && t.on);
    light_test_send(&t);
    CHECK(s_sent == 1 && s_inputs == 1);
    run(20000);
    CHECK(s_inputs == 1 && s_longest <= 300);
    int n = s_sent;
    CHECK(light_test_set(&t, false) == ZOMBIE_OK && !t.on);
    run(5000);
    CHECK(s_sent == n + 1 && s_inputs == 0);

    // A real light ECU has the last word
    light_test_set(&t, true);
    run(1000);
    light_test_heard(&t, 0x314);
    CHECK(t.on);
    n = s_sent;
    light_test_heard(&t, 0x310);
    CHECK(!t.on);
    run(900);
    CHECK(s_sent == n && light_test_set(&t, true) == ZOMBIE_REFUSED && !t.on);
    CHECK(light_test_set(&t, false) == ZOMBIE_OK);
    run(200);                                       // it has gone
    CHECK(light_test_set(&t, true) == ZOMBIE_OK);
    run(100);
    CHECK(s_sent == n + 1 && s_inputs == 1);

    puts(s_failed ? "FAILED" : "all passed");
    return s_failed != 0;
}

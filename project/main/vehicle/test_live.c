// Desktop test for live.c. Not part of the firmware. From this folder:
//   gcc -Wall -Wextra test_live.c live.c zombie.c -o test_live && ./test_live
#include "live.h"
#include <stdio.h>
#include <string.h>

static int s_failed;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); s_failed++; } } while (0)

static bool     s_offline, s_old, s_no_memory;
static int      s_answers = 1000;       // goes silent after this many
static uint8_t  s_errors[20], s_reply[8];
static int      s_error_slots = 16;
static bool     s_has_reply;
static uint32_t s_now;

static bool fake_send(uint16_t id, const uint8_t d[8]) {
    (void)id;
    if (s_offline || s_answers <= 0) return true;
    s_answers--;
    uint32_t v = 0;
    memcpy(s_reply, d, 8);
    s_reply[0] = 0x43;
    CHECK(d[0] == 0x40);                // it must never write
    if (d[2] == 0x50) {
        CHECK(d[1] == 0x03);
        if (s_no_memory) { s_reply[0] = 0x80; v = 0x06020000; }
        else v = d[3] < s_error_slots ? s_errors[d[3]] : 0;
    } else {
        switch (d[1] << 8 | d[3]) {
        case 2002: v = 1 * 32;   break;
        case 2005: v = 256 * 32; break;
        case 2102: v = 16 * 32;  break;
        case 2004: v = 11 * 32;  break;
        case 2113: if (s_old) { s_reply[0] = 0x80; v = 0x06020000; } else v = 100 * 32; break;
        default:   CHECK(!"unexpected id");
        }
    }
    memcpy(s_reply + 4, &v, 4);
    s_has_reply = true;
    return true;
}
static bool fake_receive(uint8_t d[8], uint32_t timeout) {
    if (!s_has_reply) { s_now += timeout; return false; }
    memcpy(d, s_reply, 8);
    s_has_reply = false;
    return true;
}
static uint32_t fake_now(void) { return s_now; }
static const zombie_ops_t OPS = { fake_send, fake_receive, fake_now };

int main(void) {
    static live_t live;
    uint8_t out[LIVE_SIZE];
    live_pack(&live, 100, 0, out);
    CHECK(out[0] == 1 && out[1] == 0 && out[3] == 0 && out[8] == 100);

    // The ZombieVerter
    s_errors[0] = 3; s_errors[1] = 11;
    CHECK(live_ask(&live, &OPS) == ZOMBIE_OK);
    live_pack(&live, 50, 0, out);
    CHECK(out[1] == ZOMBIE_OK && out[2] == 1 && out[4] == 0 && out[5] == 1 && out[6] == 16 && out[7] == 11);
    CHECK(out[3] == 0 && out[28] == 3 && out[29] == 11 && out[30] == 0);
    s_old = true;
    CHECK(live_ask(&live, &OPS) == ZOMBIE_OK);
    live_pack(&live, 50, 0, out);
    CHECK(out[3] == LIVE_FLAG_OLD_ERRORS && out[29] == 11);
    for (int i = 0; i < 20; i++) s_errors[i] = (uint8_t)(i + 1);        // full
    CHECK(live_ask(&live, &OPS) == ZOMBIE_OK && live.errors[15] == 16);
    s_error_slots = 4;                                                  // a smaller memory
    CHECK(live_ask(&live, &OPS) == ZOMBIE_OK && live.errors[3] == 4 && live.errors[4] == 0);
    s_no_memory = true;                                                 // none: there is still the last error
    CHECK(live_ask(&live, &OPS) == ZOMBIE_OK && live.errors[0] == 0 && live.last_error == 11);
    s_no_memory = false;

    // Silent from the start, or from any point on: says so, and doesn't take long
    for (int n = 0; n < 8; n++) {
        s_answers = n;
        uint32_t start = s_now;
        CHECK(live_ask(&live, &OPS) == ZOMBIE_NO_ANSWER && live.result == ZOMBIE_NO_ANSWER);
        CHECK(s_now - start <= 500);
    }

    // The light ECU
    const uint8_t frame[8] = { 1, 2, 3, 4, 5, 6, 7, 8 }, other[8] = { 9 };
    s_now = 0xFFFFFF00u;                // about to wrap
    CHECK(!live_frame(&live, 0x311, frame, 8, s_now));
    CHECK(live_frame(&live, 0x310, frame, 8, s_now) && live_frame(&live, 0x314, other, 8, s_now - 900));
    CHECK(live_frame(&live, 0x310, other, 7, s_now));                   // too short
    live_pack(&live, 50, s_now + 100, out);
    CHECK((out[3] & 3) == 3 && memcmp(out + 12, frame, 8) == 0 && out[20] == 9);
    live_pack(&live, 50, s_now + 600, out);
    CHECK((out[3] & 3) == LIVE_FLAG_LIGHT_ECU && out[20] == 0);
    live_pack(&live, 50, s_now + 1001, out);
    CHECK((out[3] & 3) == 0 && out[12] == 0);

    puts(s_failed ? "FAILED" : "all passed");
    return s_failed != 0;
}

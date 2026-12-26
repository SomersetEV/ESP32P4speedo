// Desktop test for zombie.c, against a pretend ZombieVerter that answers as
// cansdo.cpp and Param::Set do. Not part of the firmware. From this folder:
//   gcc -Wall -Wextra test_zombie.c zombie.c -o test_zombie && ./test_zombie
#include "zombie.h"
#include <stdio.h>
#include <string.h>

static int s_failed;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); s_failed++; } } while (0)

typedef struct { uint16_t id; int32_t min, max, value; bool spot; } param_t;
static param_t s_params[8];
static uint8_t s_queue[16][8];
static int     s_count, s_lose_requests, s_lose_answers, s_sent, s_writes, s_saves, s_queue_full;
static bool    s_offline, s_save_refused, s_old, s_noise, s_wont_stick;
static uint32_t s_now;

static void reset(void) {
    const param_t p[8] = {
        { 129, 0, 3, 0, false }, { 27, 0, 3, 0, false }, { 8, 0, 4095, 3000, false }, { 61, -35, 0, -10, false },
        { 122, -35, 0, -10, false }, { 7, 0, 4095, 500, false }, { 2016, 0, 0, 0, true }, { 2024, 0, 0, 0, true },
    };
    memcpy(s_params, p, sizeof(p));
    for (int i = 0; i < 8; i++) { s_params[i].min *= 32; s_params[i].max *= 32; s_params[i].value *= 32; }
    s_count = s_lose_requests = s_lose_answers = s_sent = s_writes = s_saves = s_queue_full = 0;
    s_offline = s_save_refused = s_old = s_noise = s_wont_stick = false;
}
static param_t *param(uint16_t id) {
    for (int i = 0; i < 8; i++) if (s_params[i].id == id) return &s_params[i];
    return NULL;
}
static void push(const uint8_t *d) { if (s_count < 16) memcpy(s_queue[s_count++], d, 8); }
static void put(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> 8 * i); }

static bool fake_send(uint16_t id, const uint8_t d[8]) {
    CHECK(id == 0x603);
    if (s_queue_full > 0) { s_queue_full--; return false; }
    s_sent++;
    if (s_offline) return true;
    if (s_lose_requests > 0) { s_lose_requests--; return true; }
    if (s_noise) {      // answers to someone else, on the same id
        push((const uint8_t[8]) { 0x43, 0x07, 0x21, 0xE1, 9, 9, 9, 9 });
        push((const uint8_t[8]) { d[0] == 0x40 ? 0x60 : 0x43, d[1], d[2], d[3], 9, 9, 9, 9 });
    }
    uint8_t  r[8];
    uint16_t index = (uint16_t)(d[1] | d[2] << 8);
    int32_t  value = (int32_t)(d[4] | (uint32_t)d[5] << 8 | (uint32_t)d[6] << 16 | (uint32_t)d[7] << 24);
    memcpy(r, d, 8);
    if ((index & 0xFF00) == 0x2100) {
        param_t *p = param((uint16_t)((index & 0xFF) << 8 | d[3]));
        if (!p || (s_old && p->id == 129)) { r[0] = 0x80; put(r + 4, 0x06020000); }
        else if (d[0] == 0x40) { r[0] = 0x43; put(r + 4, (uint32_t)p->value); }
        else if (value < p->min || value > p->max) { r[0] = 0x80; put(r + 4, 0x06090030); }
        else { r[0] = 0x60; s_writes++; if (!s_wont_stick) p->value = value; }
    } else {
        CHECK(index == 0x5002 && d[3] == 0 && d[0] == 0x23);
        if (s_save_refused) { r[0] = 0x80; put(r + 4, 0x08000000); }
        else { r[0] = 0x60; s_saves++; }
    }
    if (s_lose_answers > 0) s_lose_answers--;
    else push(r);
    return true;
}
static bool fake_receive(uint8_t d[8], uint32_t timeout) {
    if (!s_count) { s_now += timeout; return false; }
    memcpy(d, s_queue[0], 8);
    memmove(s_queue, s_queue + 1, sizeof(s_queue[0]) * (size_t)--s_count);
    s_now++;
    return true;
}
static uint32_t fake_now(void) { return s_now; }
static const zombie_ops_t OPS = { fake_send, fake_receive, fake_now };

static zombie_result_t set(uint16_t id, int32_t whole, int32_t *raw) {
    *raw = whole * ZOMBIE_ONE;
    return zombie_set(&OPS, id, raw);
}

int main(void) {
    int32_t v;
    s_now = 0xFFFFFF00u;                    // the clock wraps during the test

    reset();
    CHECK(zombie_read(&OPS, 61, &v) == ZOMBIE_OK && v == -320);
    CHECK(zombie_read(&OPS, 9999, &v) == ZOMBIE_UNKNOWN);
    CHECK(set(61, -20, &v) == ZOMBIE_OK && v == -640 && param(61)->value == -640);
    v = -12 * 32 - 16;                      // -12.5 %
    CHECK(zombie_set(&OPS, 122, &v) == ZOMBIE_OK && param(122)->value == -400);
    CHECK(set(129, 2, &v) == ZOMBIE_OK && param(129)->value == 64);
    CHECK(set(27, 1, &v) == ZOMBIE_OK && param(27)->value == 32);
    CHECK(zombie_save(&OPS) == ZOMBIE_OK && s_saves == 1);

    // Out of range: refused, and the value there is reported
    CHECK(set(61, 5, &v) == ZOMBIE_OUT_OF_RANGE && v == -640);
    CHECK(set(129, 4, &v) == ZOMBIE_OUT_OF_RANGE && v == 64);

    // potmax must stay well above potmin (500)
    s_writes = 0;
    CHECK(set(8, 400, &v) == ZOMBIE_POTMAX_LOW);
    CHECK(set(8, 500, &v) == ZOMBIE_POTMAX_LOW);
    CHECK(set(8, 599, &v) == ZOMBIE_POTMAX_LOW);
    CHECK(set(8, 4096, &v) == ZOMBIE_OUT_OF_RANGE);
    CHECK(s_writes == 0 && param(8)->value == 3000 * 32);
    CHECK(set(8, 600, &v) == ZOMBIE_OK && set(8, 4095, &v) == ZOMBIE_OK);

    // Nothing but the listed settings, whatever the phone says
    s_sent = 0;
    CHECK(set(7, 0, &v) == ZOMBIE_UNKNOWN && set(2016, 0, &v) == ZOMBIE_UNKNOWN && s_sent == 0);

    // Only stopped and out of gear
    static const struct { int rpm, dir; bool ok; } parked[] = {
        { 0, 0, true }, { 0, 2, true }, { 50, 0, true }, { -50, 0, true }, { 51, 0, false }, { -51, 0, false },
        { 0, 1, false }, { 0, -1, false }, { 3000, 1, false },
    };
    for (size_t i = 0; i < sizeof(parked) / sizeof(parked[0]); i++) {
        reset();
        param(2016)->value = parked[i].rpm * 32;
        param(2024)->value = parked[i].dir * 32;
        zombie_result_t want = parked[i].ok ? ZOMBIE_OK : ZOMBIE_NOT_PARKED;
        CHECK(set(61, -5, &v) == want && s_writes == parked[i].ok);
        CHECK(zombie_save(&OPS) == want && s_saves == parked[i].ok);
        CHECK(zombie_read(&OPS, 61, &v) == ZOMBIE_OK);      // reading is always allowed
    }

    // Lost frames, other people's answers and a full transmit queue
    reset(); s_lose_requests = 2;
    CHECK(set(61, -7, &v) == ZOMBIE_OK && param(61)->value == -224);
    reset(); s_lose_answers = 2;
    CHECK(zombie_read(&OPS, 8, &v) == ZOMBIE_OK && v == 96000);
    reset(); s_noise = true;
    CHECK(set(8, 3500, &v) == ZOMBIE_OK && v == 112000 && param(8)->value == 112000);
    CHECK(zombie_save(&OPS) == ZOMBIE_OK);
    reset(); s_queue_full = 2;
    CHECK(zombie_read(&OPS, 8, &v) == ZOMBIE_OK && v == 96000);

    // A late answer to an earlier request isn't taken for this one
    reset();
    push((const uint8_t[8]) { 0x43, 0x00, 0x21, 8, 1, 2, 3, 4 });
    CHECK(zombie_read(&OPS, 8, &v) == ZOMBIE_OK && v == 96000);

    // Not there: gives up in bounded time
    reset(); s_offline = true;
    uint32_t start = s_now;
    CHECK(set(61, -7, &v) == ZOMBIE_NO_ANSWER && s_now - start < 1000);
    CHECK(zombie_save(&OPS) == ZOMBIE_NO_ANSWER);

    reset(); s_old = true;
    CHECK(set(129, 1, &v) == ZOMBIE_UNKNOWN);
    reset(); s_wont_stick = true;
    CHECK(set(61, -7, &v) == ZOMBIE_NOT_STORED && v == -320);
    reset(); s_save_refused = true;
    CHECK(zombie_save(&OPS) == ZOMBIE_REFUSED);

    puts(s_failed ? "FAILED" : "all passed");
    return s_failed != 0;
}

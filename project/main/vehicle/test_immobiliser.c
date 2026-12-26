// Desktop test for immobiliser.c against a pretend ZombieVerter with a memory,
// a flash and a power switch. Not part of the firmware. From this folder:
//   gcc -Wall -Wextra test_immobiliser.c immobiliser.c zombie.c -o test_immobiliser && ./test_immobiliser
#include "immobiliser.h"
#include <stdio.h>
#include <string.h>

static int s_failed;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); s_failed++; } } while (0)

enum { POTMIN, POTMAX, THROTMAX, THROTDEAD, SPEED, POT, DIR, REGEN, COUNT };
static const uint16_t IDS[COUNT] = { 7, 8, 25, 76, 2016, 2019, 2024, 61 };
static int32_t  s_ram[COUNT], s_flash[COUNT];
static bool     s_offline, s_refuse_save, s_moving, s_store_fails, s_lose_save_answer;
static int      s_limit_writes, s_stores;
static uint8_t  s_reply[8];
static bool     s_has_reply;
static uint32_t s_now;
static immobiliser_config_t s_nvs;

static bool fake_send(uint16_t id, const uint8_t d[8]) {
    (void)id;
    if (s_offline) return true;
    int32_t v;
    memcpy(&v, d + 4, 4);
    memcpy(s_reply, d, 8);
    s_has_reply = true;
    if (d[2] == 0x50) {
        if (s_refuse_save) { s_reply[0] = 0x80; return true; }
        memcpy(s_flash, s_ram, sizeof(s_ram));
        s_reply[0] = 0x60;
        if (s_lose_save_answer) s_has_reply = false;
        return true;
    }
    for (int i = 0; i < COUNT; i++) {
        if (IDS[i] != (uint16_t)(d[1] << 8 | d[3])) continue;
        if (d[0] == 0x23) { s_ram[i] = v; s_reply[0] = 0x60; s_limit_writes += i == THROTMAX; }
        else              { memcpy(s_reply + 4, &s_ram[i], 4); s_reply[0] = 0x43; }
        return true;
    }
    CHECK(!"unexpected id");
    return true;
}
static bool fake_receive(uint8_t d[8], uint32_t timeout) {
    if (!s_has_reply) { s_now += timeout; return false; }
    memcpy(d, s_reply, 8);
    s_has_reply = false;
    return true;
}
static uint32_t fake_now(void) { return s_now; }
static bool fake_store(const immobiliser_config_t *c) {
    if (s_store_fails) return false;
    s_nvs = *c;
    s_stores++;
    return true;
}
static bool fake_moving(void) { return s_moving; }
static const zombie_ops_t      CAN = { fake_send, fake_receive, fake_now };
static const immobiliser_ops_t OPS = { &CAN, fake_store, fake_moving };
static const uint8_t KEY[16] = "0123456789abcde";
static immobiliser_t im;

static void set(int i, int whole) { s_ram[i] = whole * 32; }
static void ticks(int n) { while (n--) immobiliser_tick(&im); }
static void zombie_power_cycle(void) { memcpy(s_ram, s_flash, sizeof(s_ram)); }
static void speedo_start(bool power_up) { immobiliser_start(&im, &OPS, &s_nvs, power_up); }

static void fresh_car(void) {
    s_offline = s_refuse_save = s_moving = s_store_fails = s_lose_save_answer = s_has_reply = false;
    memset(&s_nvs, 0, sizeof(s_nvs));
    const int start[COUNT] = { 500, 3500, 80, 10, 0, 480, 0, -10 };
    for (int i = 0; i < COUNT; i++) set(i, start[i]);
    memcpy(s_flash, s_ram, sizeof(s_ram));
    speedo_start(true);
}
static void enabled_car(void) {
    fresh_car();
    CHECK(immobiliser_enable(&im, KEY) == ZOMBIE_OK);
}

int main(void) {
    // Off: leaves the ZombieVerter alone
    fresh_car();
    s_limit_writes = 0;
    ticks(50);
    CHECK(im.state == IMMOBILISER_OFF && s_limit_writes == 0);
    CHECK(immobiliser_save_settings(&im) == ZOMBIE_OK && s_flash[THROTMAX] == 80 * 32);

    // Enabling: drives on, but starts locked from now on
    enabled_car();
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_ram[THROTMAX] == 80 * 32 && s_flash[THROTMAX] == 0);
    CHECK(s_nvs.enabled && s_nvs.limit == 80 * 32 && memcmp(s_nvs.key, KEY, 16) == 0);
    ticks(50);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_ram[THROTMAX] == 80 * 32);

    // Next start, ZombieVerter switched off in between
    zombie_power_cycle(); speedo_start(true); ticks(5);
    CHECK(im.state == IMMOBILISER_LOCKED && s_ram[THROTMAX] == 0);
    ticks(500);
    CHECK(im.state == IMMOBILISER_LOCKED && s_ram[THROTMAX] == 0);
    immobiliser_unlock(&im); ticks(3);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_ram[THROTMAX] == 80 * 32 && s_flash[THROTMAX] == 0);

    // Next start, ZombieVerter powered all along and still unlocked, even in gear
    set(DIR, 1); speedo_start(true); ticks(1);
    CHECK(im.state == IMMOBILISER_LOCKED && s_ram[THROTMAX] == 0);

    // In gear with the pedal down it waits, then gives it back on release
    set(POT, 2000); immobiliser_unlock(&im); ticks(20);
    CHECK(im.state == IMMOBILISER_UNLOCKING && s_ram[THROTMAX] == 0);
    set(POT, 801); ticks(3);                    // 10.03 % is over throtdead
    CHECK(im.state == IMMOBILISER_UNLOCKING);
    set(POT, 790); ticks(1);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_ram[THROTMAX] == 80 * 32);

    // The phone comes before the ZombieVerter answers
    zombie_power_cycle(); set(DIR, 0); speedo_start(true); s_offline = true;
    immobiliser_unlock(&im); ticks(3);
    CHECK(im.state == IMMOBILISER_STARTING);
    s_offline = false; ticks(3);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_ram[THROTMAX] == 80 * 32);

    // The speedo restarts, or loses power for a moment, during a drive
    s_limit_writes = 0;
    set(DIR, 1); set(SPEED, 3000); speedo_start(false); ticks(50);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_limit_writes == 0);
    speedo_start(true); ticks(50);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_limit_writes == 0);
    set(SPEED, -3000); speedo_start(true); ticks(50);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_limit_writes == 0);
    set(SPEED, 0); s_moving = true; speedo_start(true); ticks(50);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_limit_writes == 0);
    s_moving = false; ticks(500);               // stopping afterwards doesn't lock
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_limit_writes == 0);
    speedo_start(false); ticks(50);             // restart while standing in traffic
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_limit_writes == 0);
    s_offline = true; ticks(100); s_offline = false; ticks(50);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_limit_writes == 0);

    // Rolling a locked car doesn't unlock it, nor does restarting the speedo
    zombie_power_cycle(); set(SPEED, 400); speedo_start(true); ticks(50);
    CHECK(im.state == IMMOBILISER_LOCKED && s_ram[THROTMAX] == 0);
    speedo_start(false); ticks(50);
    CHECK(im.state == IMMOBILISER_LOCKED && s_ram[THROTMAX] == 0);

    // The ZombieVerter restarts during a drive: given back once the pedal is up
    enabled_car(); set(DIR, 1); set(POT, 2000); set(THROTMAX, 0); ticks(20);
    CHECK(im.state == IMMOBILISER_UNLOCKING);
    set(POT, 500); ticks(2);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_ram[THROTMAX] == 80 * 32);

    // throtmax changed in the web interface is remembered, and only stored once
    enabled_car(); s_stores = 0; set(THROTMAX, 60); ticks(100);
    CHECK(s_nvs.limit == 60 * 32 && s_nvs.enabled && s_stores == 1);
    zombie_power_cycle(); speedo_start(true); immobiliser_unlock(&im); ticks(5);
    CHECK(s_ram[THROTMAX] == 60 * 32);

    // Set by hand in a locked car: the way out without a phone, for this drive
    zombie_power_cycle(); speedo_start(true); ticks(5); set(THROTMAX, 100); ticks(50);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_ram[THROTMAX] == 100 * 32);

    // Storing other settings keeps the lock in the flash
    enabled_car(); set(REGEN, -20);
    CHECK(immobiliser_save_settings(&im) == ZOMBIE_OK);
    CHECK(s_flash[REGEN] == -20 * 32 && s_flash[THROTMAX] == 0 && s_ram[THROTMAX] == 80 * 32);
    set(DIR, 1);
    CHECK(immobiliser_save_settings(&im) == ZOMBIE_NOT_PARKED && s_ram[THROTMAX] == 80 * 32);
    set(DIR, 0); s_refuse_save = true;
    CHECK(immobiliser_save_settings(&im) == ZOMBIE_REFUSED && s_ram[THROTMAX] == 80 * 32);

    // Disabling
    enabled_car(); set(DIR, 1);
    CHECK(immobiliser_disable(&im) == ZOMBIE_NOT_PARKED && s_nvs.enabled);
    set(DIR, 0); s_refuse_save = true;
    CHECK(immobiliser_disable(&im) == ZOMBIE_REFUSED && s_nvs.enabled);
    s_refuse_save = false;
    CHECK(immobiliser_disable(&im) == ZOMBIE_OK && !s_nvs.enabled && s_flash[THROTMAX] == 80 * 32);
    zombie_power_cycle(); speedo_start(true); ticks(50);
    CHECK(im.state == IMMOBILISER_OFF && s_ram[THROTMAX] == 80 * 32);

    // Enabling that fails leaves the car as it was
    fresh_car(); set(DIR, 1);
    CHECK(immobiliser_enable(&im, KEY) == ZOMBIE_NOT_PARKED && !s_nvs.enabled);
    fresh_car(); s_offline = true;
    CHECK(immobiliser_enable(&im, KEY) == ZOMBIE_NO_ANSWER && !s_nvs.enabled);
    fresh_car(); s_store_fails = true;
    CHECK(immobiliser_enable(&im, KEY) == ZOMBIE_NOT_STORED && s_flash[THROTMAX] == 80 * 32);
    CHECK(im.state == IMMOBILISER_OFF && s_ram[THROTMAX] == 80 * 32);
    fresh_car(); set(THROTMAX, 0);
    CHECK(immobiliser_enable(&im, KEY) == ZOMBIE_NO_THROTMAX && !s_nvs.enabled);
    fresh_car(); s_refuse_save = true;
    CHECK(immobiliser_enable(&im, KEY) == ZOMBIE_REFUSED && !s_nvs.enabled && im.state == IMMOBILISER_OFF);
    CHECK(s_ram[THROTMAX] == 80 * 32 && s_flash[THROTMAX] == 80 * 32);
    fresh_car(); s_lose_save_answer = true;     // it did store, but we never hear
    CHECK(immobiliser_enable(&im, KEY) == ZOMBIE_NO_ANSWER && !s_nvs.enabled);
    CHECK(s_ram[THROTMAX] == 80 * 32 && s_flash[THROTMAX] == 80 * 32);

    // Bench test: no ZombieVerter at all
    fresh_car();
    CHECK(immobiliser_enable_bench(&im, KEY) == ZOMBIE_REFUSED && !s_nvs.enabled);
    s_offline = true; s_store_fails = true;
    CHECK(immobiliser_enable_bench(&im, KEY) == ZOMBIE_NOT_STORED && im.state == IMMOBILISER_OFF);
    s_store_fails = false;
    CHECK(immobiliser_enable(&im, KEY) == ZOMBIE_NO_ANSWER && !s_nvs.enabled);
    CHECK(immobiliser_enable_bench(&im, KEY) == ZOMBIE_OK && s_nvs.enabled && s_nvs.limit == 0);
    CHECK(im.state == IMMOBILISER_UNLOCKED && immobiliser_is_bench(&im));
    ticks(50);
    CHECK(im.state == IMMOBILISER_UNLOCKED);
    speedo_start(true); ticks(50);
    CHECK(im.state == IMMOBILISER_LOCKED);
    immobiliser_unlock(&im); ticks(2);
    CHECK(im.state == IMMOBILISER_UNLOCKED);
    speedo_start(false); ticks(50);             // a restart doesn't lock, as in the car
    CHECK(im.state == IMMOBILISER_UNLOCKED);
    CHECK(immobiliser_disable(&im) == ZOMBIE_OK && !s_nvs.enabled && im.state == IMMOBILISER_OFF);

    // Then put in the car: it turns itself off and has touched nothing
    for (int unlocked = 0; unlocked < 2; unlocked++) {
        fresh_car(); s_offline = true;
        CHECK(immobiliser_enable_bench(&im, KEY) == ZOMBIE_OK);
        speedo_start(true); ticks(5);
        if (unlocked) { immobiliser_unlock(&im); ticks(2); }
        s_limit_writes = 0; s_offline = false;
        CHECK(immobiliser_save_settings(&im) == ZOMBIE_OK && s_flash[THROTMAX] == 80 * 32);
        ticks(10);
        CHECK(im.state == IMMOBILISER_OFF && !s_nvs.enabled && s_limit_writes == 0);
        CHECK(s_ram[THROTMAX] == 80 * 32 && !immobiliser_is_bench(&im));
    }

    // Locked from the phone: a phone connecting doesn't open it, asking does
    enabled_car(); set(DIR, 1);
    CHECK(immobiliser_lock(&im) == ZOMBIE_NOT_PARKED && im.state == IMMOBILISER_UNLOCKED);
    set(DIR, 0); set(SPEED, 300);
    CHECK(immobiliser_lock(&im) == ZOMBIE_NOT_PARKED && s_ram[THROTMAX] == 80 * 32);
    set(SPEED, 0);
    CHECK(immobiliser_lock(&im) == ZOMBIE_OK && s_ram[THROTMAX] == 0);
    immobiliser_unlock(&im); ticks(50);
    CHECK(im.state == IMMOBILISER_LOCKED && im.held && s_ram[THROTMAX] == 0);
    CHECK(immobiliser_save_settings(&im) == ZOMBIE_OK && im.held && s_ram[THROTMAX] == 0);
    CHECK(immobiliser_lock(&im) == ZOMBIE_OK);
    immobiliser_release(&im); ticks(3);
    CHECK(im.state == IMMOBILISER_UNLOCKED && !im.held && s_ram[THROTMAX] == 80 * 32);
    ticks(100);
    CHECK(im.state == IMMOBILISER_UNLOCKED && s_nvs.limit == 80 * 32);

    // The next power-up is an ordinary start, whether or not the ZombieVerter was off
    for (int off = 0; off < 2; off++) {
        enabled_car();
        CHECK(immobiliser_lock(&im) == ZOMBIE_OK);
        if (off) zombie_power_cycle();
        speedo_start(true); ticks(5);
        CHECK(im.state == IMMOBILISER_LOCKED && !im.held);
        immobiliser_unlock(&im); ticks(3);
        CHECK(im.state == IMMOBILISER_UNLOCKED && s_ram[THROTMAX] == 80 * 32);
    }

    // It can't lock what it can't reach, and is not left half locked
    enabled_car(); s_offline = true;
    CHECK(immobiliser_lock(&im) == ZOMBIE_NO_ANSWER && im.state == IMMOBILISER_UNLOCKED && !im.held);
    fresh_car();
    CHECK(immobiliser_lock(&im) == ZOMBIE_REFUSED && s_ram[THROTMAX] == 80 * 32);

    // Set by hand meanwhile, and turning it off, both end it
    enabled_car(); immobiliser_lock(&im); set(THROTMAX, 80); ticks(2);
    CHECK(im.state == IMMOBILISER_UNLOCKED && !im.held);
    immobiliser_lock(&im);
    CHECK(immobiliser_disable(&im) == ZOMBIE_OK && !im.held && s_ram[THROTMAX] == 80 * 32);

    // On the bench, also after a restart
    for (int power_up = 0; power_up < 2; power_up++) {
        fresh_car(); s_offline = true;
        immobiliser_enable_bench(&im, KEY);
        speedo_start(power_up); immobiliser_unlock(&im); ticks(10);
        CHECK(immobiliser_lock(&im) == ZOMBIE_OK);
        immobiliser_unlock(&im); ticks(50);
        CHECK(im.state == IMMOBILISER_LOCKED && im.held);
        immobiliser_release(&im); ticks(2);
        CHECK(im.state == IMMOBILISER_UNLOCKED && !im.held);
    }

    // A real one never takes a missing ZombieVerter for a bench
    enabled_car(); s_offline = true; speedo_start(true); ticks(50);
    CHECK(im.state == IMMOBILISER_STARTING && !immobiliser_is_bench(&im) && s_nvs.enabled);

    puts(s_failed ? "FAILED" : "all passed");
    return s_failed != 0;
}

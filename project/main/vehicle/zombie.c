#include "zombie.h"

#include <stddef.h>
#include <string.h>

// SDO commands and objects, as in the ZombieVerter's cansdo.cpp
#define CMD_READ          0x40
#define CMD_READ_REPLY    0x43
#define CMD_WRITE         0x23
#define CMD_WRITE_REPLY   0x60
#define CMD_ABORT         0x80
#define INDEX_BY_ID       0x2100      // + high byte of the id; low byte in the subindex
#define INDEX_COMMANDS    0x5002
#define COMMAND_SAVE      0
#define ERR_NO_INDEX      0x06020000u
#define ERR_RANGE         0x06090030u

#define TRIES             3
#define REPLY_MS          150
#define SAVE_MS           2000        // it stops everything else while it writes its flash

// Values used by the checks
#define ID_POTMIN         7
#define ID_POTMAX         8
#define INDEX_ERRORS      0x5003
#define ID_SPEED          2016        // motor rpm
#define ID_DIR            2024        // -1 reverse, 0 neutral, 1 drive, 2 park
#define STILL_RPM         50
#define POT_RANGE_MIN     100         // at or below potmin, a released pedal could read as throttle

static uint32_t get_u32(const uint8_t *p) {
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

// Sends a request until its own answer comes. Others on the bus use the same
// ids, so an answer counts only if it is for this object and kind of request.
static zombie_result_t transfer(const zombie_ops_t *ops, uint8_t cmd, uint16_t index, uint8_t sub,
                                uint32_t *data, uint32_t timeout_ms) {
    const uint8_t want = cmd == CMD_READ ? CMD_READ_REPLY : CMD_WRITE_REPLY;
    uint8_t out[8] = { cmd, (uint8_t)index, (uint8_t)(index >> 8), sub };
    if (cmd == CMD_WRITE)
        for (int i = 0; i < 4; i++) out[4 + i] = (uint8_t)(*data >> (8 * i));

    uint8_t in[8];
    while (ops->receive(in, 0)) { }         // late answers to earlier requests

    for (int i = 0; i < TRIES; i++) {
        uint32_t start = ops->now_ms();
        if (!ops->send(ZOMBIE_REQUEST_ID, out)) {
            ops->receive(in, 20);           // the queue was full: wait a moment
            continue;
        }
        while (1) {
            uint32_t waited = ops->now_ms() - start;
            if (waited >= timeout_ms || !ops->receive(in, timeout_ms - waited)) break;
            if (memcmp(in + 1, out + 1, 3) != 0) continue;
            if (in[0] == want) {
                if (cmd == CMD_READ) *data = get_u32(in + 4);
                return ZOMBIE_OK;
            }
            if (in[0] == CMD_ABORT) {
                uint32_t why = get_u32(in + 4);
                return why == ERR_NO_INDEX ? ZOMBIE_UNKNOWN : why == ERR_RANGE ? ZOMBIE_OUT_OF_RANGE : ZOMBIE_REFUSED;
            }
        }
    }
    return ZOMBIE_NO_ANSWER;
}

zombie_result_t zombie_read_error(const zombie_ops_t *ops, uint8_t entry, uint8_t *error) {
    uint32_t data = 0;
    zombie_result_t r = transfer(ops, CMD_READ, INDEX_ERRORS, entry, &data, REPLY_MS);
    if (r == ZOMBIE_OK) *error = (uint8_t)data;
    return r;
}

zombie_result_t zombie_read(const zombie_ops_t *ops, uint16_t id, int32_t *value) {
    uint32_t data = 0;
    zombie_result_t r = transfer(ops, CMD_READ, INDEX_BY_ID | id >> 8, (uint8_t)id, &data, REPLY_MS);
    if (r == ZOMBIE_OK) *value = (int32_t)data;
    return r;
}

// Asked for by SDO rather than taken from the mapped frames, because those are
// missing if nobody has set up the CAN map.
zombie_result_t zombie_parked(const zombie_ops_t *ops) {
    int32_t rpm, dir;
    zombie_result_t r = zombie_read(ops, ID_SPEED, &rpm);
    if (r == ZOMBIE_OK) r = zombie_read(ops, ID_DIR, &dir);
    if (r != ZOMBIE_OK) return r;
    if (rpm > STILL_RPM * ZOMBIE_ONE || rpm < -STILL_RPM * ZOMBIE_ONE) return ZOMBIE_NOT_PARKED;
    return dir == 0 || dir == 2 * ZOMBIE_ONE ? ZOMBIE_OK : ZOMBIE_NOT_PARKED;
}

zombie_result_t zombie_set(const zombie_ops_t *ops, uint16_t id, int32_t *value) {
    if (!zombie_is_setting(id)) return ZOMBIE_UNKNOWN;
    zombie_result_t r;
    if (id == ID_POTMAX) {
        int32_t potmin;
        if ((r = zombie_read(ops, ID_POTMIN, &potmin)) != ZOMBIE_OK) return r;
        if (*value > 4095 * ZOMBIE_ONE) return ZOMBIE_OUT_OF_RANGE;
        if (*value < potmin + POT_RANGE_MIN * ZOMBIE_ONE) return ZOMBIE_POTMAX_LOW;
    }
    if ((r = zombie_parked(ops)) != ZOMBIE_OK) return r;
    return zombie_write(ops, id, value);
}

zombie_result_t zombie_write(const zombie_ops_t *ops, uint16_t id, int32_t *value) {
    uint32_t data = (uint32_t)*value;
    zombie_result_t r = transfer(ops, CMD_WRITE, INDEX_BY_ID | id >> 8, (uint8_t)id, &data, REPLY_MS);
    // Even without an answer it may have been set, so report what is there now.
    int32_t stored;
    zombie_result_t back = zombie_read(ops, id, &stored);
    if (back != ZOMBIE_OK) return r != ZOMBIE_OK ? r : back;
    bool same = stored == *value;
    *value = stored;
    if (r == ZOMBIE_NO_ANSWER && same) return ZOMBIE_OK;
    return r != ZOMBIE_OK ? r : same ? ZOMBIE_OK : ZOMBIE_NOT_STORED;
}

zombie_result_t zombie_save(const zombie_ops_t *ops) {
    zombie_result_t r = zombie_parked(ops);
    uint32_t data = 0;
    return r != ZOMBIE_OK ? r : transfer(ops, CMD_WRITE, INDEX_COMMANDS, COMMAND_SAVE, &data, SAVE_MS);
}

bool zombie_is_setting(uint16_t id) {
    static const uint16_t ids[ZOMBIE_SETTING_COUNT] = ZOMBIE_SETTINGS;
    for (int i = 0; i < ZOMBIE_SETTING_COUNT; i++)
        if (ids[i] == id) return true;
    return false;
}

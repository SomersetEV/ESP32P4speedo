#include "immobiliser.h"

#include <string.h>

#define ID_POTMIN       7
#define ID_POTMAX       8
#define ID_THROTMAX     25
#define ID_THROTDEAD    76
#define ID_SPEED        2016
#define ID_POT          2019
#define ID_DIR          2024
#define STILL_RPM       50
#define CHECK_TICKS     8       // while unlocked, look every 2 s

void immobiliser_start(immobiliser_t *im, const immobiliser_ops_t *ops,
                       const immobiliser_config_t *config, bool power_up) {
    memset(im, 0, sizeof(*im));
    im->ops      = ops;
    im->config   = *config;
    im->power_up = power_up;
    im->state    = config->enabled ? IMMOBILISER_STARTING : IMMOBILISER_OFF;
}

void immobiliser_unlock(immobiliser_t *im) {
    if (!im->held) im->unlock_wanted = true;
}

void immobiliser_release(immobiliser_t *im) {
    im->held          = false;
    im->unlock_wanted = true;
}

static zombie_result_t set_limit(immobiliser_t *im, int32_t limit) {
    return zombie_write(im->ops->can, ID_THROTMAX, &limit);
}

// Whether giving the torque back now can't make the car lurch: out of gear, or
// the pedal is where the ZombieVerter itself takes it as released.
static bool safe_to_unlock(immobiliser_t *im) {
    const zombie_ops_t *can = im->ops->can;
    int32_t dir, pot, low, high, dead;
    if (zombie_read(can, ID_DIR, &dir) != ZOMBIE_OK) return false;
    if (dir == 0 || dir == 2 * ZOMBIE_ONE) return true;
    if (zombie_read(can, ID_POT, &pot) != ZOMBIE_OK || zombie_read(can, ID_POTMIN, &low) != ZOMBIE_OK ||
        zombie_read(can, ID_POTMAX, &high) != ZOMBIE_OK || zombie_read(can, ID_THROTDEAD, &dead) != ZOMBIE_OK)
        return false;
    return high > low && (int64_t)(pot - low) * 100 * ZOMBIE_ONE < (int64_t)(high - low) * dead;
}

static void start_tick(immobiliser_t *im, int32_t limit) {
    if (limit == 0) {
        im->state = im->unlock_wanted ? IMMOBILISER_UNLOCKING : IMMOBILISER_LOCKED;
        return;
    }
    if (im->unlock_wanted || !im->power_up) {
        im->state = IMMOBILISER_UNLOCKED;
        return;
    }
    // Moving already: the speedo has lost power for a moment during a drive.
    int32_t rpm;
    if (zombie_read(im->ops->can, ID_SPEED, &rpm) != ZOMBIE_OK) return;
    if (im->ops->moving() || rpm > STILL_RPM * ZOMBIE_ONE || rpm < -STILL_RPM * ZOMBIE_ONE) {
        im->state = IMMOBILISER_UNLOCKED;
        return;
    }
    if (set_limit(im, 0) == ZOMBIE_OK) im->state = IMMOBILISER_LOCKED;
}

bool immobiliser_is_bench(const immobiliser_t *im) {
    return im->config.enabled && im->config.limit == 0;
}

// Never writes to the ZombieVerter: the usual throtmax isn't known.
static void bench_tick(immobiliser_t *im) {
    int32_t limit;
    if (zombie_read(im->ops->can, ID_THROTMAX, &limit) != ZOMBIE_NO_ANSWER) {
        const immobiliser_config_t off = { 0 };
        im->ops->store(&off);           // if that fails, the next start does it again
        im->config = off;
        im->state  = IMMOBILISER_OFF;
        im->held   = false;
    } else if (im->unlock_wanted || (!im->power_up && !im->held)) {
        im->state = IMMOBILISER_UNLOCKED;
    } else {
        im->state = IMMOBILISER_LOCKED;
    }
}

void immobiliser_tick(immobiliser_t *im) {
    if (im->state == IMMOBILISER_OFF) return;
    if (im->state == IMMOBILISER_UNLOCKED && ++im->ticks % CHECK_TICKS != 0) return;
    if (immobiliser_is_bench(im)) {
        bench_tick(im);
        return;
    }

    int32_t limit;
    if (zombie_read(im->ops->can, ID_THROTMAX, &limit) != ZOMBIE_OK) return;

    switch (im->state) {
    case IMMOBILISER_STARTING:
        start_tick(im, limit);
        break;
    case IMMOBILISER_LOCKED:
        // Changed in the ZombieVerter's own web interface: the way out if the
        // phone is lost, and nothing we could prevent.
        if (limit != 0) {
            im->state = IMMOBILISER_UNLOCKED;
            im->held  = false;
        } else if (im->unlock_wanted) {
            im->state = IMMOBILISER_UNLOCKING;
        }
        break;
    case IMMOBILISER_UNLOCKING:
        if (limit != 0 || (safe_to_unlock(im) && set_limit(im, im->config.limit) == ZOMBIE_OK))
            im->state = IMMOBILISER_UNLOCKED;
        break;
    case IMMOBILISER_UNLOCKED:
        if (limit == 0) {               // the ZombieVerter has restarted
            im->state = IMMOBILISER_UNLOCKING;
        } else if (limit != im->config.limit) {     // set to something else since
            immobiliser_config_t next = im->config;
            next.limit = limit;
            if (im->ops->store(&next)) im->config = next;
        }
        break;
    default:
        break;
    }
}

zombie_result_t immobiliser_lock(immobiliser_t *im) {
    if (im->state == IMMOBILISER_OFF) return ZOMBIE_REFUSED;
    if (!immobiliser_is_bench(im)) {
        zombie_result_t r = zombie_parked(im->ops->can);
        if (r == ZOMBIE_OK) r = set_limit(im, 0);
        if (r != ZOMBIE_OK) return r;       // if it did lock, the ticks open it again
    }
    im->state         = IMMOBILISER_LOCKED;
    im->held          = true;
    im->unlock_wanted = false;
    return ZOMBIE_OK;
}

zombie_result_t immobiliser_enable(immobiliser_t *im, const uint8_t key[IMMOBILISER_KEY_SIZE]) {
    immobiliser_config_t next = { .enabled = true };
    memcpy(next.key, key, sizeof(next.key));
    zombie_result_t r = zombie_parked(im->ops->can);
    if (r == ZOMBIE_OK) r = zombie_read(im->ops->can, ID_THROTMAX, &next.limit);
    if (r != ZOMBIE_OK) return r;
    if (next.limit <= 0) return ZOMBIE_NO_THROTMAX;     // it would never unlock

    // Our own flash first: if the power goes now, the phone can still unlock.
    const immobiliser_config_t before = im->config;
    if (!im->ops->store(&next)) return ZOMBIE_NOT_STORED;
    im->config        = next;
    im->state         = IMMOBILISER_UNLOCKED;
    im->unlock_wanted = true;
    r = immobiliser_save_settings(im);
    if (r != ZOMBIE_OK && im->ops->store(&before)) {
        im->config = before;
        im->state  = before.enabled ? IMMOBILISER_UNLOCKED : IMMOBILISER_OFF;
        // Its answer may be all that was lost, so undo that too if it can be.
        if (set_limit(im, next.limit) == ZOMBIE_OK) zombie_save(im->ops->can);
    }
    return r;
}

zombie_result_t immobiliser_enable_bench(immobiliser_t *im, const uint8_t key[IMMOBILISER_KEY_SIZE]) {
    immobiliser_config_t next = { .enabled = true };
    memcpy(next.key, key, sizeof(next.key));
    int32_t limit;
    if (zombie_read(im->ops->can, ID_THROTMAX, &limit) != ZOMBIE_NO_ANSWER) return ZOMBIE_REFUSED;
    if (!im->ops->store(&next)) return ZOMBIE_NOT_STORED;
    im->config        = next;
    im->state         = IMMOBILISER_UNLOCKED;
    im->unlock_wanted = true;
    return ZOMBIE_OK;
}

zombie_result_t immobiliser_disable(immobiliser_t *im) {
    if (im->state == IMMOBILISER_OFF) return ZOMBIE_OK;
    if (immobiliser_is_bench(im)) {
        const immobiliser_config_t off = { 0 };
        if (!im->ops->store(&off)) return ZOMBIE_NOT_STORED;
        im->config = off;
        im->state  = IMMOBILISER_OFF;
        im->held   = false;
        return ZOMBIE_OK;
    }
    zombie_result_t r = zombie_parked(im->ops->can);
    if (r == ZOMBIE_OK) r = set_limit(im, im->config.limit);
    if (r == ZOMBIE_OK) r = zombie_save(im->ops->can);
    if (r != ZOMBIE_OK) return r;       // still on, and still works
    immobiliser_config_t next = { .limit = im->config.limit };
    if (!im->ops->store(&next)) return ZOMBIE_NOT_STORED;
    im->config = next;
    im->state  = IMMOBILISER_OFF;
    im->held   = false;
    return ZOMBIE_OK;
}

zombie_result_t immobiliser_save_settings(immobiliser_t *im) {
    if (im->state == IMMOBILISER_OFF || immobiliser_is_bench(im)) return zombie_save(im->ops->can);
    // The flash must hold the locked value. Parked, so nothing is cut off.
    zombie_result_t r = zombie_parked(im->ops->can);
    if (r == ZOMBIE_OK) r = set_limit(im, 0);
    if (r == ZOMBIE_OK) r = zombie_save(im->ops->can);
    if (im->state == IMMOBILISER_UNLOCKED && set_limit(im, im->config.limit) != ZOMBIE_OK)
        im->state = IMMOBILISER_UNLOCKING;          // the ticks keep trying
    return r;
}

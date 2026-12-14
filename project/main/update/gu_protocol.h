#pragma once

/* Firmware update over CAN: the P4 speedo sends, the gauge screens receive.
 * Plain C with no Arduino, ESP-IDF or LVGL, so it can be tested on a desktop
 * (shared/GaugeUpdate/test). The speedo project has its own copy of
 * gu_protocol.h, gu_protocol.c, gu_sender.h and gu_sender.c in main/update/:
 * keep them identical.
 *
 * 500 kbps, 11-bit IDs, all numbers little-endian. These IDs lose arbitration
 * to everything else on the vehicle bus, so an update delays another node's
 * frame by at most the one frame already being sent.
 *
 *   0x7F4  command, speedo -> gauges    [op, target, session, ...]
 *   0x7F6  data, speedo -> the gauge that is receiving
 *   0x7F7 + target  reply, one ID per gauge, because gauges answering a query
 *          at the same moment on one shared ID would corrupt each other
 *
 * What is sent is a stream: the GU_HEADER_SIZE image header, then the
 * zlib-compressed firmware. Each data frame is one sequence byte and up to 7
 * stream bytes. 128 frames make a block. The gauge acknowledges each whole
 * block, and nothing from the next block is sent before that, so one bit of
 * block number (the top bit of the sequence byte) is enough. */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GU_PROTOCOL        1

#define GU_ID_COMMAND      0x7F4
#define GU_ID_DATA         0x7F6
#define GU_ID_REPLY_BASE   0x7F7   /* + target */

/* ---- Screens ---- */
enum { GU_POWER = 1, GU_SOC = 2, GU_TEMPS = 3, GU_SPEEDO = 4 };
#define GU_GAUGE_COUNT     3       /* targets 1..3 are on CAN */
#define GU_TARGET_ALL      0xFF

/* ---- Commands: byte 0 = op, byte 1 = target, byte 2 = session ---- */
enum {
    GU_CMD_QUERY = 1,   /* session 0: answer with a VERSION reply */
    GU_CMD_START = 2,   /* byte 3 = GU_PROTOCOL, bytes 4-7 = stream size */
    GU_CMD_SYNC  = 3,   /* answer with an ACK reply */
    GU_CMD_APPLY = 4,   /* install, if READY in this session */
    GU_CMD_ABORT = 5,   /* drop the transfer; ignored once installing */
};

/* ---- Replies ----
 * VERSION [1, protocol, state | GU_UNCONFIRMED, major, minor, patch (2), error]
 * ACK     [2, session, state, error, next stream offset wanted (4)] */
enum { GU_REPLY_VERSION = 1, GU_REPLY_ACK = 2 };

enum {
    GU_STATE_IDLE       = 0,
    GU_STATE_RECEIVING  = 1,
    GU_STATE_CHECKING   = 2,   /* have it all: hashing and decompressing */
    GU_STATE_READY      = 3,   /* checked, waiting for APPLY */
    GU_STATE_INSTALLING = 4,   /* writing flash, ends in a restart */
};
#define GU_UNCONFIRMED     0x80    /* new firmware on trial: may still roll back */

enum {
    GU_OK              = 0,
    GU_ERR_NO_SESSION  = 1,    /* restarted or timed out during the transfer */
    GU_ERR_PROTOCOL    = 2,
    GU_ERR_SIZE        = 3,
    GU_ERR_NO_MEMORY   = 4,
    GU_ERR_WRONG_IMAGE = 5,    /* for another screen, or not an image */
    GU_ERR_HASH        = 6,
    GU_ERR_FLASH       = 7,
    GU_ERR_ROLLED_BACK = 8,    /* the new firmware did not prove itself */
    /* From here on only the speedo reports these */
    GU_ERR_NO_REPLY    = 9,
    GU_ERR_NOT_APPLIED = 10,   /* came back on its old version */
    GU_ERR_ABORTED     = 11,
};

/* ---- Data frames ---- */
#define GU_FRAME_BYTES     7
#define GU_BLOCK_FRAMES    128
#define GU_BLOCK_BYTES     (GU_BLOCK_FRAMES * GU_FRAME_BYTES)

static inline uint8_t gu_sequence(uint32_t offset) {
    uint32_t frame = offset / GU_FRAME_BYTES;
    return (uint8_t)(frame & 0xFF);      /* 7 bits of frame, then the block's low bit */
}

/* A receiving or ready gauge gives up when the speedo is silent this long. */
#define GU_SILENCE_MS      5000

/* ---- Image header (also the entry for each screen in the update file) ----
 *  0  "GUIM"              16  compressed size (4)
 *  4  target              20  SHA-256 of the firmware (32)
 *  5  format = 1          52  SHA-256 of the compressed data (32)
 *  6  patch (2)           84  major, minor, then 10 reserved bytes
 *  8  zero (4)
 * 12  firmware size (4) */
#define GU_HEADER_SIZE     96
#define GU_HEADER_FORMAT   1

typedef struct {
    uint8_t  major, minor;
    uint16_t patch;
} gu_version_t;

typedef struct {
    uint8_t        target;
    gu_version_t   version;
    uint32_t       raw_size, comp_size;
    const uint8_t *raw_sha256, *comp_sha256;   /* point into the header bytes */
} gu_header_t;

bool gu_header_parse(const uint8_t bytes[GU_HEADER_SIZE], gu_header_t *out);

/* ---- Marker ----
 * Every firmware contains one string "SEVFW:<NAME>:<major>.<minor>.<patch>".
 * It is where the firmware's own target and version come from, and the update
 * file tool and the gauge both look for it, so that an image for one screen
 * can't be put on another. */
#define GU_MARKER_PREFIX   "SEVFW:"
bool gu_marker_parse(const char *marker, uint8_t *target, gu_version_t *version);
/* Is there a marker for this target anywhere in the image? */
bool gu_marker_in_image(const uint8_t *image, size_t size, uint8_t target);
const char *gu_target_name(uint8_t target);   /* "POWER", ...; NULL if unknown */

static inline bool gu_version_equal(gu_version_t a, gu_version_t b) {
    return a.major == b.major && a.minor == b.minor && a.patch == b.patch;
}
static inline uint32_t gu_get_u32(const uint8_t *b) {
    return (uint32_t)b[0] | ((uint32_t)b[1] << 8) | ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
}
static inline void gu_put_u32(uint8_t *b, uint32_t v) {
    b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8); b[2] = (uint8_t)(v >> 16); b[3] = (uint8_t)(v >> 24);
}

#ifdef __cplusplus
}
#endif

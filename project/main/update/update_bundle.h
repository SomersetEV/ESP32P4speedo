// The update file (.sevfw) the phone sends. Made by the gauge repo's
// tools/make_bundle.py, which describes the format.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "gu_protocol.h"

#define BUNDLE_MIN_SIZE  (12 + GU_HEADER_SIZE + 64 + 1)
#define BUNDLE_MAX_SIZE  (8 * 1024 * 1024)

typedef struct {
    const uint8_t *header[GU_SPEEDO + 1];    // by target; NULL if not in the file
    const uint8_t *payload[GU_SPEEDO + 1];
    gu_header_t    info[GU_SPEEDO + 1];
} bundle_t;

typedef enum { BUNDLE_OK, BUNDLE_BAD_FORMAT, BUNDLE_BAD_SIGNATURE, BUNDLE_DAMAGED } bundle_result_t;

// Checks the structure, the signature (public key: x then y) and the hash of
// every compressed image. `out` points into `data`.
bundle_result_t bundle_open(const uint8_t *data, size_t size, const uint8_t public_key[64], bundle_t *out);

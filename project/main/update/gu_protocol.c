#include "gu_protocol.h"
#include <string.h>

const char *gu_target_name(uint8_t target) {
    switch (target) {
        case GU_POWER:  return "POWER";
        case GU_SOC:    return "SOC";
        case GU_TEMPS:  return "TEMPS";
        case GU_SPEEDO: return "SPEEDO";
        default:        return NULL;
    }
}

bool gu_header_parse(const uint8_t b[GU_HEADER_SIZE], gu_header_t *out) {
    if (memcmp(b, "GUIM", 4) != 0 || b[5] != GU_HEADER_FORMAT || !gu_target_name(b[4])) return false;
    out->target        = b[4];
    out->version.patch = (uint16_t)(b[6] | (b[7] << 8));
    out->version.major = b[84];
    out->version.minor = b[85];
    out->raw_size      = gu_get_u32(b + 12);
    out->comp_size     = gu_get_u32(b + 16);
    out->raw_sha256    = b + 20;
    out->comp_sha256   = b + 52;
    return out->raw_size > 0 && out->comp_size > 0;
}

/* Reads a decimal number no greater than max, followed by `end`. */
static const char *number(const char *p, uint32_t max, char end, uint32_t *out) {
    uint32_t n = 0;
    if (*p < '0' || *p > '9') return NULL;
    for (; *p >= '0' && *p <= '9'; p++) {
        n = n * 10 + (uint32_t)(*p - '0');
        if (n > max) return NULL;
    }
    *out = n;
    return *p == end ? p + 1 : NULL;
}

bool gu_marker_parse(const char *m, uint8_t *target, gu_version_t *version) {
    size_t prefix = strlen(GU_MARKER_PREFIX);
    if (strncmp(m, GU_MARKER_PREFIX, prefix) != 0) return false;
    m += prefix;
    for (uint8_t t = GU_POWER; t <= GU_SPEEDO; t++) {
        const char *name = gu_target_name(t);
        size_t len = strlen(name);
        if (strncmp(m, name, len) != 0 || m[len] != ':') continue;
        uint32_t major, minor, patch;
        const char *p = m + len + 1;
        if (!(p = number(p, 255, '.', &major)) || !(p = number(p, 255, '.', &minor)) ||
            !number(p, 65535, '\0', &patch)) return false;
        *target = t;
        version->major = (uint8_t)major;
        version->minor = (uint8_t)minor;
        version->patch = (uint16_t)patch;
        return true;
    }
    return false;
}

bool gu_marker_in_image(const uint8_t *image, size_t size, uint8_t target) {
    enum { LONGEST = 40 };
    size_t prefix = strlen(GU_MARKER_PREFIX);
    for (size_t i = 0; i + LONGEST < size; i++) {
        if (image[i] != 'S' || memcmp(image + i, GU_MARKER_PREFIX, prefix) != 0) continue;
        char text[LONGEST + 1];
        memcpy(text, image + i, LONGEST);
        text[LONGEST] = '\0';
        uint8_t found;
        gu_version_t version;
        if (gu_marker_parse(text, &found, &version)) return found == target;
    }
    return false;
}

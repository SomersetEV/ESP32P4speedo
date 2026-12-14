// Desktop test for update_bundle.c: opens a real file made by the gauge repo's
// tools/make_bundle.py, then damaged copies of it. Not part of the firmware.
// Link with ESP-IDF's copy of mbedTLS. From this folder, with MBEDTLS set to
// $IDF_PATH/components/mbedtls/mbedtls and a real update_key.h in place:
//   gcc -I. -I$MBEDTLS/include test_bundle.c update_bundle.c gu_protocol.c \
//       $MBEDTLS/library/*.c -lbcrypt -o test_bundle && ./test_bundle FILE.sevfw
#include "update_bundle.h"
#include "update_key.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_failed;
#define CHECK(cond) do { if (!(cond)) { printf("FAIL line %d: %s\n", __LINE__, #cond); s_failed++; } } while (0)

int main(int argc, char **argv) {
    FILE *f = argc > 1 ? fopen(argv[1], "rb") : NULL;
    if (!f) return puts("give an update file"), 2;
    fseek(f, 0, SEEK_END);
    size_t size = (size_t)ftell(f);
    rewind(f);
    uint8_t *data = malloc(size + 1);
    if (fread(data, 1, size, f) != size) return 2;
    fclose(f);

    bundle_t b;
    CHECK(bundle_open(data, size, UPDATE_PUBLIC_KEY, &b) == BUNDLE_OK);
    for (int t = GU_POWER; t <= GU_SPEEDO; t++)
        if (b.header[t]) printf("%s %u.%u.%u, %u bytes\n", gu_target_name((uint8_t)t), b.info[t].version.major,
                                b.info[t].version.minor, b.info[t].version.patch, (unsigned)b.info[t].raw_size);

    size_t signed_size = 12 + data[5] * GU_HEADER_SIZE;
    for (size_t at = 0; at < size; at += at < signed_size + 80 ? 1 : size / 40) {
        data[at] ^= 0x10;
        bundle_result_t r = bundle_open(data, size, UPDATE_PUBLIC_KEY, &b);
        CHECK(r != BUNDLE_OK);
        if (at >= 12 && at < signed_size + 64) CHECK(r == BUNDLE_BAD_SIGNATURE);
        if (at >= signed_size + 64)            CHECK(r == BUNDLE_DAMAGED);
        data[at] ^= 0x10;
    }
    CHECK(bundle_open(data, size - 1, UPDATE_PUBLIC_KEY, &b) == BUNDLE_BAD_FORMAT);
    CHECK(bundle_open(data, size + 1, UPDATE_PUBLIC_KEY, &b) == BUNDLE_BAD_FORMAT);
    CHECK(bundle_open(data, 10, UPDATE_PUBLIC_KEY, &b) == BUNDLE_BAD_FORMAT);
    uint8_t other[64];
    memcpy(other, UPDATE_PUBLIC_KEY, 64);
    other[0] ^= 1;
    CHECK(bundle_open(data, size, other, &b) == BUNDLE_BAD_SIGNATURE);
    memset(data + signed_size, 0, 64);          // the all-zero signature
    CHECK(bundle_open(data, size, UPDATE_PUBLIC_KEY, &b) == BUNDLE_BAD_SIGNATURE);
    CHECK(bundle_open(data, size, UPDATE_PUBLIC_KEY, &b) == BUNDLE_BAD_SIGNATURE);
    printf(s_failed ? "%d checks FAILED\n" : "all passed\n", s_failed);
    return s_failed != 0;
}

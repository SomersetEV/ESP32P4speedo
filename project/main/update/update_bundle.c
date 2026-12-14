#include "update_bundle.h"

#include <string.h>
#include "mbedtls/bignum.h"
#include "mbedtls/ecdsa.h"
#include "mbedtls/ecp.h"
#include "mbedtls/sha256.h"

#define PREFIX_SIZE     12
#define SIGNATURE_SIZE  64

static bool signature_valid(const uint8_t *data, size_t size, const uint8_t *signature, const uint8_t *key) {
    uint8_t hash[32];
    if (mbedtls_sha256(data, size, hash, 0) != 0) return false;

    mbedtls_ecp_group group;
    mbedtls_ecp_point point;
    mbedtls_mpi r, s;
    mbedtls_ecp_group_init(&group);
    mbedtls_ecp_point_init(&point);
    mbedtls_mpi_init(&r);
    mbedtls_mpi_init(&s);

    uint8_t uncompressed[65] = { 0x04 };
    memcpy(uncompressed + 1, key, 64);
    int rc = mbedtls_ecp_group_load(&group, MBEDTLS_ECP_DP_SECP256R1);
    if (rc == 0) rc = mbedtls_ecp_point_read_binary(&group, &point, uncompressed, sizeof(uncompressed));
    if (rc == 0) rc = mbedtls_ecp_check_pubkey(&group, &point);
    if (rc == 0) rc = mbedtls_mpi_read_binary(&r, signature, 32);
    if (rc == 0) rc = mbedtls_mpi_read_binary(&s, signature + 32, 32);
    if (rc == 0) rc = mbedtls_ecdsa_verify(&group, hash, sizeof(hash), &point, &r, &s);

    mbedtls_mpi_free(&s);
    mbedtls_mpi_free(&r);
    mbedtls_ecp_point_free(&point);
    mbedtls_ecp_group_free(&group);
    return rc == 0;
}

bundle_result_t bundle_open(const uint8_t *data, size_t size, const uint8_t public_key[64], bundle_t *out) {
    memset(out, 0, sizeof(*out));
    if (size < BUNDLE_MIN_SIZE || size > BUNDLE_MAX_SIZE ||
        memcmp(data, "SEVB", 4) != 0 || data[4] != 1 || gu_get_u32(data + 8) != size) return BUNDLE_BAD_FORMAT;
    size_t count  = data[5];
    size_t signed_size = PREFIX_SIZE + count * GU_HEADER_SIZE;
    if (count < 1 || count > GU_SPEEDO || size < signed_size + SIGNATURE_SIZE) return BUNDLE_BAD_FORMAT;

    // Nothing in the headers is used before this.
    if (!signature_valid(data, signed_size, data + signed_size, public_key)) return BUNDLE_BAD_SIGNATURE;

    size_t at = signed_size + SIGNATURE_SIZE;
    for (size_t i = 0; i < count; i++) {
        const uint8_t *header = data + PREFIX_SIZE + i * GU_HEADER_SIZE;
        gu_header_t h;
        if (!gu_header_parse(header, &h) || out->header[h.target] || h.comp_size > size - at) return BUNDLE_BAD_FORMAT;
        uint8_t hash[32];
        if (mbedtls_sha256(data + at, h.comp_size, hash, 0) != 0 ||
            memcmp(hash, h.comp_sha256, sizeof(hash)) != 0) return BUNDLE_DAMAGED;
        out->header[h.target]  = header;
        out->payload[h.target] = data + at;
        out->info[h.target]    = h;
        at += h.comp_size;
    }
    return at == size ? BUNDLE_OK : BUNDLE_BAD_FORMAT;
}

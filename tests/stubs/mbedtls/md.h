// mbedtls md API backed by OpenSSL, so the tests compute real SHA-256 digests.
#pragma once
#include <cstddef>
#include <cstdint>
#include <openssl/evp.h>

typedef enum { MBEDTLS_MD_NONE = 0, MBEDTLS_MD_SHA256 } mbedtls_md_type_t;
typedef struct mbedtls_md_info_t { int unused; } mbedtls_md_info_t;
typedef struct { EVP_MD_CTX *ctx; } mbedtls_md_context_t;

inline const mbedtls_md_info_t *mbedtls_md_info_from_type(mbedtls_md_type_t t) {
  static mbedtls_md_info_t info;
  return t == MBEDTLS_MD_SHA256 ? &info : nullptr;
}
inline void mbedtls_md_init(mbedtls_md_context_t *c) { c->ctx = nullptr; }
inline int mbedtls_md_setup(mbedtls_md_context_t *c, const mbedtls_md_info_t *, int) {
  c->ctx = EVP_MD_CTX_new(); return c->ctx ? 0 : -1;
}
inline int mbedtls_md_starts(mbedtls_md_context_t *c) { return EVP_DigestInit_ex(c->ctx, EVP_sha256(), nullptr) == 1 ? 0 : -1; }
inline int mbedtls_md_update(mbedtls_md_context_t *c, const unsigned char *d, size_t n) { return EVP_DigestUpdate(c->ctx, d, n) == 1 ? 0 : -1; }
inline int mbedtls_md_finish(mbedtls_md_context_t *c, unsigned char *out) {
  unsigned int len = 0; return EVP_DigestFinal_ex(c->ctx, out, &len) == 1 ? 0 : -1;
}
inline void mbedtls_md_free(mbedtls_md_context_t *c) { if (c->ctx) EVP_MD_CTX_free(c->ctx); c->ctx = nullptr; }

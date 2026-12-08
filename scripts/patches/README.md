# Third-party patches

Patches applied to the vendored third-party sources before building for the
target.  Apply from the root of the corresponding source tree with `patch -p1`.

## `mbedtls-2.28.8-x509-timezone.patch`

Applies to `third_party/mbedtls-2.28.8` (from `mbedtls.tar.gz`).

The Android Auto head-unit certificate (`third_party/aasdk/cert/headunit.crt`)
carries explicit numeric timezone offsets in its validity fields:

```
notBefore: 140704000000-0700
notAfter:  450429142838-0700
```

RFC 5280 requires the offset to be absent or `Z`, so stock mbedTLS 2.28.8
rejects the certificate with `MBEDTLS_ERR_X509_INVALID_DATE` (-9216).

The patch teaches `x509_parse_time()` to accept a trailing `+hhmm` / `-hhmm`
and normalise the parsed time to UTC.

```sh
cd third_party/mbedtls-2.28.8
patch -p1 < ../../Android-Auto-on-Entune-13.5CY/scripts/patches/mbedtls-2.28.8-x509-timezone.patch
```
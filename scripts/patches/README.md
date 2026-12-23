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

## `usblauncher.lua-android-auto.patch`

Applies to the extracted IFS file `fw/ifs/etc/usblauncher.lua` (the
`usblauncher` config, CRLF line endings).

`usblauncher` mounts filesystems and starts USB drivers for devices it
matches.  An Android Auto phone enumerates twice: `18d1:4ee1` (MTP + ADB)
before the AOAP handshake, then `18d1:2d00`/`18d1:2d01` in accessory mode
after `ACC_REQ_START`.  The patch adds explicit `Ignore` rules for both
instances so `usblauncher` never claims the phone or starts a driver that
would reset the port.  The Android Auto app owns the device through
`io-usb`.

```sh
cd fw/ifs
patch -p0 < ../../Android-Auto-on-Entune-13.5CY/scripts/patches/usblauncher.lua-android-auto.patch
```

Note: the observed `4ee1` <-> `2d00` cycling during probe runs is caused
by the probe re-running the handshake every time the phone falls back to
`4ee1` (it drops accessory mode when no TLS session follows).  The
`Ignore` rules are a safety measure; the real app avoids the cycling by
completing the TLS handshake and keeping the accessory session open.
## `aasdk-usb-reconnect.patch`

Applies to `third_party/aasdk`.

Fixes aasdk USB handling across phone unplug/replug cycles:

- `USBWrapper::hotplugRegisterCallback()` stored the callback handle through
  a pointer to a stack local, so re-registering the hotplug watcher after a
  session teardown could deregister a stale/invalid handle. The handle is
  now allocated on the heap and owned by `HotplugCallbackHandle`.
- `AOAPDevice` kept a raw pointer to an interface descriptor owned by the
  caller's config descriptor; teardown could release the interface after
  that descriptor was gone. It now keeps `interfaceNumber_` by value.

```sh
cd third_party/aasdk
patch -p1 < ../../Android-Auto-on-Entune-13.5CY/scripts/patches/aasdk-usb-reconnect.patch
```

## `aasdk-timestamp-unaligned-load.patch`

Applies to `third_party/aasdk`.

`Timestamp` loaded an 8-byte timestamp via `reinterpret_cast` from an
arbitrary offset in a decrypted AA frame, which compiles to unaligned
`LDRD` on ARMv7 and can raise `SIGBUS`. Replaced with `memcpy`.

```sh
cd third_party/aasdk
patch -p1 < ../../Android-Auto-on-Entune-13.5CY/scripts/patches/aasdk-timestamp-unaligned-load.patch
```

## `aasdk-microphone-response-id.patch`

Applies to `third_party/aasdk`.

`MediaSourceService::sendMicrophoneOpenResponse()` used the
`MEDIA_MESSAGE_MICROPHONE_REQUEST` message ID (`32773`) instead of
`MEDIA_MESSAGE_MICROPHONE_RESPONSE` (`32774`), so the phone could not parse
the head unit's microphone open/close response. The response now uses the
correct ID.

```sh
cd third_party/aasdk
patch -p1 < ../../Android-Auto-on-Entune-13.5CY/scripts/patches/aasdk-microphone-response-id.patch
```

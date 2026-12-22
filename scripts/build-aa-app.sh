#!/bin/sh
# Cross-build the minimal Android Auto head unit (aa-app) for the
# Panasonic 13.5CY target.
#
#   source ~/Android_Auto_on_QNX/env.sh
#   scripts/build-aasdk.sh          # once, or after aasdk changes
#   scripts/build-aa-app.sh
#
# Inputs (all outside the repo, see .gitignore):
#   $AA_TP/aasdk            aasdk source
#   $AA_TP/boost            Boost 1.83.0 headers
#   $AA_PREFIX              sysroot with protobuf + mbedtls
#   $AA_ROOT/build/aasdk-arm/libaasdk.a
#
# Output:
#   $AA_ROOT/build/aa-app/aa-app
set -e

: "${AA_ROOT:?source env.sh first}"
: "${AA_TP:?source env.sh first}"
: "${AA_PREFIX:?source env.sh first}"
: "${QNX_TARGET:?source env.sh first}"

AASDK_SRC=${AASDK_SRC:-$AA_TP/aasdk}
AASDK_LIB=${AASDK_LIB:-$AA_ROOT/build/aasdk-arm}
OUT=${OUT:-$AA_ROOT/build/aa-app}

CXX=${CXX:-ntoarmv7-g++}
CC=${CC:-ntoarmv7-gcc}

REPO=$(cd "$(dirname "$0")/.." && pwd)

# Keep the libusb shim archive current; it is a plain static library.
make -C "$REPO/src/libusb-shim" >/dev/null

# The DRA74x is a dual Cortex-A15 with NEON + VFPv4.
ARCHFLAGS="-mcpu=cortex-a15 -mtune=cortex-a15 -mfpu=neon-vfpv4 -mfloat-abi=softfp"

CXXFLAGS="-std=c++17 -O2 -fPIC -include stddef.h -DSA_RESTART=0 -Wno-narrowing"
CXXFLAGS="$CXXFLAGS $ARCHFLAGS"
CFLAGS="-O2 -fPIC -include stddef.h $ARCHFLAGS"
# src/aasdk-port/include must precede the SDP so that <openssl/ssl.h>
# resolves to the mbedTLS-backed compatibility header.
CXXFLAGS="$CXXFLAGS -I$REPO/src/aasdk-port/include"
CXXFLAGS="$CXXFLAGS -I$AASDK_SRC/include -I$AASDK_LIB/gen -I$AA_PREFIX/include -I$AA_TP"
CXXFLAGS="$CXXFLAGS -I$REPO/src/libusb-shim/include"
# screen/screen.h shim (the QNX 6.5 sysroot has no Screen headers).
CXXFLAGS="$CXXFLAGS -I$REPO/src/aa-app/include"
# ACUA panel touch listener support.
CXXFLAGS="$CXXFLAGS -I$REPO/tools"
# AOSP libavc (the H.264 decoder Android itself uses).
CXXFLAGS="$CXXFLAGS -I$AA_PREFIX/include/libavc"

LDFLAGS="-Wl,--gc-sections"
# The target's libstdc++.so.6 is the GCC 4.4.2 build and has no __cxx11
# symbols, so the C++ runtime is linked in statically.  std::filesystem
# (used by aasdk's ModernLogger) still lives in its own archive.
LDFLAGS="$LDFLAGS -static-libstdc++ -static-libgcc"
LIBS="$AASDK_LIB/libaasdk.a $REPO/src/libusb-shim/libusb.a"
LIBS="$LIBS $AA_PREFIX/lib/libmbedtls.a $AA_PREFIX/lib/libmbedx509.a $AA_PREFIX/lib/libmbedcrypto.a"
LIBS="$LIBS $AA_PREFIX/lib/libprotobuf.a"
# H.264 decode + QNX Screen presentation (screen_video.cpp).  libavcdec.a
# is built by scripts/build-libavc.sh with the QNX NEON alignment patch.
LIBS="$LIBS $AA_PREFIX/lib/libavcdec.a"
# libscreen.so is a generated import stub (SONAME libscreen.so.1) built
# from the target's exported symbols; the real library lives on the target.
LIBS="$LIBS $AA_PREFIX/lib/libscreen.so"
# QNX io-audio ALSA API (libasound.so.2 lives in /proc/boot on the target).
LIBS="$LIBS -L$QNX_TARGET/armle-v7/lib -l:libasound.so.2"
LIBS="$LIBS -lusbdi -lsocket -lm -lstdc++fs"

mkdir -p "$OUT"

echo "==> compiling aa-app"
$CXX $CXXFLAGS -c -o "$OUT/main.o" "$REPO/src/aa-app/main.cpp"
$CXX $CXXFLAGS -c -o "$OUT/screen_video.o" "$REPO/src/aa-app/screen_video.cpp"
$CC $CFLAGS -c -o "$OUT/acua_gotfix.o" "$REPO/tools/acua_gotfix.c"
$CC $CFLAGS -c -o "$OUT/acua_gotfix_table.o" "$REPO/tools/acua_gotfix_table.c"

echo "==> linking"
$CXX -o "$OUT/aa-app" "$OUT/main.o" "$OUT/screen_video.o" \
    "$OUT/acua_gotfix.o" "$OUT/acua_gotfix_table.o" $LDFLAGS $LIBS

$STRIP -o "$OUT/aa-app.stripped" "$OUT/aa-app" 2>/dev/null || cp "$OUT/aa-app" "$OUT/aa-app.stripped"

echo "==> $OUT/aa-app"
ls -l "$OUT/aa-app" "$OUT/aa-app.stripped"
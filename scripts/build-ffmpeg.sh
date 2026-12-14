#!/bin/sh
# Cross-build a minimal static FFmpeg (libavcodec + libavutil only) for the
# Panasonic 13.5CY (DRA74x / Cortex-A15, QNX 6.5.0 armle-v7).
#
# Only the H.264 decoder is enabled: the head unit has no hardware video
# decoder and Android Auto projects H.264 baseline.
#
# Two source tweaks are required for this toolchain:
#   * libavutil/cpu_internal.h and cpu.h need <stddef.h> (QNX 6.5 headers
#     do not pull size_t in transitively); handled by -include stddef.h.
#   * configure must not propagate extra_cflags into ASFLAGS, otherwise
#     -include stddef.h is fed to the assembler.
set -e

HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/.." && pwd)
. "$ROOT/../env.sh"

SRC=${FFMPEG_SRC:-$AA_TP/ffmpeg}
BUILD=${FFMPEG_BUILD:-$AA_ROOT/build/ffmpeg-arm}
PREFIX=${FFMPEG_PREFIX:-$AA_PREFIX}

mkdir -p "$BUILD"
cd "$BUILD"

"$SRC/configure" \
    --prefix="$PREFIX" \
    --target-os=qnx \
    --arch=arm \
    --cpu=cortex-a15 \
    --enable-cross-compile \
    --cross-prefix="$CROSS-" \
    --sysroot="$QNX_TARGET" \
    --extra-cflags="-mfpu=neon -mfloat-abi=softfp -O3 -include stddef.h" \
    --extra-asflags="-mfpu=neon -mfloat-abi=softfp" \
    --disable-everything \
    --disable-programs \
    --disable-doc \
    --disable-avformat \
    --disable-avdevice \
    --disable-avfilter \
    --disable-swresample \
    --disable-swscale \
    --disable-postproc \
    --disable-network \
    --disable-autodetect \
    --disable-debug \
    --disable-fast-unaligned \
    --enable-decoder=h264 \
    --enable-parser=h264 \
    --enable-neon \
    --enable-asm \
    --enable-static \
    --disable-shared

make -j"$(nproc)"
make install
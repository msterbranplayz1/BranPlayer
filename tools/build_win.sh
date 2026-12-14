#!/bin/bash
# build_win.sh -- build BranPlayer for Windows x64.
#
# One command, from any platform:
#   bash tools/build_win.sh
#
# It needs a mingw-w64 GCC (x86_64-w64-mingw32-gcc). The script finds it
# by itself: w64devkit (Windows, portable, nothing to install:
# https://github.com/skeeto/w64devkit/releases), a package-manager
# cross-compiler (Linux/macOS), or a toolchain tree you point W64DEVKIT
# or TC at. No flags, no options, no configuration: every setting the
# release build carries (optimization level, codegen policy, link set)
# is decided here, inside the script.
#
# Output: builds/<version>/BranPlayer_v<version>.exe
# (the version comes from BRAN_PLAYER_VERSION in src/player_win32.c)
#
# The object files are cached (first build compiles everything, later
# builds only recompile what changed) under a per-source-tree cache dir.
set -e
ROOT=$(cd "$(dirname "$0")/.." && pwd)
SRC="$ROOT/src"

# ---- find the toolchain -------------------------------------------------
MX=""
if [ -n "$W64DEVKIT" ] && [ -x "$W64DEVKIT/bin/x86_64-w64-mingw32-gcc" ]; then
    MX="$W64DEVKIT/bin"
elif [ -n "$TC" ] && [ -x "$TC/usr/bin/x86_64-w64-mingw32-gcc-win32" ]; then
    MX="$TC/usr/bin"          # an unpacked Debian mingw-w64 toolchain tree
fi
if [ -z "$MX" ] && command -v x86_64-w64-mingw32-gcc >/dev/null 2>&1; then
    MX=$(dirname "$(command -v x86_64-w64-mingw32-gcc)")
fi
if [ -z "$MX" ] && [ -n "$LOCALAPPDATA" ] \
   && [ -x "$LOCALAPPDATA/Programs/w64devkit/bin/x86_64-w64-mingw32-gcc" ]; then
    MX="$LOCALAPPDATA/Programs/w64devkit/bin"   # w64devkit default install
fi
[ -n "$MX" ] || { echo "build: no mingw-w64 compiler found." >&2
    echo "Install one of: w64devkit (Windows), mingw-w64 (Linux), mingw-w64 (Homebrew, macOS)." >&2
    exit 1; }
CC="$MX/x86_64-w64-mingw32-gcc"
RS="$MX/x86_64-w64-mingw32-windres"
export PATH="$MX:$PATH"   # windres shells out to the matching gcc
m() { cygpath -m "$1" 2>/dev/null || echo "$1"; }

# ---- the release settings (do not pass any of these by hand) -----------
# Everything the shipped exe is built with lives here. The AV1 decoder
# TUs build for x86-64-v3 (AVX2-class); the player and every other TU
# stay baseline, and WinMain gates on the CPU reporting AVX2 before any
# of that code can run.
OPT=-O3
# BRAN_TELEM compiles the deep-telemetry core (src/bran_telem.h) in --
# the flavor the v1.0.5 release exe is built with.  Without it the tree
# still builds: every telemetry site is inside #ifdef BRAN_TELEM.
DEFINES="-DBRAN_TELEM -DBRAN_SYNTH_FAST"
WARN="-Wall -Wno-unused-variable -Wno-format -Wno-unknown-pragmas -Wno-misleading-indentation"
PLAYER_INIT=-ftrivial-auto-var-init=zero
LINK="-Wl,--subsystem,windows"
LIBS="-lgdi32 -lcomctl32 -lcomdlg32 -lwinmm -lshell32 -lole32 -luuid -lshcore -luser32 -lkernel32 -ldbghelp -ld2d1 -ldwrite -lavrt -lwininet -loleaut32 -lwindowscodecs -luxtheme -lmsimg32 -lruntimeobject"
AV1_TUS="av1dec av1_env av1_filter av1_inter av1_itx av1_pred av1_tables av1_tile av1_foundry"

# ---- version + output ---------------------------------------------------
VER=$(sed -n 's/^#define BRAN_PLAYER_VERSION "\([^"]*\)".*/\1/p' "$SRC/player_win32.c")
[ -n "$VER" ] || { echo "build: BRAN_PLAYER_VERSION not found" >&2; exit 1; }
grep -q "VALUE \"FileVersion\", \"${VER#v}\"" "$SRC/app.rc" \
    || { echo "build: src/app.rc VERSIONINFO is not ${VER#v}" >&2; exit 1; }
OUT="$ROOT/builds/${VER#v}"
if [ -n "$LOCALAPPDATA" ]; then
    WORK=${WORK:-$(m "$LOCALAPPDATA")/BranPlayer-build/$(echo "$ROOT" | md5sum | cut -c1-12)}
else
    WORK=${WORK:-$HOME/.cache/BranPlayer-build/$(echo "$ROOT" | (md5sum 2>/dev/null || md5 -r) | cut -c1-12)}
fi
mkdir -p "$OUT" "$WORK"

TOOL="$($CC --version | head -n 1) @ $MX"
FLAGS="$OPT $DEFINES -I$(m "$SRC") $WARN"

# ---- compile (cached) ----------------------------------------------------
cc_obj() {
    local tu=$1 o=$2; shift 2
    local f=$o.flags
    printf '%s\n' "$TOOL | $FLAGS $*" > "$f.new"
    if [ -f "$o" ] && [ -f "$o.d" ] && cmp -s "$f" "$f.new" \
       && [ -z "$(find $(tr -d '\\' < "$o.d" | sed 's/^[^:]*:[^:]*://') -newer "$o" 2>&1)" ]; then
        return
    fi
    "$CC" $FLAGS "$@" -MMD -MF "$(m "$o").d" -c -o "$(m "$o")" "$(m "$SRC/$tu.c")"
    mv -f "$f.new" "$f"
}

DECOBJS=""
for t in branpl bran_rgbconv mp3dec jpegdec artsc mp4demux mkvdemux aacdec \
         ogg_demux opusdec h264dec av1dec av1_env av1_filter av1_inter \
         av1_itx av1_pred av1_tables av1_tile av1_foundry assr; do
    EXTRA=""
    for a in $AV1_TUS; do [ "$t" = "$a" ] && EXTRA="-march=x86-64-v3" && break; done
    cc_obj "$t" "$WORK/$t.o" $EXTRA
    DECOBJS="$DECOBJS $(m "$WORK/$t.o")"
done
(cd "$SRC" && "$RS" -O coff -o "$(m "$WORK/app_res.o")" app.rc)
DECOBJS="$DECOBJS $(m "$WORK/app_res.o")"

cc_obj player_win32 "$WORK/player.o" $PLAYER_INIT

# ---- link ----------------------------------------------------------------
"$CC" -o "$(m "$OUT/BranPlayer_$VER.exe")" "$(m "$WORK/player.o")" \
      $DECOBJS $LIBS $LINK
echo "built: $OUT/BranPlayer_$VER.exe"

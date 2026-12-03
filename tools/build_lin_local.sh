#!/bin/bash
# build_lin_local.sh -- cross-build BranPlayer for Windows x64 from Linux,
# with a locally-extracted mingw-w64 toolchain tree (no root, no package
# manager).
#
# One command:
#   bash tools/build_lin_local.sh
#
# The toolchain is the Debian mingw-w64 package set, unpacked anywhere
# with its dpkg layout intact (usr/bin, usr/x86_64-w64-mingw32,
# usr/lib/gcc/x86_64-w64-mingw32/...). The script looks for it in the
# places it usually ends up; to point somewhere else, set TC=<prefix>.
# Every build setting the release exe carries lives inside this file.
#
# Output: build_lin/BranPlayer_v<version>.exe
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=${ROOT:-$(cd "$HERE/.." && pwd)}
SRC=$ROOT/src
OUT=$ROOT/build_lin

# ---- find the toolchain tree -------------------------------------------
TC="${TC:-}"
if [ -z "$TC" ]; then
    for c in "$ROOT/../toolchain" "$ROOT/toolchain" /tmp/my-project/toolchain; do
        [ -x "$c/usr/bin/x86_64-w64-mingw32-gcc-win32" ] && TC="$c" && break
    done
fi
[ -n "$TC" ] && [ -x "$TC/usr/bin/x86_64-w64-mingw32-gcc-win32" ] \
    || { echo "build_lin_local: no mingw-w64 toolchain tree found." >&2
         echo "Set TC=<prefix holding usr/bin/x86_64-w64-mingw32-gcc-win32>" >&2
         exit 1; }
mkdir -p "$OUT"

CC=$TC/usr/bin/x86_64-w64-mingw32-gcc-win32
RS=$TC/usr/bin/x86_64-w64-mingw32-windres
RT=$TC/usr/x86_64-w64-mingw32
GF=$(dirname "$(dirname "$("$CC" -print-libgcc-file-name 2>/dev/null)")" )
[ -d "$GF" ] || GF=$TC/usr/lib/gcc/x86_64-w64-mingw32/14-win32

# ---- the release settings (same ones build_win.sh carries) -------------
OPT=-O3
DEFINES="-DBRAN_SYNTH_FAST"
WARN="-Wall -Wno-unused-variable -Wno-format -Wno-unknown-pragmas -Wno-misleading-indentation"
PLAYER_INIT=-ftrivial-auto-var-init=zero
LINK="-Wl,--subsystem,windows"
LIBS="-lgdi32 -lcomctl32 -lcomdlg32 -lwinmm -lshell32 -lole32 -luuid -lshcore -luser32 -lkernel32 -ldbghelp -ld2d1 -ldwrite -lavrt -lwininet -loleaut32 -lwindowscodecs -luxtheme -lmsimg32 -lruntimeobject"
AV1_TUS="av1dec av1_env av1_filter av1_inter av1_itx av1_pred av1_tables av1_tile av1_foundry"
COMMON="$OPT -B$GF/ -B$RT/lib/ -L$RT/lib/ $DEFINES -I$SRC $WARN"

VER=$(sed -n 's/^#define BRAN_PLAYER_VERSION "\([^"]*\)".*/\1/p' "$SRC/player_win32.c")
[ -n "$VER" ] || { echo "build_lin_local: BRAN_PLAYER_VERSION not found" >&2; exit 1; }
EXE="$OUT/BranPlayer_$VER.exe"

# ---- compile (cached by source timestamp) --------------------------------
SRCS="branpl bran_rgbconv mp3dec jpegdec mp4demux mkvdemux aacdec ogg_demux opusdec h264dec av1dec av1_env av1_filter av1_inter av1_itx av1_pred av1_tables av1_tile av1_foundry assr"
DECOBJS=""
for t in $SRCS; do
    EXTRA=""
    for a in $AV1_TUS; do [ "$t" = "$a" ] && EXTRA="-march=x86-64-v3" && break; done
    if [ ! -f "$OUT/$t.o" ] || [ "$SRC/$t.c" -nt "$OUT/$t.o" ]; then
        echo "CC $t.c"
        "$CC" $COMMON $EXTRA -c -o "$OUT/$t.o" "$SRC/$t.c"
    fi
    DECOBJS="$DECOBJS $OUT/$t.o"
done

if [ ! -f "$OUT/app_res.o" ] || [ "$SRC/app.rc" -nt "$OUT/app_res.o" ]; then
    (cd "$SRC" && "$RS" -I "$RT/include" -O coff -o "$OUT/app_res.o" app.rc)
fi
DECOBJS="$DECOBJS $OUT/app_res.o"

if [ ! -f "$OUT/player.o" ] || [ "$SRC/player_win32.c" -nt "$OUT/player.o" ]; then
    "$CC" $COMMON $PLAYER_INIT -c -o "$OUT/player.o" "$SRC/player_win32.c"
fi

# ---- link ----------------------------------------------------------------
"$CC" $COMMON -o "$EXE" "$OUT/player.o" $DECOBJS $LIBS $LINK
echo "BUILD_DONE: $EXE"
ls -la "$EXE"

#!/bin/bash
# build_lin_local.sh -- cross-build the BranPlayer Windows binaries with a
# locally-extracted mingw-w64 toolchain (no root needed).
#
#   TC=<prefix holding usr/bin/x86_64-w64-mingw32-gcc-win32> \
#      bash tools/build_lin_local.sh
#
# ROOT defaults to the handoff root (the parent of this script's directory).
# Mirrors tools/lin_session.sh part (B): same flags, same link line, object
# cache per source file.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=${ROOT:-$(cd "$HERE/.." && pwd)}
TC=${TC:?set TC= to the prefix holding usr/bin/x86_64-w64-mingw32-gcc-win32}
SRC=$ROOT/src
OUT=${OUT:-$ROOT/build_lin}
mkdir -p "$OUT"

CC=$TC/usr/bin/x86_64-w64-mingw32-gcc-win32
RS=$TC/usr/bin/x86_64-w64-mingw32-windres
RT=$TC/usr/x86_64-w64-mingw32
GF=$TC/usr/lib/gcc/x86_64-w64-mingw32/14-win32
[ -x "$CC" ] || { echo "no $CC"; exit 1; }

# The lane's toolchain rebuild (this sandbox): the Debian mingw-w64 debs,
# extracted under $TC with the dpkg layout intact (usr/bin,
# usr/x86_64-w64-mingw32, usr/lib/gcc/x86_64-w64-mingw32/14-win32).  With the
# layout intact the DRIVER DEFAULTS resolve every header/lib; the old
# --sysroot/-isystem pair (written for the previous sandbox's Fedora-style
# tree) actively broke the stddef.h include_next chain (the -isystem moved
# the mingw dir ahead of GCC's own; the sysroot broke the /usr/lib/gcc
# lookup), so the lookup flags are GONE and only the -B/-L (harmless
# duplicates of the defaults) remain.  Codegen flags are unchanged.
LIBS="-lgdi32 -lcomctl32 -lcomdlg32 -lwinmm -lshell32 -lole32 -luuid -lshcore -luser32 -lkernel32 -ldbghelp -ld2d1 -ldwrite -lavrt -lwininet -loleaut32 -lwindowscodecs -luxtheme -lmsimg32 -lruntimeobject"
COMMON="-O3 -B$GF/ -B$RT/lib/ -L$RT/lib/ -DBRAN_TELEM -DBRAN_SYNTH_FAST -I$SRC -Wall -Wno-unused-variable -Wno-format -Wno-unknown-pragmas -Wno-misleading-indentation"
PLAYER_INIT=-ftrivial-auto-var-init=zero

# S355 (v143.00-pre-26): the AV1 decoder TUs compile at x86-64-v3 (the
# deep dive's F2: +3.5% measured, hash-identical; only scalar code
# benefits -- the SIMD kernels are runtime-dispatched twins).  The
# player TU and every non-AV1 TU stay BASELINE, so the first AVX2
# instruction can only execute behind WinMain's S355 AVX2 gate.
# NOTE: the object cache is -nt based -- when FLAG POLICY changes,
# delete the affected .o files (or the whole OUT dir) once, by hand.
AV1_TUS="av1dec av1_env av1_filter av1_inter av1_itx av1_pred av1_tables av1_tile av1_foundry"
V3FLAGS="-march=x86-64-v3"

SRCS="branpl bran_rgbconv mp3dec jpegdec artsc mp4demux mkvdemux aacdec ogg_demux opusdec h264dec av1dec av1_env av1_filter av1_inter av1_itx av1_pred av1_tables av1_tile av1_foundry assr"

# object cache: rebuild only when the source is newer
DECOBJS=""
for t in $SRCS; do
    EXTRA=""
    for a in $AV1_TUS; do
        if [ "$t" = "$a" ]; then EXTRA="$V3FLAGS"; break; fi
    done
    if [ ! -f "$OUT/$t.o" ] || [ "$SRC/$t.c" -nt "$OUT/$t.o" ]; then
        echo "CC $t.c ${EXTRA:+($EXTRA)}"
        "$CC" $COMMON $EXTRA -c -o "$OUT/$t.o" "$SRC/$t.c"
    fi
    DECOBJS="$DECOBJS $OUT/$t.o"
done

if [ ! -f "$OUT/app_res.o" ] || [ "$SRC/app.rc" -nt "$OUT/app_res.o" ]; then
    (cd "$SRC" && "$RS" -I "$RT/include" -O coff -o "$OUT/app_res.o" app.rc)
fi
DECOBJS="$DECOBJS $OUT/app_res.o"

"$CC" $COMMON -DBRAN_RIG $PLAYER_INIT -c -o "$OUT/player_rig.o" "$SRC/player_win32.c"
"$CC" $COMMON -o "$OUT/BranPlayer_rig.exe" "$OUT/player_rig.o" $DECOBJS $LIBS -Wl,--subsystem,windows
"$CC" $COMMON $PLAYER_INIT -c -o "$OUT/player_ship.o" "$SRC/player_win32.c"
"$CC" $COMMON -o "$OUT/BranPlayer_ship.exe" "$OUT/player_ship.o" $DECOBJS $LIBS -Wl,--subsystem,windows
echo "BUILD_DONE $OUT"
ls -la "$OUT"/BranPlayer_*.exe

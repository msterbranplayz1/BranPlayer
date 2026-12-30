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
# r45: THE PUBLIC EXE HAS NO LOGGING.  BRAN_TELEM (the deep-telemetry
# core, src/bran_telem.h) is NO LONGER defined for the public build:
# every telemetry site is inside #ifdef BRAN_TELEM, so the stage
# timers in the AV1 hot path, the 500ms system sampler thread, the
# per-frame ring and the [TELEM]/LOG2 instruments compile out entirely
# (the v1.0.5-r44 public builds compiled them in with their output
# stubbed -- dead weight in the decode path).  BRAN_PUBLIC keeps
# stat_emit, the crash log, the dialog log and OutputDebugString out.
# The decoder path is byte-for-byte the same without the define (the
# telem header is empty when it is not defined).
DEFINES="-DBRAN_PUBLIC -DBRAN_SYNTH_FAST"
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

# ---- the import gate (the v1.0.6 re-ship lesson) --------------------------
# The release exe must run on a CLEAN Windows box: it may import ONLY
# operating-system DLLs.  A mingw gcc whose driver is the -posix flavor
# auto-links libwinpthread-1.dll into every binary it builds, and the
# release then dies at boot with "libwinpthread-1.dll was not found" on
# any machine that does not have a mingw runtime installed.  (The tree
# itself needs no pthread runtime: every thread/mutex site is behind
# `#ifdef _WIN32` Win32 primitives.)  If this gate fires, point the
# toolchain driver symlink at x86_64-w64-mingw32-gcc-win32 (the flavor
# every released exe was built with) and rebuild.
SYS_DLLS="ADVAPI32.dll COMCTL32.dll comdlg32.dll d2d1.dll DWrite.dll \
GDI32.dll KERNEL32.dll MSIMG32.dll dbghelp.dll msvcrt.dll ole32.dll \
api-ms-win-core-winrt-l1-1-0.dll api-ms-win-core-winrt-string-l1-1-0.dll \
SHCORE.dll SHELL32.dll USER32.dll UxTheme.dll WININET.dll WINMM.dll"
BAD=0
IMPORTS=$("$MX/x86_64-w64-mingw32-objdump" -p "$OUT/BranPlayer_$VER.exe" \
          2>/dev/null | sed -n 's/[[:space:]]*DLL Name: //p')
[ -n "$IMPORTS" ] || { echo "import gate FAIL: x86_64-w64-mingw32-objdump \
could not read the exe's import table" >&2; exit 1; }
for dll in $IMPORTS; do
    case " $SYS_DLLS " in
        *" $dll "*) ;;
        *) echo "import gate FAIL: unexpected DLL import '$dll' \
(release exe must be self-contained; win32 driver, not -posix)" >&2
          BAD=1 ;;
    esac
done
[ "$BAD" = 0 ] || { rm -f "$OUT/BranPlayer_$VER.exe"; exit 1; }
echo "import gate OK ($(echo $IMPORTS | wc -w) system DLLs)"
echo "built: $OUT/BranPlayer_$VER.exe"

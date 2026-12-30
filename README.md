<div align="center">

<img src="branplayer_icon.png" width="144" alt="BranPlayer icon">

# BranPlayer

A Windows 10/11 x64 media player written in C, uses its own from-scratch decoders written against the ISO/IEC and RFC specs.

</div>

Every codec in it is a clean-room implementation, written from the normative text: MP3 against ISO/IEC 11172-3 and 13818-3, AAC-LC against ISO/IEC 14496-3, Opus against RFC 6716, H.264 against ITU-T H.264 (ISO/IEC 14496-10), AV1 against the AV1 Bitstream & Decoding Process Specification v1.0.0 with Errata 1, JPEG against ISO/IEC 10918-1, the MP4 demuxer against ISO/IEC 14496-12, and the Ogg reader against RFC 3533 and RFC 7845. Nothing is ported from ffmpeg, libav, dav1d or libass, and nothing links against them either. Reference decoders were only ever used as black-box oracles to prove the output is bit-exact, and that is the standing rule in this codebase: every optimized path (SIMD, threading, whatever) must produce byte-identical output to the plain path, or it does not ship.

The shell is custom drawn (no menu bar, red accent theme, album art reactive background glow), there is a live 32 band waveform analyzer, taskbar transport buttons and the Windows volume flyout do the right thing through the System Media Transport Controls, and seeking is exact-frame. While a video seek grinds to its landing frame, the scrubber shows the decode as it happens: the progress bar snaps to the keyframe the decode restarts from, a translucent red stretch fills up to the actual decoding position, and the handle waits at the frame you asked for until the landing. Decoding is multithreaded, tile parallel AV1 entropy decode and frame threaded H.264, with runtime SIMD dispatch that picks AVX-512 or AVX2 paths when the hardware has them. DisplayFit Decode makes the AV1 decoder display aware: when the monitor's current resolution is exactly half the video's coded size (a 4K file on a 1080p screen), the pixel domain, motion compensation, intra prediction, reconstruction, decodes at the monitor's own resolution while the symbol domain stays bit-exact full-resolution, so seeking and sync are identical to a full decode; typical frames decode 2-2.8x faster and the video ring uses a quarter of the memory. The lane arms automatically at an exact 2:1 fit and never on other ratios, and `BRAN_DFD=0` restores the full-resolution decoder. Memory stays bounded no matter how big the file is: video containers are memory-mapped, and MP3s stream through a sliding window over a read-only file mapping instead of being loaded whole, so a 100 MB track plays with only a few MB of it in RAM (a 4 MB decode ring plus a 2 MB window), and any track kept whole for instant backward seeking is capped at a 4 MB decode buffer no matter its length. Background decode work is paced and runs below normal priority, so opening a big file never pins the CPU at 100%. Dragging the window edge stays smooth at any window size: the window keeps repainting live at every step of the drag, with only the heavy full-window passes, the background canvas re-render and the whole-frame video re-filter, held for the moment the edge is dropped, so the content tracks the resize without freezing or lagging. Opening a file parses the container once, not twice, so a large high-bitrate video comes up faster.

Seeking in MP3s of any size is instant, cheap and seamless in both directions. The header walk that runs at open records a sparse frame checkpoint map (about 6 KB per 100 MB of audio), and every later seek, backward or forward, resumes the search from the nearest checkpoint instead of re-walking the file from the start, so scrubbing or holding the seek keys never pegs a core or drops the audio. Landing is also bit-exact: an MP3 frame's audio data usually begins in earlier frames (the codec's bit reservoir), so after any seek the decoder warms up on the frames before the landing point and throws the audio away, which means the first samples you hear after a backward seek are identical to what continuous playback would have produced, with no muffled or dropped instant at the cut.

BranPlayer has a real settings window now: press Ctrl+P or click the gear on the title bar. General sets the Near Seek (arrow keys) and Far Seek (J / L) distances on stepped 1-15s sliders and gates the 0-9 percentage seeking keys; Appearance switches the theme (Dark, Light, or System Default with a live preview of audio mode), scales the UI font size, and turns on High Contrast; Experimental has DisplayFit, the display-aware decode lane that improves performance (4K files for now, native support in a future update hopefully), now an explicit opt-in that can be flipped mid-video and lands the playback back at the same position. Settings are found at %LOCALAPPDATA%\BranPlayer\setting.json.

While media plays, Discord Rich Presence shows it on your profile.

On first launch the empty player sits on its icon with an open invite: drag and drop a file anywhere, press Ctrl+O, or pick Open file from the title bar menu.

## Building

The player itself runs on Windows, so from any platform you build the same Windows x64 exe with a mingw-w64 GCC. There is no cmake and no makefile, one shell script does the whole build:

```sh
bash tools/build_win.sh
```

You get `builds/1.1.0/BranPlayer_v1.1.0.exe`. The command takes no flags and needs no configuration: the optimization level, the codegen policy and the full link set the release build carries are decided inside the script, and it caches object files so a second build only recompiles what changed.

### Windows

Get w64devkit, a portable mingw-w64 toolchain with nothing to install. It also ships bash, which the build script runs under:

https://github.com/skeeto/w64devkit/releases

Download the w64devkit-x64 self extracting archive, run it, open w64devkit.exe that appears in the unpacked folder (that is a terminal with the compiler on PATH), cd into this repo, run the build command above. The script also finds w64devkit on its own if you installed it into `%LOCALAPPDATA%\Programs\w64devkit`, or any `x86_64-w64-mingw32-gcc` that is already on your PATH.

### Linux

The mingw-w64 cross compiler from your package manager:

```sh
sudo apt install mingw-w64        # Debian, Ubuntu (https://packages.debian.org/stable/mingw-w64)
sudo dnf install mingw64-gcc      # Fedora
sudo pacman -S mingw-w64-gcc      # Arch
```

Then run the build command above, the script finds `x86_64-w64-mingw32-gcc` on PATH. If you would rather not install with root, unpack the Debian mingw-w64 toolchain anywhere and run `bash tools/build_lin_local.sh`; it finds the toolchain tree by itself (or set `TC=` to its location).

The toolchain project itself: https://www.mingw-w64.org/

### macOS

Homebrew's mingw-w64:

```sh
brew install mingw-w64
```

Homebrew is at [brew.sh](https://brew.sh) and the formula page is [mingw-w64](https://formulae.brew.sh/formula/mingw-w64). Then run the build command above, same as on Linux.

## File support

| | what plays |
|---|---|
| Audio | MP3 (MPEG-1/2/2.5 Layer III), AAC-LC, Opus, WAV (16 bit PCM) |
| Video | H.264, AV1, MJPEG |
| Containers | MP4 (.mp4, .m4v), M4A, MKV, WebM, Ogg (.ogg, .opus) |
| Subtitles | ASS/SSA, SRT, WebVTT and tx3g embedded in the container |
| Playlists | .branpl, BranPlayer's own playlist format (embeds the tracks, stays seekable) |

The ASS renderer is written from scratch too, and MKV font attachments get registered at open, so releases that ship their fonts render the way the subber intended. Album covers are JPEG only, pulled from ID3v2 APIC frames (2.2/2.3/2.4) and decoded by the in-house JPEG decoder; a PNG cover is ignored.

## License

GPL-3.0, see [LICENSE](LICENSE).

Maintained by [@msterbranplayz1](https://github.com/msterbranplayz1).

#!/usr/bin/env python3
"""Verify the BranPlayer exes: PE header, machine/subsystem, version stamps
(resource strings are UTF-16LE), the compiled-in version define, md5/sha256.
Usage: [BP_VER=1.0.5] pe_verify.py <exe> [<exe> ...]
BP_VER defaults to 1.0.5 (the released exe); the "stale" check looks for the previous patch
(any dot form: the LAST component decrements)."""
import hashlib, os, struct, sys

V = os.environ.get('BP_VER', '1.0.5')
parts = V.split('.')
parts[-1] = str(int(parts[-1]) - 1)
PREV = 'v' + '.'.join(parts)
all_ok = True

for path in sys.argv[1:]:
    data = open(path, 'rb').read()
    assert data[:2] == b'MZ', 'no MZ'
    pe = struct.unpack_from('<I', data, 0x3C)[0]
    assert data[pe:pe + 4] == b'PE\0\0', 'no PE signature'
    machine, nsec = struct.unpack_from('<HH', data, pe + 4)
    optsz = struct.unpack_from('<H', data, pe + 20)[0]
    magic = struct.unpack_from('<H', data, pe + 24)[0]
    subsys = struct.unpack_from('<H', data, pe + 24 + 68)[0]
    chars = struct.unpack_from('<H', data, pe + 22)[0]
    ver_fv = data.find(V.encode('utf-16le'))
    ver_ofn = data.find(f'BranPlayer_v{V}.exe'.encode('utf-16le'))
    ver_def = data.find(f'v{V}'.encode())
    old = data.find(PREV.encode())
    md5 = hashlib.md5(data).hexdigest()
    sha = hashlib.sha256(data).hexdigest()
    print(f'{path}')
    print(f'  size={len(data):,} machine=0x{machine:04x} ({("i386" if machine == 0x14c else "x64" if machine == 0x8664 else "?")})'
          f' sections={nsec} optmagic=0x{magic:x} subsystem={subsys} (2=GUI) chars=0x{chars:04x}')
    print(f'  "{V}" utf16 @{ver_fv}  "BranPlayer_v{V}.exe" utf16 @{ver_ofn}  "v{V}" ascii @{ver_def}  stale "{PREV}" @{old}')
    print(f'  md5={md5} sha256={sha}')
    ok = machine == 0x8664 and magic == 0x20b and subsys == 2 and ver_fv >= 0 and ver_ofn >= 0 and ver_def >= 0 and old < 0
    print('  ' + ('OK' if ok else 'FAIL'))
    all_ok = all_ok and ok
sys.exit(0 if all_ok else 1)

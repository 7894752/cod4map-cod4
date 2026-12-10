#!/usr/bin/env python3
"""Build cod4map.exe with the Visual C++ 2005 (VC8) tool chain.

    python -I build\\build.py --vc <VC folder> --sdk <Platform SDK folder> --dxsdk <DirectX SDK folder>

The folders can also come from the environment (COD4MAP_VC, COD4MAP_SDK, COD4MAP_DXSDK).
The build compiles every unit listed in cod4map.json, links the image, embeds the manifest and
writes the link-time stamp fields recorded in the manifest.  The program is never run.
Needs only the Python standard library.
"""
import argparse
import hashlib
import json
import os
import struct
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
HIDDEN = 0x08000000 if os.name == 'nt' else 0
ALIAS = Path('C:/Program Files/Microsoft Visual Studio 8')


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def fail(message):
    print('ERROR: ' + message, file=sys.stderr)
    sys.exit(1)


def verify(root, files, what):
    for name, expected in files.items():
        path = root / name
        if not path.is_file():
            fail('%s: missing %s' % (what, path))
        if sha256(path) != expected:
            fail('%s: %s is not the expected version' % (what, path))


def run(command, cwd, env, log):
    done = subprocess.run([str(c) for c in command], cwd=str(cwd), env=env, stdin=subprocess.DEVNULL,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, creationflags=HIDDEN, timeout=600)
    text = done.stdout.decode('mbcs' if os.name == 'nt' else 'utf-8', 'replace')
    log.write_text(' '.join(str(c) for c in command) + '\n' + text, encoding='utf-8')
    if done.returncode:
        fail('%s failed (exit %d), see %s\n%s' % (Path(str(command[0])).name, done.returncode, log, text[-3000:]))


def junction(link, target):
    done = subprocess.run(['cmd.exe', '/d', '/c', 'mklink', '/J', str(link), str(target)],
                          capture_output=True, creationflags=HIDDEN)
    if done.returncode:
        fail('cannot create the directory junction %s (run from an elevated prompt, or install the compiler '
             'at that path): %s' % (link, done.stdout.decode('mbcs', 'replace')))


def same_directory(a, b):
    return os.path.normcase(os.path.realpath(a)) == os.path.normcase(os.path.realpath(b))


class HeaderAlias:
    """Makes the compiler headers visible under C:\\Program Files\\Microsoft Visual Studio 8\\VC\\include.

    The original image contains that path (the header xdebug), so the units that use it have to be
    compiled with the headers at that place.  An existing installation is used as it is; otherwise a
    directory junction is created for the length of the build and removed again afterwards."""

    def __init__(self, vc, scratch, check):
        self.vc = vc
        self.scratch = scratch
        self.check = check
        self.created = []

    def __enter__(self):
        include = ALIAS / 'VC/include'
        if include.is_dir():
            self.headers = include
            self.check(include)
            return self
        if (ALIAS / 'VC').is_dir() and not os.path.islink(ALIAS / 'VC'):
            # a partial installation: only the missing include folder is supplied
            junction(include, self.vc / 'include')
            self.created.append(include)
            self.headers = include
            self.check(include)
            return self
        if ALIAS.exists():
            fail('%s exists but has no VC\\include; move it away for the build' % ALIAS)
        view = self.scratch / 'VisualStudio8'
        view.mkdir(parents=True, exist_ok=True)
        junction(view / 'VC', self.vc)
        self.created.append(view / 'VC')
        junction(ALIAS, view)
        self.created.append(ALIAS)
        self.headers = include
        self.check(include)
        return self

    def __exit__(self, *exc):
        for link in reversed(self.created):
            if os.path.lexists(link):
                os.rmdir(link)  # removes the junction only, never its target


def pe_checksum(data):
    """The checksum Windows computes for an image whose CheckSum field is zero."""
    total = 0
    padded = data + b'\0' * (len(data) & 1)
    for (word,) in struct.iter_unpack('<H', padded):
        total += word
        total = (total & 0xFFFF) + (total >> 16)
    total = (total & 0xFFFF) + (total >> 16)
    return (total + len(data)) & 0xFFFFFFFF


def stamp(image, manifest):
    data = bytearray(image)
    for field in manifest['stamp']:
        raw = bytes.fromhex(field['bytes'])
        data[field['offset']:field['offset'] + len(raw)] = raw
    at = manifest['stamp_checksum_offset']
    data[at:at + 4] = b'\0\0\0\0'
    data[at:at + 4] = struct.pack('<I', pe_checksum(bytes(data)))
    return bytes(data)


def expand(text, values):
    for key, value in values.items():
        text = text.replace('{' + key + '}', value)
    return text


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--vc', type=Path, default=os.environ.get('COD4MAP_VC', 'C:/Program Files/Microsoft Visual Studio 8/VC'),
                    help='VC folder of Visual C++ 2005 (contains bin, include, lib)')
    ap.add_argument('--sdk', type=Path, default=os.environ.get('COD4MAP_SDK', 'C:/Program Files/Microsoft Platform SDK'),
                    help='Windows Platform SDK 2003 R2 folder (contains Include, Lib, Bin/mt.exe)')
    ap.add_argument('--dxsdk', type=Path, default=os.environ.get('COD4MAP_DXSDK', 'C:/Program Files/Microsoft DirectX SDK (June 2007)'),
                    help='DirectX SDK folder (contains Include and Lib/x86/d3dx9.lib)')
    ap.add_argument('--out', type=Path, default=HERE / 'out', help='output folder (emptied files are overwritten)')
    ap.add_argument('--no-verify', action='store_true', help='skip the check of the tool chain files')
    args = ap.parse_args()

    manifest = json.loads((HERE / 'cod4map.json').read_text(encoding='utf-8'))
    vc, sdk, dxsdk = (p.resolve() for p in (args.vc, args.sdk, args.dxsdk))
    ide = vc.parent / 'Common7/IDE'
    if not args.no_verify:
        tc = manifest['toolchain']
        verify(vc, tc['vc'], 'Visual C++')
        verify(ide, tc['ide'], 'Visual C++ IDE')
        verify(sdk, tc['sdk'], 'Platform SDK')
        verify(dxsdk, tc['dxsdk'], 'DirectX SDK')
        verify(vc / 'include', manifest['vc_headers'], 'Visual C++ headers')

    out = args.out.resolve()
    obj = out / 'obj'
    work = out / 'work'
    for folder in (obj, work):
        folder.mkdir(parents=True, exist_ok=True)
    src = ROOT / 'src'
    values = {'src': str(src), 'vc': str(vc), 'sdk': str(sdk), 'dxsdk': str(dxsdk)}

    base_env = {k: v for k, v in os.environ.items() if k.upper() not in ('INCLUDE', 'LIB', 'CL', '_CL_', 'LINK', '_LINK_')}
    base_env['PATH'] = os.pathsep.join([str(vc / 'bin'), str(ide), base_env.get('PATH', '')])
    base_env['LIB'] = os.pathsep.join([str(vc / 'lib'), str(sdk / 'Lib')])
    flags = ['/nologo', '/c', '/Od', '/Ob0', '/Oy-', '/MTd', '/GS', '/Zi', '/GL-', '/DWIN32', '/D_CONSOLE', '/D_DEBUG', '/EHsc']
    cl = vc / 'bin/cl.exe'

    units = manifest['units']
    order = [u for u in units if u.get('pch') == 'create'] + [u for u in units if u.get('pch') != 'create']
    pch_file = obj / 'triangle.pch'
    shared_pdb = work / 'triangle_unit' / 'compiler.pdb'
    started = time.monotonic()
    def check_headers(include):
        if not args.no_verify:
            verify(include, manifest['vc_headers'], 'Visual C++ headers at ' + str(include))

    with HeaderAlias(vc, out / 'alias', check_headers) as alias:
        for number, unit in enumerate(order, 1):
            folder = work / ('triangle_unit' if unit.get('pch') == 'create' else unit['obj'])
            folder.mkdir(parents=True, exist_ok=True)
            env = dict(base_env)
            headers = alias.headers if unit.get('alias') else vc / 'include'
            env['INCLUDE'] = os.pathsep.join([str(headers), str(sdk / 'Include')])
            env['TMP'] = env['TEMP'] = str(folder)
            command = [cl, *flags]
            if unit.get('lang'):
                command.append(unit['lang'])
            command += ['/I' + expand(i, values).replace('/', '\\') for i in unit.get('include', [])]
            if unit.get('pch') == 'create':
                command += ['/Ycnew', '/Fp' + str(pch_file)]
            elif unit.get('pch') == 'use':
                command += ['/Yunew', '/Fp' + str(pch_file)]
            command += ['/Fo' + str(obj / (unit['obj'] + '.obj')),
                        '/Fd' + str(shared_pdb if unit.get('pch') else folder / 'compiler.pdb'),
                        expand(unit['file'], values)]
            print('[%d/%d] %s' % (number, len(order), unit['source']), flush=True)
            run(command, src / unit['cwd'], env, folder / 'compile.log')

    link_env = dict(base_env)
    link_env['TMP'] = link_env['TEMP'] = str(work)
    image = out / 'cod4map_unstamped.exe'
    response = list(manifest['link']['flags'])
    response += ['/OUT:' + str(image), '/PDB:' + str(out / 'cod4map.pdb'), '/MAP:' + str(out / 'cod4map.map')]
    response += [str(obj / (u['obj'] + '.obj')) for u in units]
    response += [expand(lib, values) for lib in manifest['link']['libraries']]
    rsp = out / 'link.rsp'
    rsp.write_text('\n'.join('"%s"' % r if ' ' in r else r for r in response) + '\n', encoding='ascii')
    print('linking %d objects' % len(units), flush=True)
    run([vc / 'bin/link.exe', '@' + str(rsp)], out, link_env, out / 'link.log')
    run([sdk / 'Bin/mt.exe', '-manifest', ROOT / manifest['link']['manifest'], '-outputresource:%s;1' % image],
        out, link_env, out / 'manifest.log')

    final = out / 'cod4map.exe'
    final.write_bytes(stamp(image.read_bytes(), manifest))
    digest = sha256(final)
    print('%s  %s  (%.0f s)' % (digest, final, time.monotonic() - started))
    if digest == manifest['original_sha256']:
        print('IDENTICAL to the original image')
        return 0
    print('DIFFERENT from the original image (expected %s)' % manifest['original_sha256'])
    return 1


if __name__ == '__main__':
    sys.exit(main())

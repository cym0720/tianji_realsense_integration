"""Verify an exported controller file inventory and publish an offline rollback archive."""
import argparse
import hashlib
from pathlib import Path, PurePosixPath
import os
import re
import tarfile
import tempfile

APPS = {
    'drag': ('bin/run-drag', 'bin/button_drag_service', 'etc/drag.env', 'etc/drag.logrotate',
             'source/third_party/TJ_FX_ROBOT_CONTRL_SDK/contrlSDK100343/libMarvinSDK.so'),
    'startup': ('bin/run-startup', 'bin/tianji_check', 'etc/startup.logrotate'),
    'observer': ('bin/run-observer', 'bin/button_observer', 'etc/observer.env', 'etc/observer.logrotate'),
}
LIB = 'lib/i386-linux-gnu/'
USR = 'usr/lib/i386-linux-gnu/'
LINKS = {'lib/ld-linux.so.2': 'i386-linux-gnu/ld-2.19.so', USR+'libstdc++.so.6': 'libstdc++.so.6.0.19',
         **{LIB+f'lib{p}.so.{n}': f'lib{p}-2.19.so' for p, n in [('c', 6), ('m', 6), ('pthread', 0), ('rt', 1)]}}
FILES = ({f'etc/init/cym-tianji-{key}.conf' for key in APPS} |
         {f'mnt/cym-tianji-{key}/{part}' for key, parts in APPS.items() for part in parts} |
         {'mnt/cym-tianji/lib/libMarvinSDK.so', LIB+'libgcc_s.so.1'} |
         {str(PurePosixPath(p).parent / q) for p, q in LINKS.items()})


def _unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f'duplicate: {key}')
        result[key] = value
    return result


def verify(stream, sums, metadata, *, packaged=False):
    hashes = _unique((path, digest) for digest, path in (line.split('  ', 1) for line in sums.splitlines()))
    links = _unique((p, t) for _, p, t in (s.split() for s in metadata.splitlines() if s.startswith('link ')))
    modes = _unique((p, (int(m, 8), int(u), int(g)))
                    for m, u, g, p in (s.split() for s in metadata.splitlines() if not s.startswith('link ')))
    if hashes.keys() != FILES or modes.keys() != FILES or links != LINKS:
        raise ValueError('file/link inventory does not equal the audited current layout')
    expected = FILES | LINKS.keys()
    if packaged:
        expected |= {'SHA256SUMS', 'MODES-AND-LINKS'}
    with tarfile.open(stream, 'r:*') as archive:
        members = _unique((m.name, m) for m in archive)
        if members.keys() != expected:
            raise ValueError('tar files differ from the inventory')
        for path, member in members.items():
            if path in links:
                if not member.issym() or member.linkname != links[path] or (member.uid, member.gid) != (0, 0):
                    raise ValueError(f'invalid link: {path}')
                continue
            if not member.isfile():
                raise ValueError(f'not a regular file: {path}')
            data = archive.extractfile(member)
            if data is None:
                raise ValueError(f'missing archive payload: {path}')
            if path in hashes:
                if (member.mode, member.uid, member.gid) != modes[path] or not re.fullmatch('[a-f0-9]{64}', hashes[path]):
                    raise ValueError(f'mode/ownership/hash inventory mismatch: {path}')
                digest = hashlib.sha256()
                for chunk in iter(lambda: data.read(256*1024), b''):
                    digest.update(chunk)
                if digest.hexdigest() != hashes[path]:
                    raise ValueError(f'SHA256 mismatch: {path}')
            elif data.read().decode() != (sums if path == 'SHA256SUMS' else metadata):
                raise ValueError(f'unexpected archive inventory content: {path}')


def pack(export, output):
    sums, metadata = ((export / name).read_text() for name in ('SHA256SUMS', 'MODES-AND-LINKS'))
    source = export / 'stream.tar'
    reread = (export / 'rehash.txt').read_text()
    if not reread.startswith(sums):
        raise ValueError('remote inventory changed during read-only export')
    hashes = {p: h for h, p in (line.split('  ', 1) for line in sums.splitlines())}
    expected = {hashes[f'mnt/cym-tianji-{app}/bin/{binary}'] for app, binary in
                (('drag', 'button_drag_service'), ('observer', 'button_observer'))}
    running = {h for h, p in (line.split('  ', 1) for line in reread[len(sums):].splitlines() if '  ' in line)
               if re.fullmatch(r'/proc/[0-9]+/exe', p)}
    if expected != running:
        raise ValueError('running executable hashes differ from the exported binaries')
    verify(source, sums, metadata)
    with tempfile.NamedTemporaryFile(dir=output.parent) as temp:
        with tarfile.open(source, 'r:') as original, tarfile.open(temp.name, 'w:gz', format=tarfile.PAX_FORMAT) as result:
            for member in original:
                result.addfile(member, original.extractfile(member) if member.isfile() else None)
            for name in ('SHA256SUMS', 'MODES-AND-LINKS'):
                result.add(export / name, arcname=name, recursive=False)
        verify(temp.name, sums, metadata, packaged=True)
        os.link(temp.name, output)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('export', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args(argv)
    pack(args.export, args.output)
    print(f'Verified {len(FILES)} files and {len(LINKS)} loader links: {args.output}')



if __name__ == '__main__':
    main()

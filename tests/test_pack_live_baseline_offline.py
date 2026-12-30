import hashlib
import io
import tarfile

import pytest

from robot_integration.diagnostics import live_baseline as baseline


def make_export(path, corrupted):
    hashes, metadata, running = [], [], []
    with tarfile.open(path/'stream.tar', 'w') as tar:
        for name in sorted(baseline.FILES):
            data = name.encode()
            digest = hashlib.sha256(data).hexdigest()
            hashes.append(f'{digest}  {name}\n')
            if name.endswith(('/bin/button_drag_service', '/bin/button_observer')):
                running.append(f'{digest}  /proc/{len(running)+1}/exe\n')
            member = tarfile.TarInfo(name)
            member.size = len(data)
            metadata.append(f'644 0 0 {name}\n')
            tar.addfile(member, io.BytesIO(data))
        for name, target in baseline.LINKS.items():
            metadata.append(f'link {name} {target}\n')
            member = tarfile.TarInfo(name)
            member.type = tarfile.SYMTYPE
            member.linkname = 'not-a-dependency' if corrupted else target
            tar.addfile(member)
    (path/'SHA256SUMS').write_text(''.join(hashes))
    (path/'MODES-AND-LINKS').write_text(''.join(metadata))
    (path/'rehash.txt').write_text(''.join(hashes+running))


@pytest.mark.parametrize('corrupted', [False, True])
def test_inventory_validates_active_hashes_and_loader_links(tmp_path, corrupted):
    make_export(tmp_path, corrupted)
    package = tmp_path/'offline.tar.gz'
    if corrupted:
        with pytest.raises(ValueError, match='invalid link'):
            baseline.pack(tmp_path, package)
        assert not package.exists()
        return
    baseline.pack(tmp_path, package)
    with tarfile.open(package) as tar:
        assert set(tar.getnames()) == baseline.FILES | baseline.LINKS.keys() | {'SHA256SUMS', 'MODES-AND-LINKS'}
    current = (tmp_path/'rehash.txt').read_text()
    (tmp_path/'rehash.txt').write_text(current.split('  /proc/')[0].rsplit('\n', 1)[0]+'\n')
    with pytest.raises(ValueError, match='running executable hashes'):
        baseline.pack(tmp_path, tmp_path/'untrusted.tar.gz')

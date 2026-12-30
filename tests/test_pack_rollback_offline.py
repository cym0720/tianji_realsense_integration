"""Pack only synthetic files: never read or alter the live controller."""
import hashlib
from pathlib import Path
import stat
import subprocess
import tarfile

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / 'controller/pack-rollback-offline.sh'
BASELINE = (
    'etc/init/cym-tianji-drag.conf', 'etc/init/cym-tianji-startup.conf',
    'mnt/cym-tianji-drag/bin/run-drag', 'mnt/cym-tianji-drag/bin/button_drag_service',
    'mnt/cym-tianji-drag/etc/drag.env', 'mnt/cym-tianji-drag/etc/drag.logrotate',
    'mnt/cym-tianji-startup/bin/run-startup', 'mnt/cym-tianji-startup/bin/tianji_check',
    'mnt/cym-tianji-startup/etc/startup.logrotate', 'mnt/shared/lib/libMarvinSDK.so',
)


@pytest.fixture
def export_tree(tmp_path):
    root = tmp_path / 'export'
    manifest = tmp_path / 'SHA256SUMS'
    output = tmp_path / 'rollback.tar.gz'

    def add(path, data=b'fixture\n'):
        full = root / path
        full.parent.mkdir(parents=True, exist_ok=True)
        full.write_bytes(data)
        return f'{hashlib.sha256(data).hexdigest()}  {path}\n'

    manifest.write_text(''.join(add(path) for path in BASELINE))
    (root / BASELINE[2]).chmod(0o750)
    (root / BASELINE[4]).chmod(0o640)

    def pack():
        return subprocess.run(['bash', str(SCRIPT), str(root), str(manifest), str(output)],
                              capture_output=True, text=True, timeout=15)

    return root, manifest, output, add, pack


def test_pack_verified_archive_preserves_file_modes(export_tree):
    _, manifest, output, _, pack = export_tree
    result = pack()
    assert result.returncode == 0, result.stderr
    with tarfile.open(output, 'r:gz') as tar:
        assert set(tar.getnames()) == {*BASELINE, 'SHA256SUMS'}
        assert tar.extractfile('SHA256SUMS').read() == manifest.read_bytes()
        assert tar.getmember(BASELINE[2]).mode & 0o777 == 0o750
        assert tar.getmember(BASELINE[4]).mode & 0o777 == 0o640
    assert stat.S_IMODE(output.stat().st_mode) == 0o600
    original = output.read_bytes()
    assert pack().returncode != 0
    assert output.read_bytes() == original


@pytest.mark.parametrize('bad', ['tampered', 'missing', 'symlink', 'marker', 'boot-state', 'duplicate', 'traversal'])
def test_pack_rejects_invalid_baseline(export_tree, bad):
    root, manifest, output, add, pack = export_tree
    lines = manifest.read_text().splitlines(keepends=True)
    target = root / BASELINE[2]
    if bad == 'tampered':
        target.write_text('changed\n')
    elif bad == 'missing':
        lines.pop()
    elif bad == 'symlink':
        target.unlink()
        target.symlink_to(root / BASELINE[3])
    elif bad == 'marker':
        lines.append(add('mnt/cym-tianji-drag/etc/drag.pending.motion'))
    elif bad == 'boot-state':
        lines.append(add('mnt/cym-tianji-startup/etc/cym-tianji-startup.started'))
    elif bad == 'duplicate':
        lines.append(lines[0])
    else:
        lines.append(lines[2].replace('bin/run-drag', 'bin/../bin/run-drag'))
    manifest.write_text(''.join(lines))
    assert pack().returncode != 0
    assert not output.exists()

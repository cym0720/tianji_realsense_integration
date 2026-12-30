from pathlib import Path

import pytest
import yaml

from robot_integration.parameters.camera import load_settings

ROOT = Path(__file__).resolve().parents[1]
CAMERAS = ROOT / 'configs/cameras/cameras.tianji.yaml'
BOARD = ROOT / 'configs/cameras/charuco.yaml'


def test_roles_follow_names_and_do_not_change_in_flight(tmp_path):
    data = yaml.safe_load(CAMERAS.read_text())
    path = tmp_path / 'camera.yaml'
    data['devices'].reverse()
    path.write_text(yaml.safe_dump(data))
    before = load_settings(path)
    h, left, right = before.trial_names()
    data['roles'].update(hand_left=right, hand_right=left)
    path.write_text(yaml.safe_dump(data))
    after = load_settings(path)
    assert before.trial_names() == (h, left, right)
    assert after.trial_names() == (h, right, left)
    with pytest.raises(ValueError, match='conflicts'):
        after.trial_names([h, left, right])
    del data['roles']
    path.write_text(yaml.safe_dump(data))
    legacy = load_settings(path)
    with pytest.raises(ValueError, match='roles'):
        legacy.trial_names()
    assert legacy.trial_names([h, left, right]) == (h, left, right)


@pytest.mark.parametrize('bad', ['missing', 'same', 'unknown', 'profile', 'serial'])
def test_bad_binding(tmp_path, bad):
    data = yaml.safe_load(CAMERAS.read_text())
    roles = data['roles']
    if bad == 'missing':
        del roles['hand_left']
    elif bad == 'same':
        roles['hand_left'] = roles['hand_right']
    elif bad == 'unknown':
        roles['head'] = 'not_a_device'
    elif bad == 'profile':
        data['profiles']['color']['sync'] = {'roles': roles}
    else:
        data['devices'][1]['serial'] = data['devices'][2]['serial']
    path = tmp_path / 'camera.yaml'
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError):
        load_settings(path)


def test_change_target_and_verify_dimensions(tmp_path):
    pytest.importorskip('pymupdf')
    pytest.importorskip('cv2.aruco')
    from tools.charuco_board import Target, make, check, detect
    fields = yaml.safe_load(BOARD.read_text())
    fields.update(columns=6, rows=4, square_mm=31.5, marker_mm=22.5,
                  dictionary='DICT_5X5_100', border_bits=2)
    config = tmp_path / 'alt.yaml'
    config.write_text(yaml.safe_dump(fields))
    alt = Target.load(config)
    pdf = tmp_path / 'alt.pdf'
    make(alt, pdf)
    assert len(detect(alt, check(alt, pdf))[0]) == 15
    fields.update(marker_mm=20)
    config.write_text(yaml.safe_dump(fields))
    with pytest.raises(ValueError):
        check(Target.load(config), pdf)
    fields.update(marker_mm=40)
    config.write_text(yaml.safe_dump(fields))
    with pytest.raises(ValueError):
        Target.load(config)

"""지도 관리: 장소, 이름 변경, 휴지통, 점 지우기. 다른 지도와 폴더 밖은 건드리지 않아야 한다."""
import os

import numpy as np
import pytest
from PIL import Image

from dd_ui import maps, robot_process as rp


@pytest.fixture
def root(tmp_path, monkeypatch):
    monkeypatch.setenv('DD_MAPS_DIR', str(tmp_path))
    for n in ('a1', 'b1'):
        os.makedirs(tmp_path / n)
        g = np.full((40, 60), 254, np.uint8)
        g[0, :] = 0                                   # 위쪽 벽 (y = 0.95 근처)
        g[19:21, 29:31] = 0                           # 가운데 얼룩 (0, 0)
        g[30:, :5] = 205
        Image.fromarray(g).save(tmp_path / n / 'map.pgm')
        (tmp_path / n / 'map.yaml').write_text(
            'image: map.pgm\nresolution: 0.05\norigin: [-1.5, -1.0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return tmp_path


def test_places(root):
    d = str(root / 'a1')
    maps.add_place(d, '  책상   앞 ', 1.0, 0.5, 7.0)
    assert maps.load_places(d) == [{'name': '책상 앞', 'x': 1.0, 'y': 0.5, 'yaw': pytest.approx(7.0 - 2 * np.pi, abs=1e-3)}]
    with pytest.raises(rp.UiError):
        maps.add_place(d, '책상 앞', 0, 0, 0)
    maps.add_place(d, '책상 앞', 0.2, 0, 0, overwrite=True)
    assert len(maps.load_places(d)) == 1 and maps.load_places(d)[0]['x'] == 0.2
    assert maps.load_places(str(root / 'b1')) == []
    maps.delete_place(d, '책상 앞')
    assert maps.load_places(d) == []
    with pytest.raises(rp.UiError):
        maps.add_place(d, '   ', 0, 0, 0)


def test_rename(root):
    maps.rename('a1', 'desk')
    assert (root / 'desk' / 'map.pgm').is_file() and not (root / 'a1').exists()
    maps.rename('desk', 'DESK')                       # 자기 이름의 대소문자만 바꾸기
    for bad in ('b1', 'B1', '../x', '', None, rp.SAVING):
        with pytest.raises(rp.UiError):
            maps.rename('DESK', bad)
    assert (root / 'DESK').is_dir() and (root / 'b1').is_dir()


def test_trash_restore_and_purge(root):
    maps.to_trash('a1')
    assert [m['name'] for m in rp.list_maps()] == ['b1']
    item = maps.list_trash()[0]['id']
    maps.restore(item)
    assert (root / 'a1' / 'map.pgm').is_file() and maps.list_trash() == []
    maps.to_trash('a1')
    item = maps.list_trash()[0]['id']
    for bad in ('../b1', 'b1', '', None, '..', item + '/../../b1'):
        with pytest.raises(rp.UiError):
            maps.purge(bad)
    maps.purge(item)
    assert maps.list_trash() == [] and (root / 'b1' / 'map.pgm').is_file()


def test_erase_only_inside_and_undo(root):
    d = str(root / 'a1')
    before = np.array(Image.open(root / 'a1' / 'map.pgm'))
    box = [[-0.2, -0.2], [0.2, -0.2], [0.2, 0.2], [-0.2, 0.2]]
    assert maps.erase(d, box) == 4
    g = np.array(Image.open(root / 'a1' / 'map.pgm'))
    assert (g[19:21, 29:31] == 254).all() and (g[0] == 0).all() and (g[30:, :5] == 205).all()
    with pytest.raises(rp.UiError):
        maps.erase(d, box)
    maps.undo_erase(d)
    assert (np.array(Image.open(root / 'a1' / 'map.pgm')) == before).all()
    with pytest.raises(rp.UiError):
        maps.undo_erase(d)


def test_details_survives_broken_map(root):
    (root / 'b1' / 'map.yaml').write_text('::: nope')
    got = {m['name']: m for m in maps.details()['maps']}
    assert got['a1']['size'] == [3.0, 2.0] and got['b1'].get('broken')

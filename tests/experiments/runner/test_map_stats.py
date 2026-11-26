"""Unit tests for map_stats (PGM/YAML map statistics)."""

import pytest

from autocobots_runner.map_stats import compute_stats, read_pgm


def _write_map(tmp_path, pixels, width, height, comment=True):
    header = b'P5\n' + (b'# CREATOR: test\n' if comment else b'') + \
        f'{width} {height}\n255\n'.encode()
    (tmp_path / 'map.pgm').write_bytes(header + bytes(pixels))
    (tmp_path / 'map.yaml').write_text(
        'image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [0, 0, 0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return str(tmp_path / 'map.yaml')


def test_read_pgm_with_comment(tmp_path):
    _write_map(tmp_path, [0, 254, 205, 0], 2, 2)
    w, h, maxval, px = read_pgm(str(tmp_path / 'map.pgm'))
    assert (w, h, maxval) == (2, 2, 255)
    assert list(px) == [0, 254, 205, 0]


def test_compute_stats_counts_cells(tmp_path):
    # map_saver trinary convention: 0 = occupied, 254 = free, 205 = unknown
    path = _write_map(tmp_path, [0, 0, 254, 254, 254, 205], 3, 2)
    s = compute_stats(path)
    assert s['occupied_cells'] == 2
    assert s['free_cells'] == 3
    assert s['unknown_cells'] == 1
    assert s['width_m'] == pytest.approx(0.15)
    assert s['known_area_m2'] == pytest.approx(5 * 0.05 * 0.05)


def test_rejects_ascii_pgm(tmp_path):
    (tmp_path / 'bad.pgm').write_bytes(b'P2\n1 1\n255\n0\n')
    with pytest.raises(ValueError):
        read_pgm(str(tmp_path / 'bad.pgm'))

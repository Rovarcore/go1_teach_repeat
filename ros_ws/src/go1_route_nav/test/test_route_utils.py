import math
import os
import tempfile

import numpy as np
import pytest

from go1_route_nav import route_utils as ru

SQUARE = [[0, 0], [4, 0], [4, 3], [0, 3]]


def test_resample_open_keeps_endpoints_and_step():
    pts = ru.resample_polyline([[0, 0], [1, 0], [1, 1]], 0.05, closed=False)
    assert np.allclose(pts[0], [0, 0])
    assert np.allclose(pts[-1], [1, 1])
    d = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    assert d.max() <= 0.05 + 1e-9
    assert abs(ru.polyline_length(pts) - 2.0) < 1e-6


def test_resample_closed_does_not_repeat_start():
    pts = ru.resample_polyline(SQUARE, 0.05, closed=True)
    assert not np.allclose(pts[-1], pts[0])
    assert abs(ru.polyline_length(pts, closed=True) - 14.0) < 1e-6
    assert len(pts) == 280


def test_route_closed_indices_wrap():
    r = ru.Route(SQUARE, closed=True, step=0.05)
    assert np.allclose(r.point(0), r.point(r.N))
    assert np.allclose(r.point(5), r.point(r.N + 5))


def test_closest_forward_is_monotonic_on_loop():
    """In a loop the start and end points coincide: the forward search must NOT
    jump to the end of the lap (the 'goal reached immediately' bug)."""
    r = ru.Route(SQUARE, closed=True, step=0.05)
    k, _ = r.closest_forward([0.02, 0.0], 0, window_m=1.5)
    assert k < 5
    # at the end of a lap, starting from a late index, it finds the "absolute" index of lap 2
    k, _ = r.closest_forward([0.0, 0.0], r.N - 3, window_m=1.5)
    assert k == r.N


def test_corridor_detects_obstacle_ahead_only():
    poly = ru.resample_polyline([[0, 0], [2, 0]], 0.05)
    pts = np.array([
        [1.0, 0.1],    # on the route ahead -> yes
        [1.0, 0.6],    # outside the corridor -> no
        [-0.2, 0.0],   # behind the start -> no
        [2.2, 0.0],    # past the end but within half width -> yes
        [0.05, 0.3],   # next to the nose, inside the corridor -> yes
    ])
    m = ru.corridor_mask(pts, poly, 0.35)
    assert m.tolist() == [True, False, False, True, True]


def test_corridor_follows_curve():
    poly = ru.resample_polyline([[0, 0], [1, 0], [1, 1]], 0.05)
    m = ru.corridor_mask(np.array([[1.0, 0.8], [0.5, 0.8]]), poly, 0.3)
    assert m.tolist() == [True, False]


def test_scan_and_transforms():
    pts = ru.scan_to_points([1.0, float('inf'), 2.0, 0.01], -math.pi / 2, math.pi / 2, 0.1, 10)
    assert pts.shape == (2, 2)
    assert np.allclose(pts[0], [0, -1], atol=1e-9)
    assert np.allclose(pts[1], [0, 2], atol=1e-9)
    t = ru.transform_points([[1, 0]], 1, 1, math.pi / 2)
    assert np.allclose(t, [[1, 2]])


def test_quaternion_roundtrip():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 3.1):
        q = ru.yaw_to_quaternion(yaw)
        assert abs(sum(c * c for c in q) - 1) < 1e-12
        assert abs(ru.wrap_angle(ru.quaternion_to_yaw(*q) - yaw)) < 1e-9


def test_save_and_load_roundtrip():
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'sub', 'r.yaml')
        length = ru.save_route(f, SQUARE, True, (0.0, 0.0, 0.1))
        assert abs(length - 14.0) < 1e-6
        ru.save_route(f, SQUARE, True, (0.0, 0.0, 0.1))
        assert os.path.exists(f + '.bak')
        data = ru.load_route(f)
        assert data['closed'] is True
        assert np.allclose(data['waypoints'], SQUARE)
        assert data['start_pose'] == (0.0, 0.0, 0.1)


def test_load_minimal_handwritten():
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'r.yaml')
        with open(f, 'w') as fh:
            fh.write('waypoints:\n  - [0, 0]\n  - [0, 2]\n')
        data = ru.load_route(f)
        assert data['closed'] is False
        assert abs(data['start_pose'][2] - math.pi / 2) < 1e-9


def test_load_rejects_bad_file():
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'r.yaml')
        with open(f, 'w') as fh:
            fh.write('waypoints:\n  - [0, 0]\n')
        with pytest.raises(ValueError):
            ru.load_route(f)


def test_route_clearance_finds_wall():
    grid = np.zeros((40, 40), dtype=np.int16)
    grid[:, 20] = 100                      # vertical wall at x = 1.0..1.05
    route = [[0.5, 1.0], [0.9, 1.0]]
    c = ru.route_clearance(route, grid, 0.05, (0.0, 0.0), 0.5)
    assert c[0] > 0.45 and c[1] < 0.15
    assert ru.contiguous_stretches(c < 0.3) == [(1, 1)]


def test_smoothing_keeps_open_endpoints():
    noisy = np.array([[i * 0.1, 0.02 * (-1) ** i] for i in range(30)])
    s = ru.smooth_polyline(noisy, 5)
    assert np.allclose(s[0], noisy[0]) and np.allclose(s[-1], noisy[-1])
    assert np.abs(s[5:-5, 1]).max() < 0.01


# ------------------------------------------------------------ pivot points ---

def test_resample_keeps_vertices_exactly():
    pts = ru.resample_polyline([[0, 0], [1.03, 0], [1.03, 0.77]], 0.05)
    assert any(np.allclose(p, [1.03, 0]) for p in pts)
    assert np.allclose(pts[-1], [1.03, 0.77])
    assert np.linalg.norm(np.diff(pts, axis=0), axis=1).max() <= 0.05 + 1e-9


def test_aba_open_route_becomes_loop_with_two_pivots():
    r = ru.Route([[2, 2], [8, 2], [2, 2]], closed=False, step=0.05)
    assert r.closed and r.auto_closed
    assert len(r.pivots) == 2
    pts = [r.pts[p] for p in r.pivots]
    assert any(np.allclose(p, [8, 2]) for p in pts)   # exact B
    assert any(np.allclose(p, [2, 2]) for p in pts)   # exact A


def test_square_has_four_pivots_at_corners():
    r = ru.Route(SQUARE, closed=True, step=0.05)
    corners = [tuple(np.round(r.pts[p], 3)) for p in r.pivots]
    assert sorted(corners) == sorted(tuple(map(float, c)) for c in SQUARE)


def test_gentle_curve_has_no_pivots():
    t = np.linspace(0, math.pi / 2, 40)
    arc = np.stack([2 * np.cos(t), 2 * np.sin(t)], axis=1)   # 2 m radius
    r = ru.Route(arc, closed=False, step=0.05)
    assert r.pivots == []


def test_pivot_angle_180_disables_pivots():
    r = ru.Route(SQUARE, closed=True, step=0.05, pivot_angle_deg=180)
    assert r.pivots == []


def test_next_pivot_with_laps():
    r = ru.Route([[0, 0], [3, 0], [0, 0]], closed=False, step=0.05)
    b = [p for p in r.pivots if p != 0][0]
    assert r.next_stop(0) == b
    assert r.next_stop(b) == r.N            # A on the next lap (absolute index)
    assert r.next_stop(r.N) == r.N + b


def test_closest_global_uses_heading_on_overlapping_legs():
    r = ru.Route([[0, 0], [3, 0], [0, 0]], closed=False, step=0.05)
    k_out, _ = r.closest_global([1.5, 0.0], yaw=0.0)
    k_back, _ = r.closest_global([1.5, 0.0], yaw=math.pi)
    assert abs(r.yaw(k_out)) < 0.1
    assert abs(abs(r.yaw(k_back)) - math.pi) < 0.1


def test_recorded_noisy_route_keeps_pivot_and_is_smoothed():
    rng = np.random.default_rng(0)
    out = np.stack([np.arange(0, 3.0, 0.1), np.zeros(30)], axis=1)
    back = out[::-1][1:]
    rec = np.vstack([out, back]) + rng.normal(0, 0.015, (59, 2))
    rec[29] = [2.9, 0.0]                      # tip of the U
    r = ru.Route(rec, closed=False, step=0.05, smoothing_window=5)
    assert len(r.pivots) >= 1
    tip = max(r.pivots, key=lambda p: r.pts[p][0])
    assert np.allclose(r.pts[tip], [2.9, 0.0])           # the tip is not rounded off
    assert np.abs(r.pts[:, 1]).max() < 0.03              # lateral noise reduced


def test_closest_global_heading_prefers_nearest_among_matching():
    r = ru.Route([[0, 0], [3, 0], [0, 0]], closed=False, step=0.05)
    k, d = r.closest_global([0.06, 0.0], yaw=math.pi)   # at A, facing -x
    assert d < 0.03 and abs(abs(r.yaw(k)) - math.pi) < 0.1


def test_box_mask_per_side():
    pts = np.array([[0.5, 0.0], [0.6, 0.0], [-0.6, 0.0], [-0.7, 0.0],
                    [0.0, 0.4], [0.0, 0.5], [0.0, -0.2], [0.0, -0.3]])
    m = ru.box_mask(pts, -0.65, 0.55, -0.25, 0.45)
    assert m.tolist() == [True, False, True, False, True, False, True, False]


# --------------------------------------------------------- teach & repeat ---

def _station_samples(segments, rate=10.0, noise=0.0, seed=0):
    """segments: list of (duration, yaw_rate). Returns times, unwrapped yaws."""
    rng = np.random.default_rng(seed)
    t, y = [0.0], [0.0]
    for dur, w in segments:
        for _ in range(int(round(dur * rate))):
            t.append(t[-1] + 1.0 / rate)
            y.append(y[-1] + w / rate)
    y = np.asarray(y) + rng.normal(0, noise, len(y))
    return np.asarray(t), y


def test_segment_station_wait_turn_wait():
    t, y = _station_samples([(2.0, 0.0), (3.0, math.pi / 6), (1.0, 0.0)])
    acts = ru.segment_station(t, y)
    assert [a[0] for a in acts] == ['wait', 'turn', 'wait']
    assert abs(acts[0][1] - 2.0) < 0.3
    assert abs(acts[1][1] - math.pi / 2) < math.radians(4)
    assert abs(acts[1][2] - 3.0) < 0.4
    assert abs(sum(a[-1] for a in acts) - 6.0) < 1e-6      # total time preserved


def test_segment_station_right_turn_with_noise_and_tiny_wobble():
    t, y = _station_samples([(1.5, 0.0), (4.0, -0.6), (0.2, 0.0), (2.0, 0.0)],
                            noise=0.003)
    acts = ru.segment_station(t, y)
    turns = [a for a in acts if a[0] == 'turn']
    assert len(turns) == 1
    assert abs(turns[0][1] + 2.4) < math.radians(5)


def test_segment_station_pure_wait():
    t, y = _station_samples([(3.0, 0.0)], noise=0.002)
    acts = ru.segment_station(t, y)
    assert len(acts) == 1 and acts[0][0] == 'wait' and abs(acts[0][1] - 3.0) < 1e-6


def test_strip_and_merge():
    acts = [('wait', 1.0), ('wait', 2.0), ('turn', 0.5, 1.0), ('turn', 0.3, 1.0), ('wait', 1.0)]
    m = ru.merge_actions(acts)
    assert m == [('wait', 3.0), ('turn', 0.8, 2.0), ('wait', 1.0)]
    assert ru.strip_waits(m, leading=True, trailing=True) == [('turn', 0.8, 2.0)]


def test_save_load_roundtrip_with_timing():
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'r.yaml')
        pts = [[0, 0], [1, 0], [2, 0], [2, 1]]
        ru.save_route(f, pts, False, (0.0, 0.0, 0.0), speeds=[0.0, 0.2, 0.0, 0.15],
                      stations=[(2, [('wait', 2.5), ('turn', math.pi / 2, 3.0)])],
                      start_actions=[('turn', -0.5, 1.0)])
        data = ru.load_route(f)
        assert np.allclose(data['speeds'], [0.0, 0.2, 0.0, 0.15])
        (idx, acts), = data['stations']
        assert idx == 2 and acts[0] == ('wait', 2.5)
        assert acts[1][0] == 'turn' and abs(acts[1][1] - math.pi / 2) < 1e-3
        assert abs(data['start_actions'][0][1] + 0.5) < 1e-3


def test_load_handwritten_partial_speeds_and_station_by_position():
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'r.yaml')
        with open(f, 'w') as fh:
            fh.write('waypoints:\n  - [0, 0, 0.1]\n  - [2, 0]\n  - [4, 0, 0.3]\n'
                     'stations:\n  - at: [2.1, 0.05]\n    actions:\n'
                     '      - {wait: 4}\n      - {turn_deg: 360}\n')
        data = ru.load_route(f)
        assert np.isnan(data['speeds'][1])
        assert data['stations'][0][0] == 1
        assert data['stations'][0][1][1] == ('turn', 2 * math.pi, 0.0)
        r = ru.Route(data['waypoints'], False, 0.05, speeds=data['speeds'],
                     stations=data['stations'])
        k = next(iter(r.stations))
        assert np.allclose(r.pts[k], [2, 0])
        assert abs(r.speeds[k] - 0.2) < 1e-6           # interpolated
        assert r.speed_ahead(0, 0.2) == pytest.approx(0.1)
        assert r.next_stop(0) == k


def test_load_rejects_bad_station():
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, 'r.yaml')
        with open(f, 'w') as fh:
            fh.write('waypoints:\n  - [0, 0]\n  - [1, 0]\nstations:\n  - waypoint: 7\n'
                     '    actions: [{wait: 1}]\n')
        with pytest.raises(ValueError):
            ru.load_route(f)


def test_station_replaces_nearby_pivot_on_aba():
    out = [[x, 0.0] for x in np.arange(0, 3.01, 0.1)]
    back = out[::-1][1:]
    wp = out + back
    tip = len(out) - 1
    r = ru.Route(wp, False, 0.05, smoothing_window=5,
                 stations=[(tip, [('wait', 1.0), ('turn', math.pi, 4.0)])])
    assert r.closed                                   # A-B-A -> loop
    k = next(iter(r.stations))
    assert np.allclose(r.pts[k], [3.0, 0.0])
    # no pivot left near B: the station does the turn
    assert all(abs(r.pts[p][0] - 3.0) > 0.25 for p in r.pivots)
    assert k in r.stop_points


def test_closed_route_station_on_start_point():
    end = [('turn', 0.4, 1.0)]
    start = [('turn', -0.2, 1.0)]
    r = ru.Route(SQUARE, True, 0.05, stations=[(0, end)], start_actions=start)
    assert r.station_at(r.N) == end                    # every arrival on the start point
    assert r.start_actions == start                    # only at the start of the demo
    assert r.next_stop(r.N - 1) == r.N


def test_speed_profile_on_loop_is_periodic():
    r = ru.Route(SQUARE, True, 0.05, speeds=[0.1, 0.2, 0.3, 0.2])
    assert r.speeds[0] == pytest.approx(0.1)
    # last stretch (from [0,3] back to [0,0]) goes from 0.2 back to 0.1
    assert 0.1 < r.speeds[-1] < 0.2


def test_segment_station_left_then_right_without_pause():
    # +30 deg left, then straight away 120 deg right (with a smooth reversal)
    t, y = _station_samples([(1.0, 0.0), (1.047, 0.5), (0.2, 0.0), (4.19, -0.5), (1.0, 0.0)])
    acts = ru.segment_station(t, y)
    turns = [a for a in acts if a[0] == 'turn']
    assert len(turns) == 2
    assert abs(turns[0][1] - math.radians(30)) < math.radians(4)
    assert abs(turns[1][1] + math.radians(120)) < math.radians(4)

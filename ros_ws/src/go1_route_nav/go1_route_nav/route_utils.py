"""Route geometry and I/O.

This module does NOT depend on ROS: it only uses numpy/yaml, so it can be
tested on its own (see test/test_route_utils.py).

Conventions:
- A route is a 2D polyline in the "map" frame (list of [x, y] points).
- A "closed" route is a loop: after the last point it goes back to the first.
- The Route class resamples the polyline with a fixed step (e.g. 5 cm) and works
  with "absolute" indices: on a closed route the index can exceed N (following
  laps), and the matching point is pts[k % N].
"""

import datetime
import math
import os
import shutil

import numpy as np
import yaml


# --------------------------------------------------------------------------- #
#  I/O                                                                         #
# --------------------------------------------------------------------------- #

def load_route(path):
    """Read a route YAML file and return a normalized dictionary.

    Minimal accepted format (e.g. written by hand):

        closed: true
        waypoints:
          - [0.0, 0.0]
          - [2.0, 0.0]
          - [2.0, 1.5]

    Optional fields:
      - frame_id (default 'map'), start_pose {x, y, yaw};
      - a third value on a waypoint, [x, y, speed]: walking speed [m/s] at that
        point. Points without it take the speed interpolated from their
        neighbours. No speed anywhere = the controller's default speed;
      - stations: places where the dog stops, waits and/or turns in place:

            stations:
              - waypoint: 12          # index in the waypoints list (from 0)
                actions:
                  - {wait: 3.0}                     # stand still 3 s
                  - {turn_deg: 90, duration: 4.0}   # turn 90 deg left (+) in 4 s
                  - {wait: 1.5}

        Instead of `waypoint` you can write `at: [x, y]` (nearest waypoint).
      - start_actions: actions done once at the start of the demo, before
        walking (e.g. an initial turn in place); same format as above.
        Only when the dog starts from the start of the route.
    """
    with open(path, 'r') as f:
        data = yaml.safe_load(f) or {}

    raw = data.get('waypoints')
    if raw is None:
        raise ValueError(f"The file {path} has no 'waypoints' key")
    pts = np.asarray([[float(p[0]), float(p[1])] for p in raw], dtype=float)
    if pts.ndim != 2 or len(pts) < 2:
        raise ValueError(f'The route {path} must have at least 2 waypoints')
    speeds = np.asarray([float(p[2]) if len(p) > 2 and p[2] is not None else np.nan
                         for p in raw], dtype=float)
    if np.isnan(speeds).all():
        speeds = None
    elif np.nanmin(speeds) < 0.0:
        raise ValueError(f'The route {path} contains negative speeds')

    closed = parse_bool(data.get('closed', False))

    start = data.get('start_pose')
    if start is not None:
        start = (float(start['x']), float(start['y']), float(start.get('yaw', 0.0)))
    else:
        d = pts[1] - pts[0]
        start = (float(pts[0, 0]), float(pts[0, 1]), math.atan2(d[1], d[0]))

    stations = []
    for i, st in enumerate(data.get('stations') or []):
        where = f'{path}, station {i}'
        if 'waypoint' in st:
            idx = int(st['waypoint'])
            if not 0 <= idx < len(pts):
                raise ValueError(f'{where}: waypoint {idx} outside the route (0..{len(pts) - 1})')
        elif 'at' in st:
            idx = int(np.argmin(np.linalg.norm(pts - np.asarray(st['at'], dtype=float), axis=1)))
        else:
            raise ValueError(f"{where}: 'waypoint' or 'at' is required")
        actions = parse_actions(st.get('actions') or [], where)
        if actions:
            stations.append((idx, actions))

    start_actions = parse_actions(data.get('start_actions') or [], f'{path}, start_actions')

    return {
        'frame_id': str(data.get('frame_id', 'map')),
        'closed': bool(closed),
        'waypoints': pts,
        'speeds': speeds,
        'stations': stations,
        'start_actions': start_actions,
        'start_pose': start,
    }


def parse_bool(value, default=False):
    """Booleans written by hand in YAML or as ROS parameters: True/False or a
    string such as 'true', 'yes', '1', 'si' / 'false', 'no', '0'.
    Any other string gives `default`."""
    if isinstance(value, str):
        v = value.strip().lower()
        if v in ('true', 'yes', '1', 'si'):
            return True
        if v in ('false', 'no', '0'):
            return False
        return default
    return bool(value)


def describe_actions(actions):
    """Human-readable summary of a list of station actions (for the logs)."""
    out = []
    for a in actions:
        if a[0] == 'wait':
            out.append(f'wait {a[1]:.1f} s')
        else:
            out.append(f'rotation {math.degrees(a[1]):+.0f} deg in {a[2]:.1f} s')
    return ', '.join(out) if out else '-'


def parse_actions(raw, where='route'):
    """YAML station actions -> list of ('wait', seconds) / ('turn', radians, seconds)."""
    out = []
    for a in raw:
        if not isinstance(a, dict):
            raise ValueError(f'{where}: invalid action {a!r}')
        if 'wait' in a:
            d = float(a['wait'])
            if d < 0:
                raise ValueError(f'{where}: negative wait')
            out.append(('wait', d))
        elif 'turn_deg' in a:
            out.append(('turn', math.radians(float(a['turn_deg'])),
                        max(float(a.get('duration', 0.0)), 0.0)))
        else:
            raise ValueError(f"{where}: unknown action {a!r} (use wait or turn_deg)")
    return out


def actions_to_yaml(actions):
    out = []
    for a in actions:
        if a[0] == 'wait':
            out.append({'wait': round(float(a[1]), 2)})
        else:
            out.append({'turn_deg': round(math.degrees(a[1]), 1),
                        'duration': round(float(a[2]), 2)})
    return out


def save_route(path, waypoints, closed, start_pose, frame_id='map', source='tf',
               speeds=None, stations=None, start_actions=None):
    """Write the route as human-readable, hand-editable YAML.

    speeds: optional speed [m/s] per waypoint (written as [x, y, v]).
    stations: optional list of (waypoint_index, actions).
    If the file already exists, a <file>.bak copy is made before overwriting it.
    Returns the route length in meters.
    """
    pts = np.asarray(waypoints, dtype=float)
    length = polyline_length(pts, closed)

    folder = os.path.dirname(os.path.abspath(path))
    os.makedirs(folder, exist_ok=True)
    if os.path.exists(path):
        shutil.copyfile(path, path + '.bak')

    header = (
        '# Route for go1_route_nav\n'
        '# - waypoints: [x, y] points in meters, in the map frame;\n'
        '#   [x, y, v] = also the walking speed v [m/s] at that point\n'
        '#   (always capped by max_linear_speed in route_follower.yaml)\n'
        '# - closed: true = loop (after the last point it goes back to the first)\n'
        '# - start_pose: where to place the dog at the start of the demo\n'
        '#   (used to initialize the AMCL localization automatically)\n'
        '# - stations: where the dog stops: wait [s], turn_deg in place\n'
        '#   (+ = left, - = right) taking `duration` seconds\n'
        '# - start_actions: the same, done once before walking off\n'
        '# You can edit this file by hand: route_follower interpolates\n'
        '# the points, so a few waypoints are enough.\n'
    )
    if speeds is not None:
        wps = [[round(float(x), 3), round(float(y), 3)] + ([] if v != v else [round(float(v), 3)])
               for (x, y), v in zip(pts, speeds)]
    else:
        wps = [[round(float(x), 3), round(float(y), 3)] for x, y in pts]
    body = {
        'frame_id': frame_id,
        'closed': bool(closed),
        'source': source,
        'created': datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
        'length_m': round(float(length), 2),
        'start_pose': {
            'x': round(float(start_pose[0]), 3),
            'y': round(float(start_pose[1]), 3),
            'yaw': round(float(start_pose[2]), 3),
        },
    }
    if start_actions:
        body['start_actions'] = actions_to_yaml(start_actions)
    if stations:
        body['stations'] = [
            {'waypoint': int(i),
             'at': [round(float(pts[i][0]), 3), round(float(pts[i][1]), 3)],
             'actions': actions_to_yaml(acts)}
            for i, acts in stations]
    body['waypoints'] = wps
    with open(path, 'w') as f:
        f.write(header)
        yaml.safe_dump(body, f, default_flow_style=None, sort_keys=False)
    return length


# --------------------------------------------------------------------------- #
#  Basic geometry                                                              #
# --------------------------------------------------------------------------- #

def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_to_quaternion(yaw):
    """Return (x, y, z, w) for a rotation about Z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def quaternion_to_yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def polyline_length(pts, closed=False):
    pts = np.asarray(pts, dtype=float)
    if len(pts) < 2:
        return 0.0
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()
    if closed:
        seg += np.linalg.norm(pts[0] - pts[-1])
    return float(seg)


def remove_duplicates(pts, min_dist=1e-3, return_map=False):
    """Remove consecutive (nearly) coincident points.

    With return_map=True also return, for every input point, the index of the
    output point that replaces it."""
    pts = np.asarray(pts, dtype=float)
    keep = [pts[0]]
    idx = [0]
    for p in pts[1:]:
        if np.linalg.norm(p - keep[-1]) > min_dist:
            keep.append(p)
        idx.append(len(keep) - 1)
    if return_map:
        return np.asarray(keep), np.asarray(idx, dtype=int)
    return np.asarray(keep)


def smooth_polyline(pts, window, closed=False, fixed=()):
    """Moving average on the points (removes the dog's sway recorded while
    driving it).

    - Open routes: the end points do not move.
    - Points listed in `fixed` (e.g. pivot points) do not move and the window
      never crosses them, so intended corners are not rounded off.
    """
    pts = np.asarray(pts, dtype=float)
    n = len(pts)
    if window is None or window < 3 or n < 3:
        return pts.copy()
    half = window // 2
    fixed = sorted(set(int(f) for f in fixed))
    out = pts.copy()
    for i in range(n):
        if i in fixed:
            continue
        h = half
        if not closed:
            h = min(h, i, n - 1 - i)
        for f in fixed:  # the window must not cross a fixed point
            d = abs(i - f)
            if closed:
                d = min(d, n - d)
            h = min(h, d)
        if h < 1:
            continue
        idx = [(i + j) % n for j in range(-h, h + 1)]
        out[i] = pts[idx].mean(axis=0)
    return out


def resample_polyline(pts, step, closed=False, return_vertex_index=False):
    """Resample the polyline with points at most `step` meters apart,
    KEEPING the original vertices exactly (corners and pivot points stay
    where you put them).

    Open route: the last point is included.
    Closed route: the closing segment is included too, but the first point is
    NOT repeated at the end (the loop is implicit).

    With return_vertex_index=True also return, for every input point, the
    index of the output point that coincides with it.
    """
    pts, vmap = remove_duplicates(pts, return_map=True)
    n_in = len(pts)
    if closed and len(pts) > 1 and np.linalg.norm(pts[0] - pts[-1]) < 1e-3:
        pts = pts[:-1]
    if len(pts) < 2:
        out = pts[:1].copy()
        return (out, np.zeros(len(vmap), dtype=int)) if return_vertex_index else out
    m = len(pts)
    if closed:
        pts = np.vstack([pts, pts[:1]])
    out = []
    starts = []
    count = 0
    for a, b in zip(pts[:-1], pts[1:]):
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / step - 1e-9)))
        t = np.arange(n)[:, None] / n
        out.append(a + (b - a) * t)
        starts.append(count)
        count += n
    if not closed:
        out.append(pts[-1:])
        starts.append(count)
    out = np.vstack(out)
    if not return_vertex_index:
        return out
    # dedup vertex j -> output index (a trimmed closing point maps to 0)
    vert = np.array([starts[j] if j < m else 0 for j in range(n_in)], dtype=int)
    return out, vert[vmap]


def detect_pivots(pts, closed=False, min_angle_deg=80.0, arm=0.25):
    """Indices of SHARP TURN points (U-turns, sharp corners).

    For each point, compare the direction of the previous `arm` meters with the
    direction of the next `arm` meters; if it changes by at least `min_angle_deg`
    the point is a candidate. Among consecutive candidates, the one furthest
    along the incoming direction is kept (the tip of a U, the corner vertex).
    Gentle curves are ignored.
    """
    pts = np.asarray(pts, dtype=float)
    n = len(pts)
    if n < 3:
        return []
    seg = np.linalg.norm(np.diff(np.vstack([pts, pts[:1]]) if closed else pts, axis=0), axis=1)
    mean_step = max(float(seg.mean()), 1e-6)
    m = max(1, int(round(arm / mean_step)))
    min_angle = math.radians(min_angle_deg)
    ang = np.zeros(n)
    for i in range(n):
        if closed:
            pb, pf = pts[(i - m) % n], pts[(i + m) % n]
        else:
            if i - m < 0 or i + m > n - 1:
                continue
            pb, pf = pts[i - m], pts[i + m]
        v1 = pts[i] - pb
        v2 = pf - pts[i]
        n1, n2 = np.linalg.norm(v1), np.linalg.norm(v2)
        if n1 < 0.5 * arm or n2 < 0.5 * arm:
            continue
        c = float(np.clip(v1 @ v2 / (n1 * n2), -1.0, 1.0))
        ang[i] = math.acos(c)
    cand = ang >= min_angle
    if not cand.any():
        return []
    # groups of consecutive candidates (also across the loop closure)
    groups = [list(range(a, b + 1)) for a, b in contiguous_stretches(cand)]
    if closed and len(groups) > 1 and cand[0] and cand[-1]:
        groups[0] = groups[-1] + groups[0]
        groups.pop()
    pivots = []
    for g in groups:
        # pivot point = the one furthest along the incoming direction
        # (the actual tip of a U, the corner vertex); on ties, the first one
        i0 = g[0]
        if closed:
            back = pts[(i0 - m) % n]
        else:
            back = pts[max(i0 - m, 0)]
        d_in = pts[i0] - back
        d_in = d_in / max(np.linalg.norm(d_in), 1e-9)
        proj = [float(pts[i % n] @ d_in) for i in g]
        best = max(proj)
        pivots.append(next(i % n for i, pr in zip(g, proj) if pr >= best - 0.005))
    return sorted(set(pivots))


def path_headings(pts, closed=False):
    """Heading (yaw) of each point = direction towards the next point."""
    pts = np.asarray(pts, dtype=float)
    n = len(pts)
    if n < 2:
        return np.zeros(n)
    nxt = np.roll(pts, -1, axis=0)
    d = nxt - pts
    if not closed:
        d[-1] = pts[-1] - pts[-2]
    return np.arctan2(d[:, 1], d[:, 0])


# --------------------------------------------------------------------------- #
#  Resampled route                                                             #
# --------------------------------------------------------------------------- #

class Route:
    """Dense route with a fixed step and absolute indices (see the module
    docstring).

    Optional "teach & repeat" data:
      speeds   - speed [m/s] per waypoint (NaN = unknown, interpolated);
      stations - list of (waypoint_index, actions): the dog stops exactly
                 there and replays the actions (waits, in-place turns).
    """

    def __init__(self, waypoints, closed=False, step=0.05, smoothing_window=0,
                 pivot_angle_deg=80.0, speeds=None, stations=None,
                 station_pivot_radius=0.3, start_actions=None):
        raw = np.asarray(waypoints, dtype=float)
        wp, wmap = remove_duplicates(raw, return_map=True)
        # An open route that ends where it starts (e.g. A-B-A) is a loop
        self.auto_closed = False
        if not closed and len(wp) > 2 and np.linalg.norm(wp[0] - wp[-1]) < 0.05:
            closed = True
            self.auto_closed = True
        self.closed = bool(closed)
        pts, vidx = resample_polyline(wp, float(step), self.closed, return_vertex_index=True)
        if len(pts) < 2:
            raise ValueError('Route too short')
        n = len(pts)
        vidx = vidx[wmap]                         # original waypoint -> resampled index
        if self.closed:                           # a closing point that ends on the start = 0
            near0 = np.linalg.norm(pts[vidx] - pts[0], axis=1) < 0.06
            vidx = np.where(near0, 0, vidx)
        self.waypoint_index = vidx

        # Stations (stop + actions), merged when they fall on the same point
        self.stations = {}
        for wi, acts in (stations or []):
            k = int(vidx[int(wi)])
            self.stations.setdefault(k, []).extend(list(acts))
        # actions done once at the start of the demo, before walking off
        self.start_actions = list(start_actions or [])

        # Sharp turn points: the dog reaches them, turns in place and goes on.
        # A station nearby takes their place (it replays the recorded turn).
        pivots = detect_pivots(pts, self.closed, pivot_angle_deg) \
            if pivot_angle_deg and pivot_angle_deg < 180.0 else []
        if self.stations:
            seg_step = polyline_length(pts, self.closed) / max(n if self.closed else n - 1, 1)
            r = max(1, int(round(station_pivot_radius / max(seg_step, 1e-9))))

            def near_station(p):
                for q in self.stations:
                    d = abs(p - q)
                    if self.closed:
                        d = min(d, n - d)
                    if d <= r:
                        return True
                return False
            pivots = [p for p in pivots if not near_station(p)]
        self.pivots = pivots

        # Smoothing only for recorded routes (dense points): a hand-written
        # route with few points must be followed exactly as written.
        raw_seg = np.linalg.norm(np.diff(wp, axis=0), axis=1)
        recorded = len(wp) > 10 and float(np.median(raw_seg)) < 0.3
        if smoothing_window and smoothing_window >= 3 and recorded:
            # the window is expressed in recorded points (~10 cm apart)
            w = int(round(smoothing_window * float(np.median(raw_seg)) / step))
            w = w + 1 if w % 2 == 0 else w
            fixed = set(self.pivots) | set(self.stations)
            pts = smooth_polyline(pts, w, self.closed, fixed=fixed)

        self.pts = pts
        self.N = n
        self.yaws = path_headings(self.pts, self.closed)
        self.lap_length = polyline_length(self.pts, self.closed)
        n_seg = self.N if self.closed else self.N - 1
        self.step = self.lap_length / max(n_seg, 1)   # actual mean step
        self.stop_points = sorted(set(self.pivots) | set(self.stations))

        # Speed profile on the resampled points (interpolated along the route)
        self.speeds = None
        if speeds is not None:
            v = np.asarray(speeds, dtype=float)
            if len(v) != len(raw):
                raise ValueError('speeds must have one value per waypoint')
            s_pts = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
            ok = ~np.isnan(v)
            if ok.any():
                sk = s_pts[vidx[ok]]
                vk = v[ok]
                order = np.argsort(sk, kind='stable')
                sk, vk = sk[order], vk[order]
                if self.closed:   # periodic interpolation across the loop closure
                    L = self.lap_length
                    sk = np.concatenate([sk - L, sk, sk + L])
                    vk = np.concatenate([vk, vk, vk])
                self.speeds = np.interp(s_pts, sk, vk)

    # -- stop points (pivots and stations) -----------------------------------
    def next_stop(self, k):
        """First stop point (pivot or station) with an ABSOLUTE index strictly
        > k (None if there is none)."""
        if not self.stop_points:
            return None
        k = int(k)
        if self.closed:
            base = (k // self.N) * self.N
            for lap in (base, base + self.N):
                for p in self.stop_points:
                    if lap + p > k:
                        return lap + p
            return None
        for p in self.stop_points:
            if p > k:
                return p
        return None

    def station_at(self, k):
        """Actions of the station at absolute index k (None if there is none)."""
        return self.stations.get(self.wrap(k))

    def speed_ahead(self, k, dist):
        """Lowest recorded speed between absolute index k and `dist` meters
        ahead (None if the route has no speed profile)."""
        if self.speeds is None:
            return None
        ks = self.indices(int(k), int(k) + self.points_for_distance(dist))
        return float(self.speeds[ks].min())

    # -- indices -------------------------------------------------------------
    def indices(self, k0, k1):
        """Array indices (0..N-1) of the absolute indices k0..k1 inclusive:
        modulo N on a loop, clamped to the ends on an open route."""
        ks = np.arange(int(k0), int(k1) + 1)
        return ks % self.N if self.closed else np.clip(ks, 0, self.N - 1)

    def wrap(self, k):
        return int(self.indices(k, k)[0])

    def point(self, k):
        return self.pts[self.wrap(k)]

    def yaw(self, k):
        return float(self.yaws[self.wrap(k)])

    def points_between(self, k0, k1):
        """Points from absolute index k0 to k1, inclusive."""
        ks = self.indices(k0, k1)
        return self.pts[ks], ks

    def points_for_distance(self, dist):
        return max(1, int(round(dist / self.step)))

    # -- closest point search ------------------------------------------------
    def closest_global(self, xy, yaw=None, tol=0.15):
        """Index (0..N-1) of the route point closest to xy, and its distance.

        If `yaw` is given, among points that are almost equally close (within
        `tol`) it picks the one whose heading is closest to the dog's: needed
        where the route passes twice through the same place (e.g. A-B-A).
        """
        d = np.linalg.norm(self.pts - np.asarray(xy, dtype=float), axis=1)
        k = int(np.argmin(d))
        if yaw is not None:
            cand = np.nonzero(d <= d[k] + tol)[0]
            diff = np.abs(wrap_angle(self.yaws[cand] - yaw))
            good = cand[diff <= diff.min() + 0.1]          # right heading...
            k = int(good[int(np.argmin(d[good]))])         # ...and the closest among those
        return k, float(d[k])

    def closest_forward(self, xy, k_from, window_m, k_max=None):
        """Monotonic progress: search for the closest point only forward
        (from k_from to k_from + window_m). Prevents the dog from being
        'snapped' to a distant part of a loop that passes nearby."""
        k_from = int(k_from)
        k_to = k_from + self.points_for_distance(window_m)
        if k_max is not None:
            k_to = min(k_to, int(k_max))
        if k_to <= k_from:
            p = self.point(k_from)
            return k_from, float(np.linalg.norm(p - np.asarray(xy)))
        pts, _ = self.points_between(k_from, k_to)
        d = np.linalg.norm(pts - np.asarray(xy, dtype=float), axis=1)
        i = int(np.argmin(d))
        return k_from + i, float(d[i])


# --------------------------------------------------------------------------- #
#  Stations (teach & repeat): from the recorded yaw to actions                 #
# --------------------------------------------------------------------------- #

def merge_actions(actions):
    """Join consecutive waits, and consecutive turns in the same direction."""
    out = []
    for a in actions:
        if out and a[0] == 'wait' and out[-1][0] == 'wait':
            out[-1] = ('wait', out[-1][1] + a[1])
        elif out and a[0] == 'turn' and out[-1][0] == 'turn' and a[1] * out[-1][1] > 0:
            out[-1] = ('turn', out[-1][1] + a[1], out[-1][2] + a[2])
        else:
            out.append(a)
    return out


def segment_station(times, yaws, turn_rate=0.10, min_turn=math.radians(5.0),
                    min_run=0.4, half_window=0.25):
    """Split what the dog did while standing on one spot into actions.

    times: dog timestamps [s]; yaws: UNWRAPPED yaw [rad] at those times.
    Returns a list of ('wait', seconds) / ('turn', radians, seconds).
    A sample counts as "turning" when the yaw rate (measured over +-half_window)
    exceeds turn_rate; runs shorter than min_run are absorbed by their
    neighbours, turns smaller than min_turn count as waiting.
    """
    t = np.asarray(times, dtype=float)
    y = np.asarray(yaws, dtype=float)
    n = len(t)
    if n < 2:
        return []
    rate = np.zeros(n)
    for i in range(n):
        j0 = int(np.searchsorted(t, t[i] - half_window, 'left'))
        j1 = int(np.searchsorted(t, t[i] + half_window, 'right')) - 1
        if t[j1] - t[j0] > 1e-6:
            rate[i] = (y[j1] - y[j0]) / (t[j1] - t[j0])
    # -1 = turning right, 0 = still, +1 = turning left: a left turn followed
    # straight away by a right turn stays two separate turns
    label = np.where(np.abs(rate) > turn_rate, np.sign(rate), 0.0).astype(int)

    def runs_of(lab):
        r = []
        start = 0
        for i in range(1, n + 1):
            if i == n or lab[i] != lab[start]:
                r.append([start, i - 1, int(lab[start])])
                start = i
        return r

    # absorb runs that are too short (the shortest first) into the longer
    # neighbour (e.g. the instant the yaw rate crosses zero between two turns)
    while True:
        runs = runs_of(label)
        if len(runs) < 2:
            break
        dur = [t[min(b + 1, n - 1)] - t[a] for a, b, _ in runs]
        i = int(np.argmin(dur))
        if dur[i] >= min_run:
            break
        a, b, _ = runs[i]
        if i == 0:
            nb = runs[1][2]
        elif i == len(runs) - 1:
            nb = runs[-2][2]
        else:
            nb = runs[i - 1][2] if dur[i - 1] >= dur[i + 1] else runs[i + 1][2]
        label[a:b + 1] = nb
    actions = []
    runs = runs_of(label)
    for idx, (a, b, turning) in enumerate(runs):
        e = runs[idx + 1][0] if idx + 1 < len(runs) else b   # runs touch each other
        d = float(t[e] - t[a])
        ang = float(y[e] - y[a])
        if turning != 0 and abs(ang) >= min_turn:
            actions.append(('turn', ang, d))
        else:
            actions.append(('wait', d))
    return merge_actions(actions)


def strip_waits(actions, leading=False, trailing=False):
    """Remove the waits at the start and/or at the end of an action list."""
    acts = list(actions)
    while leading and acts and acts[0][0] == 'wait':
        acts.pop(0)
    while trailing and acts and acts[-1][0] == 'wait':
        acts.pop()
    return acts


# --------------------------------------------------------------------------- #
#  Safety corridor                                                             #
# --------------------------------------------------------------------------- #

def corridor_mask(points, polyline, half_width):
    """True for every point (M,2) that falls inside the corridor of width
    2*half_width around the polyline (K,2).

    Anything BEHIND the start of the corridor (the half plane beyond the normal
    to the first segment) is ignored, so that things behind the dog do not
    trigger the corridor check (the radial safety zone handles those).
    """
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    poly = np.asarray(polyline, dtype=float).reshape(-1, 2)
    if len(points) == 0 or len(poly) == 0:
        return np.zeros(len(points), dtype=bool)
    if len(poly) == 1:
        return np.linalg.norm(points - poly[0], axis=1) < half_width

    a = poly[:-1]
    b = poly[1:]
    ab = b - a
    l2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    ap = points[:, None, :] - a[None, :, :]
    t = np.clip((ap * ab[None, :, :]).sum(axis=2) / l2[None, :], 0.0, 1.0)
    proj = a[None, :, :] + t[:, :, None] * ab[None, :, :]
    dist = np.linalg.norm(points[:, None, :] - proj, axis=2).min(axis=1)
    inside = dist < half_width

    # half plane behind the start of the corridor
    d0 = ab[0] / math.sqrt(l2[0])
    ahead = ((points - poly[0]) @ d0) >= 0.0
    return inside & ahead


def box_mask(points, x_min, x_max, y_min, y_max):
    """True for every point (M,2) inside the axis-aligned box [x_min, x_max] x
    [y_min, y_max]. Points must be in the robot frame (x forward, y left)."""
    p = np.asarray(points, dtype=float).reshape(-1, 2)
    return (p[:, 0] >= x_min) & (p[:, 0] <= x_max) & (p[:, 1] >= y_min) & (p[:, 1] <= y_max)


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max):
    """Convert a LaserScan into points (M,2) in the sensor frame."""
    r = np.asarray(ranges, dtype=float)
    ang = angle_min + angle_increment * np.arange(len(r))
    valid = np.isfinite(r) & (r > max(range_min, 0.0)) & (r < range_max)
    r = r[valid]
    ang = ang[valid]
    return np.stack([r * np.cos(ang), r * np.sin(ang)], axis=1)


def transform_points(points, x, y, yaw):
    """Apply a 2D transform (x, y, yaw) to the points (M,2)."""
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s], [s, c]])
    return np.asarray(points, dtype=float) @ rot.T + np.array([x, y])


# --------------------------------------------------------------------------- #
#  Route check against the map                                                #
# --------------------------------------------------------------------------- #

def route_clearance(route_pts, grid, resolution, origin_xy, radius, occupied_thresh=65):
    """For every route point, return the distance to the closest static
    obstacle in the map (searching within `radius`; beyond that, inf).

    grid: (H, W) array with nav_msgs/OccupancyGrid values (row = y).
    """
    pts = np.asarray(route_pts, dtype=float)
    h, w = grid.shape
    occ = grid >= occupied_thresh
    r_cells = int(math.ceil(radius / resolution))
    out = np.full(len(pts), np.inf)
    for i, (px, py) in enumerate(pts):
        cx = int((px - origin_xy[0]) / resolution)
        cy = int((py - origin_xy[1]) / resolution)
        x0, x1 = max(cx - r_cells, 0), min(cx + r_cells + 1, w)
        y0, y1 = max(cy - r_cells, 0), min(cy + r_cells + 1, h)
        if x0 >= x1 or y0 >= y1:
            continue
        sub = occ[y0:y1, x0:x1]
        if not sub.any():
            continue
        ys, xs = np.nonzero(sub)
        wx = origin_xy[0] + (xs + x0 + 0.5) * resolution
        wy = origin_xy[1] + (ys + y0 + 0.5) * resolution
        d = np.hypot(wx - px, wy - py).min()
        if d <= radius:
            out[i] = d
    return out


def contiguous_stretches(mask):
    """Return the (start, end) pairs of consecutive True runs."""
    out = []
    start = None
    for i, v in enumerate(mask):
        if v and start is None:
            start = i
        elif not v and start is not None:
            out.append((start, i - 1))
            start = None
    if start is not None:
        out.append((start, len(mask) - 1))
    return out

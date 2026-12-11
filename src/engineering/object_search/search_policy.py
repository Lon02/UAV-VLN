"""Ordinary geometric-frontier exploration, independent of detections.

Distance + frontier size follows explore_lite. The live planner admits goals
and owns trajectories/checked stopping. No predicted view or semantic utility.
"""
from collections import deque
import math
from pathlib import Path
import numpy as np
from scipy.ndimage import distance_transform_edt
from .visibility import VisibilityMap, project_config
from .frontiers import FrontierRegions, MeasuredRoutes


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class ViewMemory:
    """Measured exploration memory; name retained for offline readers."""
    accepts_far_goals = True
    strategy = 'geometric_frontier'

    def __init__(self, settings=None, observation_s=.6, min_frames=3):
        self.map = VisibilityMap(settings or project_config(Path(__file__).resolve().parents[3]))
        self.observation_s, self.min_frames = observation_s, min_frames
        self.step = self.map.settings['reach']
        self.frontiers = FrontierRegions()
        self.failed = {}
        self.arrivals = deque(maxlen=24)
        self.recent = deque(maxlen=20)
        self.last_stamp_ns = 0
        self.predictions = {}  # Candidate metadata, no predicted visual gain.
        self.relocation = None
        self.looked = set()
        # Measured TURN drift reached ~8 cm; leave 15 cm beyond existing
        # inflation at stations. Corridors retain the original passage mask.
        self.station_margin = .15
        self.last_station = None

    def station_clearance(self, xy):
        g=self.map;points=np.asarray(xy,float).reshape(-1,2)
        # A native inflated cell intersects the raw-endpoint disk; its far
        # corner can extend one XY cell diagonal beyond it. Keep that finite
        # discretization reserve here; live query/action remains authoritative.
        obstacle=g.clearance(points)-g.settings['inflation']-math.sqrt(2.)*g.settings.get('map_resolution',.1)
        fence=np.column_stack((points-(g.low+g.settings['inset']),g.high-g.settings['inset']-points)).min(1)
        return np.minimum(obstacle,fence)

    def key(self, pose):
        xy = np.floor((np.asarray(pose[:2])-self.map.low)/.4+.5).astype(int)
        return (*xy, math.floor((pose[3] % (2*math.pi))/(math.pi/4)+.5) % 8)

    def observe(self, stamp_ns, camera_pose, view=None):
        # Diagnostic observations cannot change frontier selection.
        if stamp_ns <= self.last_stamp_ns or not all(math.isfinite(v) for v in camera_pose):
            return False
        self.last_stamp_ns = stamp_ns
        self.recent.append(stamp_ns)
        return True

    def observed(self, since_ns, now_ns):
        """A short fresh-GEOMETRY dwell, not waiting for detector frames."""
        return (now_ns-since_ns >= self.observation_s*1e9 and
                since_ns <= self.map.stamp_ns <= now_ns+50_000_000)

    def qualified_count(self):
        return len(self.recent)

    def completed_view_since(self, pose, now_ns, admission_ns):
        return max(admission_ns, min(self.map.stamp_ns, now_ns))

    def turn_time(self, angle):
        v, a = self.map.settings['yaw_rate'], self.map.settings['yaw_acc']
        angle = abs(wrap(angle))
        return 2.*math.sqrt(angle/a) if angle < v*v/a else angle/v+v/a

    def _backup_look(self, anchor, yaw, now_s):
        # Finite final look only when geometry has no usable candidate.
        # No per-stop left/right routine or image-bearing goal.
        if self.station_clearance([anchor[:2]])[0]<self.station_margin-1e-9:
            return []  # Do not sweep in place next to an obstacle/fence.
        poses = [(*map(float, anchor), wrap(i*math.pi/4)) for i in range(8)]
        source = self.key((*anchor, 0.))[:2]
        poses = [p for p in poses if self.key(p) not in self.looked and
                 abs(wrap(p[3]-yaw)) >= math.radians(5.) and
                 now_s-self.failed.get((source, self.key(p)), -math.inf) >= 30.]
        poses.sort(key=lambda p: abs(wrap(p[3]-yaw)))
        for p in poses:
            self.predictions[p] = dict(mode='look', frontier_rank=0, estimated_time_s=self.turn_time(p[3]-yaw))
        return poses[:1]

    def candidates(self, anchor, yaw, now_s, hint_yaw=None, hint_pose=None, *, local_only=False):
        # hint arguments are ignored for existing offline caller compatibility.
        self.predictions = {}
        g = self.map
        routes = MeasuredRoutes(g, anchor)
        margin = distance_transform_edt(g.known)*g.resolution-g.resolution/2
        if g.known.all():
            margin[:] = math.inf
        source = self.key((*anchor, 0.))[:2]
        options = []
        station_safe=self.station_clearance(routes.points)>=self.station_margin-1e-9 if len(routes.points) else []
        for region in self.frontiers.extract(g, include_visual=False,navigable_only=True):
            cells = np.ravel_multi_index(g.indices(region.cells).T, g.shape)
            if not len(routes.points):
                continue
            q = routes.points
            distance = np.linalg.norm(q[:, None]-region.cells[None], axis=2).min(1)
            measured = margin[tuple(g.indices(q).T)] >= g.settings['inflation']-1e-9
            keep = measured & station_safe & (distance <= g.settings['inflation']+.5) & (np.linalg.norm(q-anchor[:2], axis=1) >= .35)
            # Do not spend another stop/turn moving 20 cm around the same
            # recent station. This suppresses tiny relocations, not frontiers.
            if self.last_station is not None:
                keep &= np.linalg.norm(q-np.asarray(self.last_station[:2]),axis=1)>=.45-1e-9
            if local_only:
                keep &= np.linalg.norm(q-anchor[:2], axis=1) <= self.step
            ids = sorted(np.flatnonzero(keep), key=lambda i: (math.dist(q[i], region.center), tuple(q[i])))
            chosen_stations = []
            for i in ids:
                if any(math.dist(q[i], p) < .4-1e-9 for p in chosen_stations):
                    continue
                path = routes.route(q[i])
                if path is None:
                    continue
                heading = math.atan2(region.center[1]-q[i, 1], region.center[0]-q[i, 0])
                p = (float(q[i, 0]), float(q[i, 1]), float(anchor[2]), wrap(heading))
                # Arrival records this station/heading, never declares the
                # still-unknown frontier complete. Other stations remain valid.
                if self.key(p) in self.arrivals:
                    continue
                if now_s-self.failed.get((source, self.key(p)), -math.inf) < 30.:
                    continue
                length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                closest = float(np.linalg.norm(region.cells-np.asarray(anchor[:2]), axis=1).min())
                score = 3.*closest*g.resolution-len(region.cells)*g.resolution
                options.append((score, p, dict(mode='frontier', frontier_key=region.key,
                    frontier_indices=cells.astype(int).tolist(), frontier_cells=len(cells),
                    distance_m=closest, frontier_cost=score,
                    estimated_time_s=length/g.settings['speed'],
                    station_clearance_m=float(self.station_clearance([p[:2]])[0]),
                    coarse_endpoint_clearance_cost=float(g.endpoint_cost([p[:2]])[0]))))
                chosen_stations.append(q[i])
                if len(chosen_stations) == 3:
                    break
        options.sort(key=lambda o: (o[0], o[2]['estimated_time_s'], o[1]))
        rank, used, poses = {}, set(), []
        for _, p, info in options:
            if self.key(p) in used:
                continue
            region = tuple(info['frontier_key'])
            if region not in rank:
                rank[region] = len(rank)
            info['frontier_rank'] = rank[region]
            used.add(self.key(p)); poses.append(p); self.predictions[p] = info
            if len(poses) == 27:
                break
        return poses or self._backup_look(anchor, yaw, now_s)

    def select(self, poses, ready, reachable, time_s, now_s, hint_yaw=None,
               endpoint_clearance=None, *, outside_local_window=None, evaluated=None):
        n = len(poses)
        clearance = [0.]*n if endpoint_clearance is None else endpoint_clearance
        outside = [False]*n if outside_local_window is None else outside_local_window
        done = [True]*n if evaluated is None else evaluated
        if not ready or any(len(v) != n for v in (reachable, time_s, clearance, outside, done)):
            return None
        eligible = []
        for i, (p, ok, cost, c, far, complete) in enumerate(zip(poses, reachable, time_s, clearance, outside, done)):
            info = self.predictions.get(tuple(p))
            if info is None or not complete:
                continue
            if not ok:
                if not far or info['mode'] != 'frontier':
                    continue
                cost, c = info['estimated_time_s'], info['coarse_endpoint_clearance_cost']
            if not math.isfinite(cost) or cost < 0 or not math.isfinite(c) or c < 0:
                continue
            # Soft clearance only selects among admitted stations of the same
            # frontier; it does not become another hard exclusion.
            eligible.append((info['frontier_rank'], cost*(1.+4.*c), i, p))
        return min(eligible)[3] if eligible else None

    def blocked(self, source, pose, now_s):
        self.failed[(self.key((*source[:3], 0.))[:2], self.key(pose))] = now_s
        self.failed = {k: v for k, v in self.failed.items() if now_s-v < 30.}

    def arrived(self, pose):
        self.arrivals.append(self.key(pose))
        self.looked.add(self.key(pose))
        self.last_station=pose


def image_view(data, now_ns, frame):
    """Validate processed-image metadata for diagnostics, not frontier scores."""
    stamp, view = data.get('stamp_ns', 0), data.get('view_odom')
    if not isinstance(stamp, int) or not 0 <= now_ns-stamp <= 500_000_000 or not isinstance(view, dict):
        return None
    if view.get('frame_id') != frame:
        return None
    p, r = view.get('position_m'), view.get('rotation')
    if (not isinstance(p, list) or len(p) != 3 or not isinstance(r, list) or len(r) != 3 or
            any(not isinstance(row, list) or len(row) != 3 for row in r)):
        return None
    if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in p+[v for row in r for v in row]):
        return None
    forward = (r[0][2], r[1][2])
    if math.hypot(*forward) < .7:
        return None
    return stamp, (*p, math.atan2(forward[1], forward[0]))

"""Static-target task memory and approach poses; no ROS or flight commands.

VLFM-style retained object goal, adapted to our LiDAR SURFACE coordinates.
Unseen-target exploration will use the same navigation interface later.
"""
from dataclasses import asdict, dataclass
import math


@dataclass(frozen=True)
class TargetLock:
    tracking_epoch_ns: int
    track_id: int
    frame_id: str
    point_m: tuple
    measurement_ns: int

    def record(self):
        return asdict(self)


def lock_target(snapshot, category, body, now_ns, frame='odom', *, require_scope=False):
    """Only new, multi-frame-confirmed LiDAR fixes may create task memory."""
    epoch = snapshot.get('tracking_epoch_ns')
    if snapshot.get('frame_id') != frame or not isinstance(epoch, int) or epoch <= 0:
        return None
    if not 0 <= now_ns-snapshot.get('stamp_ns', 0) <= 1_000_000_000:
        return None
    scope = snapshot.get('field_scope',{})
    if require_scope and (snapshot.get('scope_required') is not True or scope.get('frame_id') != frame):
        return None
    if require_scope and any(not isinstance(scope.get(k), (list,tuple)) or len(scope[k]) != 3 or
            not all(isinstance(v,(int,float)) and math.isfinite(v) for v in scope[k])
            for k in ('minimum','maximum')):
        return None
    candidates = []
    for track in snapshot.get('tracks', []):
        p = track.get('point_m')
        scan = track.get('last_scan_ns')
        if (track.get('category') != category or track.get('source') != 'lidar' or
                not all(track.get(k) is True for k in
                        ('object_confirmed', 'position_confirmed', 'position_usable')) or
                not isinstance(scan, int) or not 0 <= now_ns-scan <= 1_000_000_000 or
                not isinstance(p, (list, tuple)) or len(p) != 3 or
                not all(isinstance(v, (float, int)) and math.isfinite(v) for v in p)):
            continue
        if require_scope and (track.get('scope_usable') is not True or
                not all(scope['minimum'][i] <= p[i] <= scope['maximum'][i] for i in range(2))):
            continue
        candidates.append((math.dist(p[:2], body[:2]), int(track['track_id']), tuple(p), scan))
    if not candidates:
        return None
    _, ident, point, scan = min(candidates)
    return TargetLock(int(snapshot['tracking_epoch_ns']), ident, frame, point, scan)


def same_world(lock, snapshot):
    # Missing/stale detections and a different visible instance do NOT cancel
    # or relocate a confirmed static target. An explicit producer reset does.
    return (snapshot.get('frame_id') == lock.frame_id and
            snapshot.get('tracking_epoch_ns') == lock.tracking_epoch_ns)


def approach_poses(lock, body, height, standoff_m=1.2, *, excluded=()):
    """Near-side candidates (x,y,z,yaw); all require planner query approval.

    Standoff is a task preference, not replacement inflation. Never descend to the
    box surface's Z, use its centroid as a flight point, or sample behind it.
    """
    if not math.isfinite(standoff_m) or standoff_m <= 0:
        raise ValueError('Positive surface standoff required')
    x, y = lock.point_m[:2]
    dx, dy = body[0]-x, body[1]-y
    distance = math.hypot(dx, dy)
    if distance < 1e-6:
        return []
    base = math.atan2(dy, dx)
    poses = []
    # Already nearby: query staying at the present XY before moving elsewhere.
    if standoff_m <= distance <= standoff_m+.4:
        poses.append((body[0], body[1], height, math.atan2(y-body[1], x-body[0])))
    # Near-side stop REGION: try farther radii if the preferred ring is blocked.
    # Other box faces/back-side guesses remain excluded; the entire occupied
    # map, target included, still participates in every native query.
    for radius in (standoff_m, standoff_m+.2, standoff_m+.4):
        for degrees in (0, 15, -15, 30, -30, 45, -45, 60, -60, 75, -75, 90, -90):
            angle = base+math.radians(degrees)
            px, py = x+radius*math.cos(angle), y+radius*math.sin(angle)
            poses.append((px, py, height, math.atan2(y-py, x-px)))
    # Static-scene recovery: changing the viewing origin must not regenerate
    # the same failed stop with a slightly different angle/radius. Exclude only
    # stop locations, not route space or the target object's identity.
    return [p for p in poses if all(math.dist(p[:2],q[:2]) > .25 for q in excluded)]


def select_approach(poses, ready, reachable, time_s, endpoint_clearance=None):
    if not ready or len(poses) != len(reachable) or len(poses) != len(time_s):
        return None
    clearance = [0.]*len(poses) if endpoint_clearance is None else endpoint_clearance
    if len(clearance) != len(poses):
        return None
    choices = [(cost*(1.+4.*c), i) for i, (ok, cost, c) in enumerate(zip(reachable, time_s, clearance))
               if ok and math.isfinite(cost) and cost >= 0 and math.isfinite(c) and c >= 0]
    return poses[min(choices)[1]] if choices else None


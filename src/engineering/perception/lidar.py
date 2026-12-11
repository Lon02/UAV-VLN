"""Measurement-time image/scan projection; bounded raw-scan history, not a map.

ROI fusion/foreground clustering follows Autoware/PCL's engineering pattern.
No surveyed target coordinates, planning inflation, depth fallback or flight IO.
"""
from collections import deque
import threading

import cv2
import numpy as np
from scipy.spatial import cKDTree
from tf2_ros import TransformException

if __package__:
    from .frames import image_transform, rigid_transform
else:
    from frames import image_transform, rigid_transform


def stamp_ns(stamp):
    return stamp.sec*1_000_000_000 + stamp.nanosec


def cloud_points(message):
    """Honor PointCloud2 field offsets, row padding and endianness."""
    fields = {field.name: field for field in message.fields}
    order = '>' if message.is_bigendian else '<'
    types = {7: order+'f4', 8: order+'f8'}
    if any(name not in fields or fields[name].datatype not in types or fields[name].count != 1
           for name in 'xyz'):
        raise ValueError('PointCloud2 requires scalar floating-point x/y/z fields')
    dtype = np.dtype(dict(names=list('xyz'),
        formats=[types[fields[n].datatype] for n in 'xyz'],
        offsets=[fields[n].offset for n in 'xyz'], itemsize=message.point_step))
    points = np.ndarray((message.height, message.width), dtype, message.data,
                        strides=(message.row_step, message.point_step))
    return np.column_stack([points[name].ravel() for name in 'xyz'])


class CameraProjection:
    def __init__(self, world_from_camera, info):
        self.transform = world_from_camera
        r, t = rigid_transform(world_from_camera)
        self.rotation, self.shift = r.T, -r.T @ t
        self.k = np.array(info.k).reshape(3, 3)
        self.d = np.array(info.d)
        self.width, self.height = info.width, info.height

    def pixels(self, optical):
        if np.any(np.abs(self.d) > 1e-8):
            return cv2.projectPoints(np.asarray(optical, np.float64), np.zeros(3), np.zeros(3),
                                     self.k, self.d)[0].reshape(-1, 2)
        return (optical @ self.k.T)[:, :2] / optical[:, 2:]

    def __call__(self, point):
        optical = self.rotation @ np.asarray(point) + self.shift
        if not np.isfinite(optical).all() or optical[2] <= .2:
            return None
        uv = self.pixels(optical[None])[0]
        return uv if 0 <= uv[0] < self.width and 0 <= uv[1] < self.height else None


def surface_clusters(world, optical, scans, uv, mask, config):
    inner = cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8))
    keep = inner[uv[:, 1], uv[:, 0]] > 0
    world, optical, scans = world[keep], optical[keep], scans[keep]
    if not len(world):
        return []
    # Identical XYZ endpoints need only one graph vertex. Keep the inverse
    # mapping so support counts, distinct scans and the final median still use
    # ALL original returns. This changes no Euclidean component or geometry.
    unique, inverse = np.unique(world, axis=0, return_inverse=True)
    tree = cKDTree(unique)
    labels = np.full(len(unique), -1, np.int32)
    components = 0
    for start in range(len(unique)):
        if labels[start] >= 0:
            continue
        queue = [start]
        labels[start] = components
        while queue:
            current = queue.pop()
            neighbors = np.asarray(tree.query_ball_point(unique[current], config['cluster_tolerance_m']),
                                   dtype=np.intp)
            unseen = neighbors[labels[neighbors] < 0]
            labels[unseen] = components
            queue.extend(unseen)
        components += 1
    groups = []
    full_labels = labels[inverse]
    for label in range(components):
        members = np.flatnonzero(full_labels == label)
        count = len(set(scans[members]))
        if len(members) < config['min_points'] or count < config['min_scans']:
            continue
        groups.append(dict(point_m=np.median(world[members], axis=0).tolist(),
            points=len(members), scans=count, latest_scan_ns=int(scans[members].max()),
            optical_depth_m=float(np.median(optical[members, 2]))))
    return groups


class LidarGeometry:
    def __init__(self, config, buffer, world_frame):
        self.config, self.buffer, self.world_frame = config, buffer, world_frame
        self.history = deque(maxlen=config['max_history_scans'])
        self.lock = threading.Lock()
        self.last_ns = None
        self.cache = {}

    def add(self, cloud):
        ns = stamp_ns(cloud.header.stamp)
        if ns <= 0 or not cloud.header.frame_id:
            return
        with self.lock:
            # Duplicate / out-of-order scans cannot become independent evidence.
            if self.last_ns is not None and ns <= self.last_ns:
                return
            self.last_ns = ns
            self.history.append(cloud)

    def measure(self, header, info, masks):
        ns = stamp_ns(header.stamp)
        result = dict(status='waiting_cloud', error=None, scans=0, points=0,
                      latest_scan_ns=None, scan_age_s=None, buffered_scans=0,
                      camera_transform=None, project=None, groups={})
        try:
            # Worker thread only: let the executor receive a slightly delayed
            # LIO transform, rather than substituting latest TF or dropping it.
            transform = image_transform(self.buffer, header, self.world_frame,
                                        self.config['tf_wait_s'])
            projection = CameraProjection(transform, info)
            result.update(camera_transform=transform, project=projection)
        except (TransformException, ValueError) as error:
            result.update(status='camera_tf_unavailable', error=str(error))
            return result
        with self.lock:
            history = list(self.history)
        result['buffered_scans'] = len(history)
        history_ns = {stamp_ns(c.header.stamp) for c in history}
        self.cache = {k:v for k,v in self.cache.items() if k in history_ns}
        worlds, ids = [], []
        for cloud in history:
            scan_ns = stamp_ns(cloud.header.stamp)
            if not 0 <= ns-scan_ns <= round(self.config['history_s']*1e9):
                continue
            try:
                if scan_ns not in self.cache:
                    points = cloud_points(cloud)
                    points = points[np.isfinite(points).all(axis=1)]
                    if cloud.header.frame_id != self.world_frame:
                        transform = image_transform(self.buffer, cloud.header, self.world_frame)
                        r, t = rigid_transform(transform)
                        points = points @ r.T + t
                    self.cache[scan_ns] = points
                world = self.cache[scan_ns]
                worlds.append(world)
                ids.append(np.full(len(world), scan_ns, np.int64))
            except (TransformException, ValueError) as error:
                result['error'] = str(error)
        if not worlds:
            result['status'] = ('scan_tf_unavailable' if result['error'] else
                                'no_past_scans' if history else 'waiting_cloud')
            return result
        world, scans = np.concatenate(worlds), np.concatenate(ids)
        if not len(world):
            result['status'] = 'no_valid_points'
            return result
        optical = world @ projection.rotation.T + projection.shift
        lo, hi = self.config['optical_range_m']
        keep = np.isfinite(optical).all(axis=1) & (optical[:, 2] >= lo) & (optical[:, 2] <= hi)
        world, optical, scans = world[keep], optical[keep], scans[keep]
        uv = np.rint(projection.pixels(optical)).astype(int) if len(optical) else np.empty((0, 2), int)
        keep = ((uv[:, 0] >= 0) & (uv[:, 0] < info.width) &
                (uv[:, 1] >= 0) & (uv[:, 1] < info.height))
        world, optical, scans, uv = world[keep], optical[keep], scans[keep], uv[keep]
        latest = max(stamp_ns(c.header.stamp) for c in history
                     if 0 <= ns-stamp_ns(c.header.stamp) <= round(self.config['history_s']*1e9)
                     and stamp_ns(c.header.stamp) in self.cache)
        result.update(status='ready', scans=len(worlds), points=len(world),
                      latest_scan_ns=latest, scan_age_s=(ns-latest)*1e-9)
        result['groups'] = {i:surface_clusters(world, optical, scans, uv, mask, self.config)
                            for i, mask in masks.items()}
        return result

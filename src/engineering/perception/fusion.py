"""Bounded static-object association and LiDAR surface quality.

Image identity is independent of range; rejected geometry never refreshes age.
No ROS, flight commands, surveyed target ROI or D435 fallback.
"""
from collections import deque

import numpy as np
from scipy.optimize import linear_sum_assignment


def box_iou(a, b):
    a, b = np.asarray(a), np.asarray(b)
    overlap = np.maximum(0., np.minimum(a[2:], b[2:]) - np.maximum(a[:2], b[:2])).prod()
    union = np.prod(a[2:] - a[:2]) + np.prod(b[2:] - b[:2]) - overlap
    return float(overlap / union) if union > 0 else 0.


class ImageSurfaceTracks:
    def __init__(self, *, image_gap_s=1., iou_gate=.1, innovation_xy_m=.4,
                 geometry_window_s=3., geometry_hits=3, position_age_s=1.,
                 max_dispersion_m=.12, innovation_z_m=.3, min_points=5, min_scans=2,
                 max_scan_age_s=.3, retention_s=120., max_tracks=12):
        self.image_gap_s, self.iou_gate = image_gap_s, iou_gate
        self.innovation_xy_m = innovation_xy_m
        self.geometry_window_s, self.geometry_hits = geometry_window_s, geometry_hits
        self.position_age_s = position_age_s
        self.max_dispersion_m, self.innovation_z_m = max_dispersion_m, innovation_z_m
        self.min_points, self.min_scans = min_points, min_scans
        self.max_scan_age_s, self.retention_s = max_scan_age_s, retention_s
        self.max_tracks = max_tracks
        self.tracks, self.next_id = {}, 1
        self.last_stamp = None

    def images(self, stamp_s, detections, project=None):
        if self.last_stamp is not None and stamp_s <= self.last_stamp:
            raise ValueError('Image observations must advance measurement time')
        self.last_stamp = stamp_s
        # Retain only a small mission record; old image boxes cannot claim a
        # new observation after the short image-association gap.
        self.tracks = {i: t for i, t in self.tracks.items() if stamp_s-t['last_image_s'] <= self.retention_s}
        live = [t for t in self.tracks.values() if stamp_s-t['last_image_s'] <= self.image_gap_s or
                (project is not None and t['position_confirmed'] and
                 stamp_s-t['last_geometry_s'] <= self.retention_s)]
        assignment = {}
        if live and detections:
            score = np.array([[box_iou(t['bbox'], d['bbox_xyxy']) if t['category'] == d['name'] and
                              stamp_s-t['last_image_s'] <= self.image_gap_s else 0.
                              for d in detections] for t in live])
            # Reassociation uses retained STATIC world anchors, not a learned
            # re-ID network or a refresh of their position-validity timestamp.
            if project is not None:
                projected = {i: project(t['point']) for i, t in enumerate(live)
                             if t['position_confirmed'] and t['point'] is not None}
                for j, detection in enumerate(detections):
                    box = np.asarray(detection['bbox_xyxy'])
                    center, half = (box[:2]+box[2:])/2., (box[2:]-box[:2])/2.
                    compatible = [(i, uv) for i, uv in projected.items() if uv is not None and
                        live[i]['category'] == detection['name'] and
                        np.all(np.asarray(uv) >= box[:2]) and np.all(np.asarray(uv) <= box[2:])]
                    if len(compatible) == 1:  # Overlapping anchors need more evidence, not forced re-ID.
                        i, uv = compatible[0]
                        proximity = max(0., 1.-np.linalg.norm((np.asarray(uv)-center)/half)/np.sqrt(2))
                        score[i, j] = max(score[i, j], .2+.5*proximity)
            ii, jj = linear_sum_assignment(-score)
            for i, j in zip(ii, jj):
                if score[i, j] >= self.iou_gate: assignment[int(j)] = live[i]['id']
        for index, detection in enumerate(detections):
            if index not in assignment:
                if len(self.tracks) >= self.max_tracks: continue
                ident = self.next_id; self.next_id += 1
                self.tracks[ident] = dict(id=ident, category=detection['name'],
                    bbox=detection['bbox_xyxy'], last_image_s=stamp_s, image_hits=0,
                    image_samples=deque(maxlen=15), object_confirmed=False, dispersion_m=None,
                    surfaces=deque(maxlen=15), point=None, position_confirmed=False,
                    last_geometry_s=None, last_scan_ns=None)
                assignment[index] = ident
            track = self.tracks[assignment[index]]
            track['bbox'] = detection['bbox_xyxy']
            track['last_image_s'] = stamp_s
            track['image_hits'] += 1
            track['image_samples'].append(stamp_s)
            if sum(stamp_s-t <= self.geometry_window_s for t in track['image_samples']) >= self.geometry_hits:
                track['object_confirmed'] = True
        return assignment

    def surface(self, ident, stamp_s, candidates):
        """A rejected depth/cluster never changes image identity or its geometry age."""
        track = self.tracks[ident]
        # A provisional near seed must not suppress contradictory far support
        # and then become "stable" solely by choosing itself again. Reobserve
        # an ambiguous image from another view before making a new static fix.
        depths=[c['optical_depth_m'] for c in candidates]
        if not track['position_confirmed'] and depths and max(depths)-min(depths)>self.innovation_xy_m:
            return 'ambiguous_range_support'
        # A stale provisional seed can be replaced; a confirmed static record
        # remains an association anchor rather than chasing a distant background.
        if (not track['position_confirmed'] and track['last_geometry_s'] is not None and
                stamp_s-track['last_geometry_s'] > self.geometry_window_s):
            track['surfaces'].clear(); track['point'] = None
        valid = []
        for candidate in candidates:
            point = np.asarray(candidate['point_m'], dtype=float)
            if point.shape != (3,) or not np.isfinite(point).all(): continue
            if candidate['points'] < self.min_points or candidate['scans'] < self.min_scans: continue
            age = stamp_s-candidate['latest_scan_ns']*1e-9
            if age < -1e-6 or age > self.max_scan_age_s+1e-6: continue
            if track['last_scan_ns'] is not None and candidate['latest_scan_ns'] <= track['last_scan_ns']:
                continue
            if track['point'] is not None:
                delta = point-track['point']
                if np.linalg.norm(delta[:2]) > self.innovation_xy_m or abs(delta[2]) > self.innovation_z_m:
                    continue
            valid.append(candidate)
        if not valid:
            return 'innovation_or_support_rejected' if candidates else 'no_supported_cluster'
        if track['point'] is None:
            chosen = min(valid, key=lambda c: c['optical_depth_m'])
        else:
            chosen = min(valid, key=lambda c: np.linalg.norm(np.asarray(c['point_m'])-track['point']))
        point = np.asarray(chosen['point_m'], dtype=float)
        track['surfaces'].append((stamp_s, point))
        recent = [p for t, p in track['surfaces'] if stamp_s-t <= self.geometry_window_s]
        median = np.median(recent, axis=0)
        dispersion = float(np.percentile(np.linalg.norm(np.array(recent)-median, axis=1), 90))
        if dispersion > self.max_dispersion_m:
            # Do not make a questionable measurement refresh position validity.
            track['surfaces'].pop()
            return 'scattered_measurements'
        track['dispersion_m'] = dispersion
        track['point'] = median
        track['last_geometry_s'] = stamp_s
        track['last_scan_ns'] = chosen['latest_scan_ns']
        track['last_support'] = dict(chosen)
        if len(recent) >= self.geometry_hits: track['position_confirmed'] = True
        return 'accepted'

    def snapshot(self, ident, now_s):
        track = self.tracks[ident]
        age = None if track['last_scan_ns'] is None else now_s-track['last_scan_ns']*1e-9
        fresh = age is not None and 0. <= age <= self.position_age_s
        return dict(track_id=ident, image_observed=0. <= now_s-track['last_image_s'] <= self.image_gap_s,
                    object_confirmed=track['object_confirmed'],
                    position_confirmed=track['position_confirmed'], position_fresh=fresh,
                    position_usable=track['object_confirmed'] and track['position_confirmed'] and fresh,
                    point_semantics='static visible surface; not a flight goal',
                    position_age_s=age, last_geometry_s=track['last_geometry_s'],
                    point_m=track['point'].tolist() if track['point'] is not None else None)

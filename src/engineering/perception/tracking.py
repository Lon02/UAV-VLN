"""Bounded static-object records. No flight, goal selection or extra ML model."""
from fusion import ImageSurfaceTracks

import cv2
import numpy as np


def box_appearance(rgb, mask, config):
    """HSV fractions in the eroded segmentation, not the rectangular background.

    OpenCV HSV uses H=0..179, S/V=0..255. Brown needs chroma as well as hue;
    brightness alone must not turn a black obstacle into a target.
    """
    inner = cv2.erode(mask.astype(np.uint8), np.ones((3, 3), np.uint8)) != 0
    pixels = rgb[inner]
    if len(pixels) < 64:
        return dict(label='uncertain', brown_fraction=0., black_fraction=0., pixels=len(pixels))
    pixels = pixels[::max(1, (len(pixels) + 2047) // 2048)]
    hsv = cv2.cvtColor(pixels.reshape(-1, 1, 3), cv2.COLOR_RGB2HSV).reshape(-1, 3)
    h, s, v = hsv.T
    lo, hi = config['brown_hue']
    brown = float(np.mean((h >= lo) & (h <= hi) &
                         (s >= config['brown_min_saturation']) & (v >= 35)))
    black = float(np.mean((v <= 70) & (s <= 90)))
    label = ('brown' if brown >= config['brown_min_fraction'] else
             'black' if black >= .6 else 'uncertain')
    return dict(label=label, brown_fraction=brown, black_fraction=black, pixels=len(pixels))


class ObjectTracks:
    """ROS/JSON adapter over image identity and independently aged LiDAR geometry.

    `state` still describes a confirmed surface record; object_confirmed reports
    repeated visual sightings even when range is unavailable. Never uses D435 to
    manufacture a LiDAR position or to match object identities.
    """
    def __init__(self, config, lidar_config, field_scope=None):
        self.config = config
        self.field_scope = field_scope or {}
        self.settings = dict(image_gap_s=config['image_gap_s'], iou_gate=config['image_iou_gate'],
            innovation_xy_m=config['association_distance_m'],
            innovation_z_m=config['innovation_z_m'], geometry_window_s=config['confirmation_window_s'],
            geometry_hits=config['confirmation_hits'], position_age_s=config['fresh_s'],
            max_dispersion_m=config['max_dispersion_m'], retention_s=config['retention_s'],
            max_tracks=config['max_tracks'], min_points=lidar_config['min_points'],
            min_scans=lidar_config['min_scans'], max_scan_age_s=lidar_config['history_s'])
        self.clear()

    @property
    def tracks(self):
        return self.core.tracks

    def clear(self):
        self.core = ImageSurfaceTracks(**self.settings)
        self.scope_states = {}
        self.epoch_ns = self.last_stamp_ns = None

    def update(self, stamp_ns, objects, groups=None, project=None):
        for obj in objects:
            obj['track_id'] = None
            if obj.get('visual_candidate',obj['target_candidate']):
                obj['surface_odom'] = None
                obj['geometry_status'] = 'not_measured'
        if self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns:
            return
        self.last_stamp_ns = stamp_ns
        if self.epoch_ns is None: self.epoch_ns = stamp_ns
        # Keep image identity through unresolved field/range frames. Field
        # eligibility gates navigation, not the existence of a visible carton.
        candidates = [obj for obj in objects if obj.get('visual_candidate',obj['target_candidate'])]
        seconds = stamp_ns*1e-9
        assignments = self.core.images(seconds, candidates, project=project)
        for index, ident in assignments.items():
            obj = candidates[index]
            obj['track_id'] = ident
            result = self.core.surface(ident, seconds, (groups or {}).get(obj['instance_id'], []))
            state = self.core.snapshot(ident, seconds)
            if self.field_scope.get('enabled'):
                self.scope_states[ident] = dict(field_scope=obj['field_scope'],
                    scope_usable=obj['field_scope']['status']=='inside' and
                                 obj.get('range_scope')=='inside' and result=='accepted')
            obj['geometry_status'] = result
            if obj.get('range_scope','').startswith('ambiguous') or obj.get('range_scope')=='outside_field':
                obj['geometry_status'] = obj['range_scope']
            obj['object_confirmed'] = state['object_confirmed']
            obj['position_confirmed'] = state['position_confirmed']
            obj['position_usable'] = state['position_usable'] and (not self.field_scope.get('enabled') or
                self.scope_states[ident]['scope_usable'])
            # Per-frame geometry is absent on a rejected/missing measurement;
            # historical surfaces remain explicitly aged in /perception/targets.
            if result == 'accepted':
                support = self.core.tracks[ident]['last_support']
                obj['surface_odom'] = dict(frame_id=obj.get('world_frame', 'odom'),
                    point_m=state['point_m'], source='lidar',
                    image_stamp_ns=stamp_ns, measurement_stamp_ns=support['latest_scan_ns'],
                    points=support['points'], scans=support['scans'],
                    position_usable=obj['position_usable'])

    def snapshot(self, now_ns, frame_id):
        now_s = now_ns*1e-9
        self.core.tracks = {i:t for i,t in self.core.tracks.items()
                           if now_s-t['last_image_s'] <= self.config['retention_s']}
        records = []
        for ident, track in self.core.tracks.items():
            s = self.core.snapshot(ident, now_s)
            records.append(dict(**s, category=track['category'],
                state='confirmed' if s['position_confirmed'] else 'tentative',
                object_state='confirmed' if s['object_confirmed'] else 'tentative',
                fresh=s['position_fresh'], last_seen_ns=round(track['last_image_s']*1e9),
                age_s=max(0., now_s-track['last_image_s']),
                last_geometry_ns=round(track['last_geometry_s']*1e9) if track['last_geometry_s'] is not None else None,
                last_scan_ns=track['last_scan_ns'],
                observations=len(track['surfaces']), image_observations=track['image_hits'],
                position_stable=track['dispersion_m'] is not None and track['dispersion_m'] <= self.config['max_dispersion_m'],
                dispersion_m=track['dispersion_m'], source='lidar',
                **self.scope_states.get(ident,{})))
        self.scope_states = {i:v for i,v in self.scope_states.items() if i in self.core.tracks}
        return dict(stamp_ns=now_ns, frame_id=frame_id, tracking_epoch_ns=self.epoch_ns,
                    scope_required=bool(self.field_scope.get('enabled')), field_scope=self.field_scope,
                    tracks=records, geometry='static visible surfaces; not centers or navigation goals')

"""Task-only field eligibility for floor-standing cartons, not range estimation.

The RGB bottom edge is projected to an uncertain floor band. This only checks
whether an object may belong to this demo's field. Navigation XYZ stays LiDAR.
Clipped bottoms or unresolved boundary ambiguity do not authorize a new target.
An occluded bottom cannot be independently verified by this floor assumption.
"""
from pathlib import Path

import cv2
import numpy as np
import yaml


def load_field_scope(scene_path, settings):
    p = yaml.safe_load(Path(scene_path).read_text())['/**']['ros__parameters']
    if not p.get('field/enabled'):
        raise ValueError('Object field scope requires an enabled shared scene')
    offset = np.asarray(p['field/takeoff_offset'], float)
    low = np.asarray(p['field/minimum'], float)-offset
    high = np.asarray(p['field/maximum'], float)-offset
    if low.shape != (3,) or high.shape != (3,) or not np.isfinite([low,high]).all() or np.any(low >= high):
        raise ValueError('Invalid shared object-search field')
    return dict(settings, enabled=True, frame_id='odom', minimum=low.tolist(), maximum=high.tolist())


def floor_box_scope(bbox, view, info, config):
    """Conservative bottom-ray envelope; outside boxes remain diagnostic only."""
    if not config or not config.get('enabled'):
        return dict(status='unrestricted')
    result = dict(status='unavailable', method='floor_bottom_ray_envelope')
    if view is None or view.get('frame_id') != config['frame_id']:
        return result
    box = np.asarray(bbox, float)
    if box.shape != (4,) or not np.isfinite(box).all():
        return result
    pixels = float(config['bottom_pixel_tolerance'])
    if box[3] >= info.height-pixels:
        return dict(result, status='uncertain', reason='bottom_edge_clipped')
    low, high = np.asarray(config['minimum']), np.asarray(config['maximum'])
    tolerance = float(config['ground_tolerance_m'])
    if not np.isfinite([pixels,tolerance]).all() or pixels < 0 or tolerance <= 0:
        raise ValueError('Invalid floor-scope uncertainty')
    # A visible surface need not project to the box center (one side face may
    # dominate LiDAR). Cover the full bottom EDGE, not a single center ray.
    uv = np.array([[u,box[3]+dv] for u in (box[0]-pixels,box[2]+pixels)
                   for dv in (-pixels,pixels)], float)
    rays = cv2.undistortPoints(uv.reshape(-1,1,2),np.asarray(info.k).reshape(3,3),np.asarray(info.d)).reshape(-1,2)
    rotation, origin = np.asarray(view['rotation']), np.asarray(view['position_m'])
    rays = np.column_stack((rays,np.ones(len(rays))))@rotation.T
    if not np.isfinite(rays).all() or np.any(rays[:,2] >= -1e-5):
        return dict(result, status='uncertain', reason='bottom_ray_not_ground_facing')
    feet = np.vstack([origin+rays*((z-origin[2])/rays[:,2])[:,None]
                      for z in (low[2]-tolerance,low[2]+tolerance)])
    lower, upper = feet[:,:2].min(0), feet[:,:2].max(0)
    inside = np.all(lower >= low[:2]) and np.all(upper <= high[:2])
    outside = np.any(upper < low[:2]) or np.any(lower > high[:2])
    return dict(result, status='inside' if inside else 'outside' if outside else 'uncertain',
                ground_bounds_xy_m=[lower.tolist(),upper.tolist()])


def scoped_clusters(groups, config, separation_m, footprint=None):
    """Detect contradictory depth support BEFORE removing outside clusters.

    Otherwise dropping the real, distant outside carton leaves its foreground
    occluder as a seemingly valid inside target (the second flight failure).
    """
    if not config or not config.get('enabled'):
        return groups, 'unrestricted'
    if not groups:
        return [], 'no_supported_cluster'
    # Use independent RGB/floor geometry BEFORE the field crop. A background
    # return behind a legitimate inside carton must not invalidate every fix;
    # conversely, the foreground occluder of an outside carton is not its fix.
    # The uncertain footprint is an eligibility envelope, never the target XYZ.
    if footprint is not None:
        bounds = footprint.get('ground_bounds_xy_m')
        if footprint['status'] not in ('inside','uncertain') or bounds is None:
            return [], 'unresolved_floor_scope'
        lower, upper = np.asarray(bounds[0]),np.asarray(bounds[1])
        groups = [g for g in groups if np.all(np.asarray(g['point_m'][:2]) >= lower) and
                  np.all(np.asarray(g['point_m'][:2]) <= upper)]
        if not groups:
            return [], 'inconsistent_floor_support'
    low, high = np.asarray(config['minimum'][:2]), np.asarray(config['maximum'][:2])
    inside = [bool(np.all(np.asarray(g['point_m'][:2]) >= low) and
                   np.all(np.asarray(g['point_m'][:2]) <= high)) for g in groups]
    depths = [g['optical_depth_m'] for g in groups]
    if any(inside) and not all(inside):
        return [], 'ambiguous_inside_outside_support'
    if max(depths)-min(depths) > separation_m:
        return [], 'ambiguous_range_support'
    return (groups, 'inside') if all(inside) else ([], 'outside_field')


def box_field_evidence(bbox, view, info, config, groups, separation_m):
    """Fuse eligibility evidence without turning a floor intersection into XYZ.

    A floor band crossing the field edge alone is inconclusive. Consistent
    measured LiDAR support inside BOTH that band and the field can resolve it.
    A wholly outside band, clipped bottom or conflicting support cannot.
    """
    footprint = floor_box_scope(bbox,view,info,config)
    selected, state = scoped_clusters(groups,config,separation_m,footprint)
    if footprint['status']=='uncertain' and state=='inside':
        footprint = dict(footprint,status='inside',reason='boundary_uncertainty_resolved_by_lidar')
    return footprint, selected, state

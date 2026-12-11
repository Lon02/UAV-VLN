"""Coarse task geometry and actual-image diagnostics for static box search.

LiDAR rays establish observed XY columns. Formal exploration uses geometry
only; optional visibility/gain helpers remain for archived offline comparisons.
This 2.5-D model is NOT the flight map or permission to fly. All selected goals
still require the live planner query/action, inflation and checked stopping.
"""
from collections import deque
from pathlib import Path
import math

import numpy as np
import yaml


def project_config(root):
    p = yaml.safe_load((root/'src/engineering/easyplanner/config/scene.yaml').read_text())['/**']['ros__parameters']
    m = yaml.safe_load((root/'src/engineering/easyplanner/config/obstacles.yaml').read_text())['/**']['ros__parameters']
    motion = yaml.safe_load((root/'src/engineering/easyplanner/config/planner.yaml').read_text())['/**']['ros__parameters']
    low = np.asarray(p['field/minimum'])-p['field/takeoff_offset']
    high = np.asarray(p['field/maximum'])-p['field/takeoff_offset']
    radius = math.hypot(p['vehicle/half_x'],p['vehicle/half_y'])
    inset = radius+p['vehicle/horizontal_error_margin']+p['vehicle/horizontal_extra_margin']
    return dict(minimum=low.tolist(),maximum=high.tolist(),inset=inset,
        inflation=m['map/inflation_xy'],observation_range=m['map/observation_range'],
        reach=min(m['map/local_half_size'][:2])-m['map/inflation_xy'],
        below=p['vehicle/below']+p['vehicle/vertical_error_margin'],
        above=p['vehicle/above']+p['vehicle/vertical_error_margin'],
        body_box=[p['vehicle/half_x'],p['vehicle/half_y'],p['vehicle/below'],p['vehicle/above']],
        preferred_clearance=motion.get('clearance/preferred_margin', .2),
        map_resolution=m['map/resolution'],
        speed=motion['manager/max_vel'],yaw_rate=math.radians(motion['yaw_rate_limit_deg_s']),
        yaw_acc=math.radians(motion['yaw_acceleration_deg_s2']))


class VisibilityMap:
    def __init__(self, settings, resolution=.2):
        self.settings = settings
        self.low,self.high = np.asarray(settings['minimum'][:2]),np.asarray(settings['maximum'][:2])
        self.floor = float(settings['minimum'][2])
        self.resolution = resolution
        self.shape = tuple(np.ceil((self.high-self.low)/resolution).astype(int))
        grid = np.indices(self.shape).reshape(2,-1).T
        self.centers = self.low+(grid+.5)*resolution
        self.valid = np.all(self.centers<=self.high,axis=1)
        self.known = np.zeros(self.shape,bool)
        self.occupied = np.zeros(self.shape,bool)
        self.exposure = np.zeros(self.shape,np.uint16)
        self.obstacle_low = np.full((*self.shape,2),np.inf)
        self.obstacle_high = np.full((*self.shape,2),-np.inf)
        self.history = deque(maxlen=8)
        self.stamp_ns = 0
        self.height = .2
        self.camera = None
        self.camera_offset = np.array([.08,.02,.036])
        self.camera_rotation = np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])

    def intrinsics(self, width, height, k):
        k = np.asarray(k).reshape(3,3)
        if width<=0 or height<=0 or not np.isfinite(k).all() or min(k[0,0],k[1,1])<=0:
            raise ValueError('Invalid search camera intrinsics')
        self.camera = (int(width),int(height),k)

    def indices(self, xy):
        return np.floor((np.asarray(xy)-self.low)/self.resolution).astype(int)

    def inside(self, ij):
        return np.all((ij>=0)&(ij<self.shape),axis=-1)

    def ray_cells(self, origin, endpoints):
        """Half-cell steps; repeated indices are harmless for evidence/scoring."""
        delta = np.asarray(endpoints)-np.asarray(origin)
        n = max(1,int(np.ceil(np.linalg.norm(delta,axis=1).max()/(self.resolution*.5))))
        xy = np.asarray(origin)[None,None,:]+delta[:,None,:]*np.linspace(0.,1.,n+1)[None,:,None]
        ij = self.indices(xy)
        inside = self.inside(ij)
        clipped = np.clip(ij,[0,0],np.asarray(self.shape)-1)
        return clipped,inside

    def update(self, stamp_ns, origin, points, body):
        if stamp_ns<=self.stamp_ns:return False
        points = np.asarray(points,float).reshape(-1,3)
        origin,body = np.asarray(origin,float),np.asarray(body,float)
        if not np.isfinite(origin).all() or not np.isfinite(body).all():raise ValueError('Invalid scan pose')
        keep = np.isfinite(points).all(1)&(np.linalg.norm(points-body,axis=1)<=self.settings['observation_range'])
        points = points[keep]
        if not len(points):return False
        ij = self.indices(points[:,:2]);valid = self.inside(ij)
        # Floor rays may establish observed columns, but floor is not a visual
        # wall. Use the shared vehicle's current flight-height band for boxes.
        hits = valid&(points[:,2]>=self.height-self.settings['below'])&(
            points[:,2]<=self.height+self.settings['above'])
        obstacle = np.zeros(self.shape,bool)
        obstacle[tuple(ij[hits].T)] = True
        addresses=np.ravel_multi_index(ij[hits].T,self.shape)
        for axis in range(2):
            np.minimum.at(self.obstacle_low[:,:,axis].reshape(-1),addresses,points[hits,axis])
            np.maximum.at(self.obstacle_high[:,:,axis].reshape(-1),addresses,points[hits,axis])
        # Static-scene task memory. Never free a box merely because a high or
        # low beam passed above/below it in the collapsed XY representation.
        self.occupied |= obstacle
        # One representative per endpoint XY cell is sufficient for coarse
        # ray coverage; endpoint heights are only used for box classification.
        _,unique = np.unique(ij,axis=0,return_index=True)
        rays,inside = self.ray_cells(origin[:2],points[unique,:2])
        blocked = self.occupied[rays[:,:,0],rays[:,:,1]]|~inside
        before = np.cumsum(blocked,axis=1)==0
        self.known[tuple(rays[before&inside].T)] = True
        self.known |= self.occupied
        self.stamp_ns = int(stamp_ns)
        self.history.append((self.stamp_ns,self.known.copy(),self.occupied.copy()))
        return True

    @staticmethod
    def rotation(yaw):
        c,s = math.cos(yaw),math.sin(yaw)
        return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])

    def camera_pose(self, pose):
        r = self.rotation(pose[3])
        return np.asarray(pose[:3])+r@self.camera_offset,r@self.camera_rotation

    def visible(self, position, rotation, *, predict=False, geometry=None):
        if self.camera is None:return np.zeros(len(self.centers),bool)
        known,occupied = geometry if geometry is not None else (self.known,self.occupied)
        width,height,k = self.camera
        # Inspection plane through the middle of floor-standing demo boxes;
        # not flight height, ground occupancy, or a target XYZ estimate.
        targets = np.column_stack((self.centers,np.full(len(self.centers),self.floor+.30)))
        delta = targets-np.asarray(position)
        optical = delta@np.asarray(rotation)
        depth = optical[:,2]
        uv = optical@k.T
        uv = uv[:,:2]/np.maximum(depth[:,None],1e-9)
        use = self.valid&(depth>.2)&(np.linalg.norm(delta,axis=1)<=self.settings['observation_range'])&(
            uv[:,0]>=0)&(uv[:,0]<width)&(uv[:,1]>=0)&(uv[:,1]<height)
        out = np.zeros(len(targets),bool);ids = np.flatnonzero(use)
        if not len(ids):return out
        rays,inside = self.ray_cells(np.asarray(position)[:2],targets[ids,:2])
        occ = occupied[rays[:,:,0],rays[:,:,1]]
        unknown = ~known[rays[:,:,0],rays[:,:,1]]
        # Actual credit requires measured clear geometry before the target.
        # NBV prediction may look INTO unseen space until a known wall (as in
        # FUEL's unknown-volume gain). This is potential information, never
        # observed coverage or permission to move into that space.
        end = self.indices(targets[ids,:2])
        at_end = np.all(rays==end[:,None,:],axis=2)
        obstruction = (~inside|occ|(unknown if not predict else False))&~at_end
        ok = ~np.any(obstruction,axis=1)
        if not predict:ok &= known[tuple(end.T)]
        out[ids[ok]] = True
        return out

    def observe(self, stamp_ns, view):
        history = [h for h in self.history if 0<=stamp_ns-h[0]<=300_000_000]
        if not history:return 0
        _,known,occupied = history[-1]
        mask = self.visible(view['position_m'],view['rotation'],geometry=(known,occupied))
        flat = self.exposure.ravel()
        flat[mask] = np.minimum(flat[mask].astype(np.uint32)+1,1000).astype(np.uint16)
        return int(mask.sum())

    def gain(self, pose):
        p,r = self.camera_pose(pose)
        visible = self.visible(p,r,predict=True)
        return self.coverage_gain(visible),visible

    def coverage_gain(self, visible):
        """Score a predicted view or union of views without crediting exposure."""
        # Repeated clear looks reduce priority; a miss never makes an area
        # permanently impossible. No learned/calibrated detection probability.
        exposure=self.exposure.ravel()[visible]
        weight=np.where(exposure<3,1.,.05/(1.+exposure/3.))
        value = float(np.sum(weight))
        return value*self.resolution**2

    def clearance(self, xy):
        """Distance to measured raw XY boxes, before body inflation."""
        points=np.asarray(xy,float).reshape(-1,2)
        low,high=self.obstacle_low[self.occupied],self.obstacle_high[self.occupied]
        if not len(low):return np.full(len(points),np.inf)
        delta=np.maximum(np.maximum(low[None]-points[:,None,:],points[:,None,:]-high[None]),0.)
        return np.linalg.norm(delta,axis=2).min(1)

    def endpoint_cost(self, xy):
        """Same cubic soft-margin form as planner clearanceCost; not a wall."""
        points=np.asarray(xy,float).reshape(-1,2)
        margin=self.settings.get('preferred_clearance',.2)
        if margin<=0:return np.zeros(len(points))
        obstacle=np.maximum(0.,1.-(self.clearance(points)-self.settings['inflation'])/margin)**3
        fence=np.column_stack((points-(self.low+self.settings['inset']),
                               self.high-self.settings['inset']-points))
        return obstacle+np.sum(np.maximum(0.,1.-fence/margin)**3,axis=1)

    def safe_mask(self):
        safe=self.known&~self.occupied&(self.clearance(self.centers).reshape(self.shape)>=self.settings['inflation'])
        q=self.centers;inset=self.settings['inset']
        safe.ravel()[:] &= self.valid&np.all(q>=self.low+inset,axis=1)&np.all(q<=self.high-inset,axis=1)
        return safe

    def segment_clear(self, a, b):
        """Continuous XY capsule vs measured raw obstacle boxes, not inflated
        cell-center samples that can miss a corner between two safe stations.
        """
        a,b=np.asarray(a),np.asarray(b)
        low,high=self.obstacle_low[self.occupied],self.obstacle_high[self.occupied]
        if not len(low):return True
        delta=b-a;length2=float(delta@delta)
        if length2<1e-12:
            distance=np.linalg.norm(np.maximum(np.maximum(low-a,a-high),0.),axis=1)
        else:
            corners=np.stack((low,high,np.column_stack((low[:,0],high[:,1])),
                              np.column_stack((high[:,0],low[:,1]))),axis=1)
            t=np.clip(np.sum((corners-a)*delta,axis=2)/length2,0.,1.)
            distance=np.linalg.norm(corners-(a+t[:,:,None]*delta),axis=2).min(1)
            for p in (a,b):distance=np.minimum(distance,np.linalg.norm(np.maximum(np.maximum(low-p,p-high),0.),axis=1))
            direction=np.where(abs(delta)>1e-12,delta,1.)
            first,last=(low-a)/direction,(high-a)/direction
            parallel=np.any((abs(delta)<1e-12)&((a<low)|(a>high)),axis=1)
            # Ignore artificial t limits on axes parallel to the segment.
            near=np.where(abs(delta)<1e-12,-np.inf,np.minimum(first,last))
            far=np.where(abs(delta)<1e-12,np.inf,np.maximum(first,last))
            intersects=(np.maximum(near.max(1),0.)<=np.minimum(far.min(1),1.))&~parallel
            distance[intersects]=0.
        return bool(np.all(distance>=self.settings['inflation']))

    def stations(self, anchor, local=True):
        # Keep observation stations in measured geometry, inside the shared
        # reference fence and current local planning reach. Raw geometry only
        # predicts visibility; this inflation is for station/leg admission.
        safe = self.safe_mask()
        q = self.centers
        inset = self.settings['inset']
        valid = safe.ravel()&self.valid&np.all(q>=self.low+inset,axis=1)&np.all(q<=self.high-inset,axis=1)
        dist = np.linalg.norm(q-np.asarray(anchor[:2]),axis=1)
        valid &= dist>=.4
        if local:valid &= dist<=self.settings['reach']
        # Stable 0.4 m sample lattice, not a commanded step length.
        lattice = np.indices(self.shape).reshape(2,-1).T
        valid &= np.all(lattice%2==0,axis=1)
        ids = np.flatnonzero(valid)
        if local and len(ids):
            rays,inside = self.ray_cells(np.asarray(anchor[:2]),q[ids])
            ok = np.all(inside&self.known[rays[:,:,0],rays[:,:,1]],axis=1)
            ok &= np.array([self.segment_clear(anchor[:2],q[i]) for i in ids])
            ids = ids[ok]
        return [tuple(anchor[:3])]+[(float(q[i,0]),float(q[i,1]),float(anchor[2])) for i in ids]

    def summary(self):
        return dict(resolution_m=self.resolution,known_columns=int(self.known.sum()),
                    obstacle_columns=int(self.occupied.sum()),inspected_columns=int((self.exposure>=3).sum()),
                    bytes=int(self.known.nbytes+self.occupied.nbytes+self.exposure.nbytes+self.obstacle_low.nbytes+self.obstacle_high.nbytes+
                              sum(k.nbytes+o.nbytes for _,k,o in self.history)),stamp_ns=self.stamp_ns)

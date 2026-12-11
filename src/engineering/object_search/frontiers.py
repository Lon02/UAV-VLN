"""Task-only frontier regions and measured XY connectivity.

Frontier growth/PCA subdivision adapted from ApexNav-Lite (GPL-3.0).
See SOURCE and LICENSE.ApexNav. This is not the live collision/flight map.
"""
from dataclasses import dataclass
import heapq
import math

import numpy as np
from scipy.ndimage import binary_dilation, label


@dataclass
class Region:
    kind: str
    cells: np.ndarray
    center: np.ndarray

    @property
    def key(self):
        return (self.kind, *map(int, np.floor(self.center/.4+.5)))


class FrontierRegions:
    def __init__(self, radius=.65, min_cells=3):
        self.radius, self.min_cells = radius, min_cells

    def split(self, points):
        center = points.mean(0)
        if len(points)<2 or np.linalg.norm(points-center, axis=1).max()<=self.radius:
            return [points]
        _, axes = np.linalg.eigh((points-center).T@(points-center)/len(points))
        positive = (points-center)@axes[:, -1]>=0
        if not positive.any() or positive.all():
            return [points]
        return self.split(points[positive])+self.split(points[~positive])

    def extract(self, model, *, include_visual=True, navigable_only=False):
        valid = model.valid.reshape(model.shape)
        if navigable_only:
            # Moving exploration targets advance reference-reachable space,
            # not thin physical-field strips where the body center cannot go.
            q, inset = model.centers, model.settings['inset']
            valid = valid & (np.all(q>=model.low+inset,axis=1) &
                             np.all(q<=model.high-inset,axis=1)).reshape(model.shape)
        geometry = ~model.known & binary_dilation(model.known & ~model.occupied) & valid
        regions = []
        # Archived comparisons retain their visual residual branch. The
        # formal task explicitly requests geometric frontiers only.
        masks = [('geometry', geometry)]
        if include_visual:
            seen = model.exposure>=3
            visual = ~seen & model.known & ~model.occupied & binary_dilation(seen) & valid
            masks.append(('visual', visual))
        for kind, mask in masks:
            connected, count = label(mask, structure=np.ones((3, 3), int))
            for i in range(1, count+1):
                points = model.centers[(connected==i).ravel()]
                if len(points)<self.min_cells:
                    continue
                for part in self.split(points):
                    if len(part)>=self.min_cells:
                        regions.append(Region(kind, part, part.mean(0)))
        return regions


class MeasuredRoutes:
    """One checked connectivity graph per decision, with cached LOS routes.

    Raw occupied columns use the shared XY inflation; every anchor attachment,
    neighbor edge and simplified segment retains its geometric clearance.
    """
    def __init__(self, model, anchor):
        self.map, self.anchor = model, np.asarray(anchor[:2])
        self.parents, self.cache, self.lines = {}, {}, {}
        safe = model.safe_mask()
        cost, queue, edges = {}, [], {}
        ids = np.flatnonzero(safe.ravel() & (np.linalg.norm(model.centers-self.anchor, axis=1)<=.6))
        for i in ids:
            point = model.centers[i]
            if not self.clear(self.anchor, point):
                continue
            cell = tuple(model.indices(point))
            distance = math.dist(self.anchor, point)
            self.parents[cell], cost[cell] = None, distance
            heapq.heappush(queue, (distance, cell))
        while queue:
            distance, cell = heapq.heappop(queue)
            if distance!=cost[cell]:
                continue
            point = self.center(cell)
            for dx, dy in [(1, 0), (0, 1), (-1, 0), (0, -1)]:
                end = (cell[0]+dx, cell[1]+dy)
                if not (0<=end[0]<model.shape[0] and 0<=end[1]<model.shape[1] and safe[end]):
                    continue
                key = tuple(sorted((cell, end)))
                if key not in edges:
                    edges[key] = model.segment_clear(point, self.center(end))
                if not edges[key]:
                    continue
                candidate = distance+model.resolution
                if candidate<cost.get(end, math.inf):
                    cost[end], self.parents[end] = candidate, cell
                    heapq.heappush(queue, (candidate, end))
        self.points = np.array([self.center(k) for k in self.parents]).reshape(-1, 2)

    def center(self, cell):
        return self.map.low+(np.asarray(cell)+.5)*self.map.resolution

    def clear(self, a, b):
        key=tuple(sorted((tuple(a),tuple(b))))
        if key not in self.lines:
            rays,inside=self.map.ray_cells(a,np.asarray(b)[None])
            self.lines[key]=bool(np.all(inside & self.map.known[rays[:,:,0],rays[:,:,1]]) and
                                 self.map.segment_clear(a,b))
        return self.lines[key]

    def route(self, station):
        key = tuple(station[:2])
        if key in self.cache:
            return self.cache[key]
        if math.dist(self.anchor, key)<1e-8:
            return [self.anchor]
        cell = tuple(self.map.indices(key))
        if cell not in self.parents:
            return None
        path = []
        while cell is not None:
            path.append(self.center(cell))
            cell = self.parents[cell]
        path = [self.anchor]+list(reversed(path))
        out, i = [path[0]], 0
        while i<len(path)-1:
            far = i+1
            for j in range(len(path)-1,i+1,-1):
                if self.clear(path[i],path[j]):
                    far=j
                    break
            out.append(path[far])
            i = far
        self.cache[key] = out
        return out

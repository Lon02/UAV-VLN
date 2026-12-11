"""Target approach regions and measured staging; no flight/map writers.

Static-scene task memory screens destinations and selects a useful side of an
occluder. Native EvaluateGoals/Navigate still own live collision admission,
curves and checked stops. A direct far candidate is not an observed-safe route.
"""
import math
import numpy as np
from .frontiers import MeasuredRoutes
from .policy import approach_poses

STOP_MARGIN = .15
MAX_TRANSITS = 3


def stop_margin(model, xy):
    points=np.asarray(xy,float).reshape(-1,2)
    # Same finite voxel allowance used by the existing exploration stations;
    # this screens PARKING, not passage width or native curve occupancy.
    obstacle=model.clearance(points)-model.settings['inflation']-math.sqrt(2.)*model.settings['map_resolution']
    fence=np.column_stack((points-model.low-model.settings['inset'],
                          model.high-model.settings['inset']-points)).min(1)
    return np.minimum(obstacle,fence)


def measured_route(routes, pose):
    path=routes.route(pose)
    if path is None or not routes.clear(path[-1],pose[:2]):return None
    return path+[np.asarray(pose[:2])]


def plan_approach(model, lock, body, height, standoff, failed=(), transits=()):
    """Prefer usable final regions; stage only when known obstacles block access.

    No camera utility, semantic exploration, changed target or altitude. Returned
    candidates are estimates until the SAME native query/action checks them.
    """
    poses=approach_poses(lock,body,height,standoff,excluded=failed)
    if not poses:return dict(kind='approach',poses=[],detail='所有停靠候选均已失败')
    reserve=stop_margin(model,[p[:2]for p in poses])
    stops=[p for p,m in zip(poses,reserve)if m>=STOP_MARGIN-1e-9]
    if not stops:return dict(kind='approach',poses=[],detail='已观测障碍或围栏排除了全部停靠区域')
    window=model.settings['reach']+model.settings['inflation']
    in_window=lambda p:bool(np.all(abs(np.asarray(p[:2])-body[:2])<=window+1e-9))
    routes=None;final=[]
    for p in stops:
        if model.segment_clear(body[:2],p[:2]):
            # Keep ordinary unobstructed far-goal behavior. The current live
            # window is NOT expanded; unseen geometry is checked during motion.
            final.append(p);continue
        if not in_window(p):continue
        if routes is None:routes=MeasuredRoutes(model,body)
        route=measured_route(routes,p)
        if route is not None and all(in_window(q)for q in route):final.append(p)
    if final:
        return dict(kind='approach',poses=final,detail='已知障碍筛选后的最终停靠区域',screened=len(poses)-len(stops))
    if len(transits)>=MAX_TRANSITS:
        return dict(kind='approach',poses=[],detail='已完成三次绕行接近，仍无可提交停靠区域')
    if routes is None:routes=MeasuredRoutes(model,body)
    if not len(routes.points):return dict(kind='approach',poses=[],detail='当前位置没有已测可达的绕行连接')
    points=routes.points;reserve=stop_margin(model,points)
    distance=np.linalg.norm(points-np.asarray(body[:2]),axis=1)
    target=np.asarray(lock.point_m[:2]);now=np.linalg.norm(np.asarray(body[:2])-target)
    progress=now-np.linalg.norm(points-target,axis=1)
    usable=(reserve>=STOP_MARGIN-1e-9)&(distance>=.6)&(progress>=.4)&np.all(abs(points-body[:2])<=window+1e-9,axis=1)
    candidates=[]
    for xy in points[usable]:
        if any(math.dist(xy,p[:2])<=.45 for p in (*failed,*transits)):continue
        # A staging point must open a geometrically plausible leg around the
        # measured occluder, not merely reduce Euclidean target distance.
        visible_stops=[p for p in stops if model.segment_clear(xy,p[:2])]
        if not visible_stops:continue
        route=routes.route(xy)
        if route is None:continue
        length=sum(math.dist(a,b)for a,b in zip(route,route[1:]))
        remaining=min(math.dist(xy,p[:2])for p in visible_stops)
        yaw=math.atan2(target[1]-xy[1],target[0]-xy[0])
        candidates.append((remaining,length,(float(xy[0]),float(xy[1]),height,yaw)))
    candidates.sort(key=lambda x:(x[0],x[1]))
    # Diverse alternatives in the shared native query, not nine adjacent cells
    # representing the same parking place. Native cost chooses the actual one.
    selected=[]
    for _,_,p in candidates:
        if all(math.dist(p[:2],q[:2])>=.4-1e-9 for q in selected):selected.append(p)
        if len(selected)>=9:break
    return dict(kind='approach_transit',poses=selected,
        detail='先沿已测连接绕开遮挡，到位后重算同一纸箱停靠区域',screened=len(poses)-len(stops))

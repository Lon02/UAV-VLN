#include <ego_planner/free_space.h>
#include <algorithm>
#include <chrono>
#include <queue>

bool AStar::AstarSearchForRebound(double step,Eigen::Vector3d start,Eigen::Vector3d end) {
  path_.clear();
  if(!map_ || map_->planningExpired() || (!map_->map && !map_->fence) || !start.allFinite() || !end.allFinite() ||
     !std::isfinite(step) || step<=0.) return false;
  Eigen::Vector3d low=map_->map ? map_->map->queryMin() : map_->fence->minimum();
  Eigen::Vector3d high=map_->map ? map_->map->queryMax() : map_->fence->maximum();
  if(map_->map) {
    low.z()+=map_->map->config().query_below;
    high.z()-=map_->map->config().query_above;
  }
  if(map_->fence) {low=low.cwiseMax(map_->fence->minimum());high=high.cwiseMin(map_->fence->maximum());}
  low.z()=std::max(low.z(),map_->height_min);high.z()=std::min(high.z(),map_->height_max);
  if((high.array()<low.array()).any()) return false;
  start=start.cwiseMax(low).cwiseMin(high);end=end.cwiseMax(low).cwiseMin(high);
  // EGO-Swarm ConvertToIndexAndAdjustStartEndPoints moves occupied guide
  // endpoints away from one another before searching. Clip only this internal
  // guide to our compact query/height bounds; never change a mission boundary.
  auto adjust=[&](Eigen::Vector3d &p,const Eigen::Vector3d &other) {
    if(!map_->getInflateOccupancy(p)) return true;
    const Eigen::Vector3d delta=p-other;
    if(delta.norm()<1e-9) return false;
    const Eigen::Vector3d direction=delta.normalized();
    const int count=static_cast<int>(std::ceil((high-low).norm()/step))+1;
    for(int i=0;i<count;++i) {
      if(map_->planningExpired()) return false;
      p+=direction*step;
      if((p.array()<low.array()).any() || (p.array()>high.array()).any()) return false;
      if(!map_->getInflateOccupancy(p)) return true;
    }
    return false;
  };
  if(!adjust(start,end) || !adjust(end,start)) return false;
  return AstarSearch(step,start,end);
}

bool AStar::AstarSearch(double step,const Eigen::Vector3d &start,const Eigen::Vector3d &end,double horizon) {
  path_.clear();
  if(!map_ || map_->planningExpired() || (!map_->map && !map_->fence) || (map_->map && !map_->map->valid()) || !std::isfinite(step) || step<=0. ||
     !end.allFinite() || !std::isfinite(horizon) || horizon<0.) return false;
  const bool partial=horizon>0.;
  if(map_->getInflateOccupancy(start) || (!partial && map_->getInflateOccupancy(end))) return false;
  Eigen::Vector3d low=map_->map ? map_->map->queryMin() : map_->fence->minimum();
  Eigen::Vector3d high=map_->map ? map_->map->queryMax() : map_->fence->maximum();
  if(map_->fence) {low=low.cwiseMax(map_->fence->minimum());high=high.cwiseMin(map_->fence->maximum());}
  low.z()=std::max(low.z(),map_->height_min);high.z()=std::min(high.z(),map_->height_max);
  // Local fallback is horizontal navigation, not an invitation to descend or
  // climb around a box. EGO still supplies the smooth executed trajectory.
  if(partial) low.z()=high.z()=start.z();
  if((high.array()<low.array()).any()) return false;
  // Search occupied-grid CELL CENTERS, not the lower fence edge. A one-cell
  // corridor otherwise has only a boundary-hugging vertex (and no interior
  // guide), even though the voxel map contains a usable row through its middle.
  Eigen::Vector3d origin;
  for(int axis=0;axis<3;++axis) {
    if(high[axis]-low[axis]<step-1e-9) origin[axis]=.5*(low[axis]+high[axis]);
    else if(map_->map) {
      const double base=map_->map->config().minimum[axis];
      origin[axis]=base+(std::ceil((low[axis]-base)/step-.5-1e-9)+.5)*step;
    } else origin[axis]=low[axis]+.5*step;
  }
  const Eigen::Vector3i size=((high-origin)/step).array().floor().cast<int>().matrix()+Eigen::Vector3i::Ones();
  const int total=size.x()*size.y()*size.z();
  auto index=[&](const Eigen::Vector3d &p)->Eigen::Vector3i {
    return ((p-origin)/step).array().round().cast<int>().matrix().cwiseMax(Eigen::Vector3i::Zero()).cwiseMin(size-Eigen::Vector3i::Ones());
  };
  auto address=[&](const Eigen::Vector3i &i) {return (i.x()*size.y()+i.y())*size.z()+i.z();};
  auto position=[&](int a)->Eigen::Vector3d {
    Eigen::Vector3i i;i.z()=a%size.z();a/=size.z();i.y()=a%size.y();i.x()=a/size.y();
    return origin+i.cast<double>()*step;
  };
  // Use the exact requested endpoints as graph vertices; don't silently snap
  // an EGO boundary into an occupied cell or change the start/end position.
  const int first=address(index(start));
  const int last=partial && map_->getInflateOccupancy(end) ? -1 : address(index(end));
  if(first==last) {if(!map_->segmentClear(start,end)) return false;path_={start,end};return true;}
  auto point=[&](int i)->Eigen::Vector3d {return i==first ? start : i==last ? end : position(i);};
  struct Entry {double f,g;int id;bool operator<(const Entry &other) const {return f>other.f;}};
  std::priority_queue<Entry> open;
  std::vector<double> cost(total,std::numeric_limits<double>::infinity());
  std::vector<double> potential(total,-1.);
  auto preference=[&](int id) {
    if(map_->guide_clearance_weight==0. || map_->preferred_clearance<=0.) return 0.;
    if(potential[id]<0.) potential[id]=map_->clearanceCost(point(id));
    return potential[id];
  };
  std::vector<int> parent(total,-1);
  cost[first]=0.;open.push({(end-start).norm(),0.,first});
  const auto begin=std::chrono::steady_clock::now();int iterations=0;
  while(!open.empty()) {
    if(map_->planningExpired()) return false;
    if((++iterations&127)==0 && std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count()>.08) return false;
    const auto current=open.top();open.pop();
    if(current.g>cost[current.id]+1e-12) continue;
    const auto p=point(current.id);
    // Same reach-horizon termination principle as Fast-Planner, adapted to the
    // existing bounded geometric A*: actual edge/footprint checks stay in force.
    const bool reached=partial && (p-start).head<2>().norm()>=horizon &&
      (p-end).head<2>().norm()<(start-end).head<2>().norm()-1e-3;
    if(current.id==last || reached) {
      for(int k=current.id;k>=0;k=parent[k]) path_.push_back(point(k));
      std::reverse(path_.begin(),path_.end());return true;
    }
    Eigen::Vector3i cell;int a=current.id;cell.z()=a%size.z();a/=size.z();cell.y()=a%size.y();cell.x()=a/size.y();
    for(int x=-1;x<=1;++x) for(int y=-1;y<=1;++y) for(int z=-1;z<=1;++z) {
      if(x==0 && y==0 && z==0) continue;
      const Eigen::Vector3i neighbor=cell+Eigen::Vector3i(x,y,z);
      if((neighbor.array()<0).any() || (neighbor.array()>=size.array()).any()) continue;
      const int id=address(neighbor);const auto q=point(id);
      const double length=(q-p).norm();
      if(current.g+length>=cost[id]-1e-12 || map_->getInflateOccupancy(q)) continue;
      const double g=current.g+length*(1.+map_->guide_clearance_weight*.5*(preference(current.id)+preference(id)));
      if(g>=cost[id]-1e-12 || !map_->segmentClear(p,q)) continue;
      // Nonnegative preference leaves Euclidean h admissible. It cannot make
      // a narrow but collision-free edge forbidden.
      // Segment check also excludes diagonal corner cutting through obstacles.
      cost[id]=g;parent[id]=current.id;open.push({g+(end-q).norm(),g,id});
    }
  }
  return false;
}

#include <ego_planner/local_map.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ego_planner {
void LocalMapConfig::validate() const {
  if(!minimum.allFinite() || !maximum.allFinite() || !local_half_size.allFinite() ||
     (maximum.array()<=minimum.array()).any() || (local_half_size.array()<=0.).any())
    throw std::invalid_argument("Invalid map bounds");
  if(!std::isfinite(resolution) || resolution<=0. || !std::isfinite(retention_s) || retention_s<0.)
    throw std::invalid_argument("Invalid map resolution/retention");
  for(double x:{inflation_xy,inflation_down,inflation_up,query_below,query_above})
    if(!std::isfinite(x) || x<0.) throw std::invalid_argument("Invalid obstacle inflation");
}
LocalObstacleMap::LocalObstacleMap(const LocalMapConfig &config):config_(config) {
  config_.validate();size_=((config_.maximum-config_.minimum)/config_.resolution).array().ceil().cast<int>();
  const size_t count=size_t(size_.x())*size_.y()*size_.z();
  raw_.resize(count);inflated_.resize(count);observed_min_.resize(count);observed_max_.resize(count);
  lower_=config_.minimum;upper_=config_.maximum;
}
bool LocalObstacleMap::inField(const Eigen::Vector3d &p) const {
  return p.allFinite() && (p.array()>=config_.minimum.array()).all() &&
    (p.array()<=config_.maximum.array()).all();
}
Eigen::Vector3i LocalObstacleMap::index(const Eigen::Vector3d &p) const {
  return ((p-config_.minimum)/config_.resolution).array().floor().cast<int>().matrix()
      .cwiseMax(Eigen::Vector3i::Zero()).cwiseMin(size_-Eigen::Vector3i::Ones());
}
size_t LocalObstacleMap::address(const Eigen::Vector3i &i) const {
  return (size_t(i.x())*size_.y()+i.y())*size_.z()+i.z();
}
Eigen::Vector3d LocalObstacleMap::position(size_t a) const {
  Eigen::Vector3i i;i.z()=a%size_.z();a/=size_.z();i.y()=a%size_.y();i.x()=a/size_.y();
  return config_.minimum+(i.cast<double>()+Eigen::Vector3d::Constant(.5))*config_.resolution;
}
bool LocalObstacleMap::update(const std::vector<Eigen::Vector3d> &points,const Eigen::Vector3d &body,double stamp) {
  if(!std::isfinite(stamp) || stamp<=0. || !body.allFinite()) throw std::invalid_argument("Invalid map input pose/time");
  if(stamp<=stamp_) return false;
  const Eigen::Vector3d roi_min=(body-config_.local_half_size).cwiseMax(config_.minimum);
  const Eigen::Vector3d roi_max=(body+config_.local_half_size).cwiseMin(config_.maximum);
  lower_=roi_min;
  upper_=roi_max;
  // Include an observation halo: a point just OUTSIDE the query window may
  // inflate INTO it. Do not discard such points before obstacle expansion.
  const Eigen::Vector3d halo(config_.inflation_xy,config_.inflation_xy,
                             std::max(config_.inflation_up,config_.inflation_down));
  Frame frame;frame.stamp=stamp;frame.points.reserve(points.size());
  for(const auto &p:points)
    if(inField(p) && (p.array()>=(roi_min-halo).array()).all() &&
       (p.array()<=(roi_max+halo).array()).all()) frame.points.push_back(p);
  if(config_.retention_s==0.) frames_.clear();
  frames_.push_back(std::move(frame));
  while(!frames_.empty() && stamp-frames_.front().stamp>config_.retention_s+1e-9) frames_.pop_front();
  std::fill(raw_.begin(),raw_.end(),0);std::fill(inflated_.begin(),inflated_.end(),0);
  occupied_.clear();inflated_count_=0;
  for(const auto &f:frames_) for(const auto &p:f.points) {
    if((p.array()<(roi_min-halo).array()).any() || (p.array()>(roi_max+halo).array()).any()) continue;
    const size_t a=address(index(p));
    if(!raw_[a]) {raw_[a]=1;occupied_.push_back(a);observed_min_[a]=observed_max_[a]=p;}
    else {observed_min_[a]=observed_min_[a].cwiseMin(p);observed_max_[a]=observed_max_[a].cwiseMax(p);}
  }
  for(size_t a:occupied_) {
    const auto &lo=observed_min_[a];const auto &hi=observed_max_[a];
    const Eigen::Vector3i first=index(lo-Eigen::Vector3d(config_.inflation_xy,config_.inflation_xy,config_.inflation_down));
    const Eigen::Vector3i last=index(hi+Eigen::Vector3d(config_.inflation_xy,config_.inflation_xy,config_.inflation_up));
    for(int x=first.x();x<=last.x();++x) for(int y=first.y();y<=last.y();++y) {
      const double xmin=config_.minimum.x()+x*config_.resolution,xmax=xmin+config_.resolution;
      const double ymin=config_.minimum.y()+y*config_.resolution,ymax=ymin+config_.resolution;
      const double dx=std::max({0.,lo.x()-xmax,xmin-hi.x()}),dy=std::max({0.,lo.y()-ymax,ymin-hi.y()});
      if(dx*dx+dy*dy>config_.inflation_xy*config_.inflation_xy+1e-12) continue;
      for(int z=first.z();z<=last.z();++z) {
        const size_t k=address({x,y,z});if(!inflated_[k]) {inflated_[k]=1;++inflated_count_;}
      }
    }
  }
  stamp_=stamp;valid_=(lower_.array()<=upper_.array()).all();++revision_;return true;
}
bool LocalObstacleMap::fresh(double now,double timeout) const {
  return valid_ && std::isfinite(now) && now-stamp_>=-.05 && now-stamp_<=timeout;
}
bool LocalObstacleMap::contains(const Eigen::Vector3d &p) const {
  return valid_ && p.allFinite() && (p.array()>=lower_.array()-1e-9).all() &&
    (p.array()<=upper_.array()+1e-9).all();
}
bool LocalObstacleMap::blocked(const Eigen::Vector3d &p) const {
  return !boxClear(p,p);
}
std::pair<double,Eigen::Vector3d> LocalObstacleMap::clearanceXY(const Eigen::Vector3d &p,double limit) const {
  if(!p.allFinite() || !std::isfinite(limit) || limit<=0.)
    throw std::invalid_argument("Invalid clearance query");
  // Invalid/stale map admission is handled by the runtime and hard checks.
  // Never invent an obstacle gradient from an unavailable observation.
  if(!valid_) return {limit,Eigen::Vector3d::Zero()};
  const auto first=index(p-Eigen::Vector3d(limit,limit,config_.query_below));
  const auto last=index(p+Eigen::Vector3d(limit,limit,config_.query_above));
  double best=limit;Eigen::Vector3d gradient=Eigen::Vector3d::Zero();int ties=0;
  for(int x=first.x();x<=last.x();++x) for(int y=first.y();y<=last.y();++y) {
    bool occupied=false;
    for(int z=first.z();z<=last.z();++z) if(inflated_[address({x,y,z})]) {occupied=true;break;}
    if(!occupied) continue;
    const Eigen::Vector2d low=config_.minimum.head<2>()+Eigen::Vector2d(x,y)*config_.resolution;
    const Eigen::Vector2d delta=p.head<2>()-p.head<2>().cwiseMax(low).cwiseMin(low+Eigen::Vector2d::Constant(config_.resolution));
    const double d=delta.norm();
    if(d>best+1e-10) continue;
    Eigen::Vector3d g=Eigen::Vector3d::Zero();if(d>1e-12) g.head<2>()=delta/d;
    if(d<best-1e-10) {best=d;gradient=g;ties=1;}
    else {gradient+=g;++ties;}
  }
  if(ties) gradient/=ties; // symmetric corridor: no arbitrary left/right force
  return {best,gradient};
}
bool LocalObstacleMap::boxClear(const Eigen::Vector3d &lo,const Eigen::Vector3d &hi) const {
  const Eigen::Vector3d bottom=lo-Eigen::Vector3d(0.,0.,config_.query_below);
  const Eigen::Vector3d top=hi+Eigen::Vector3d(0.,0.,config_.query_above);
  if(!contains(bottom) || !contains(top)) return false;
  const auto a=index(bottom),b=index(top);
  for(int x=a.x();x<=b.x();++x) for(int y=a.y();y<=b.y();++y) for(int z=a.z();z<=b.z();++z)
    if(inflated_[address({x,y,z})]) return false;
  return true;
}
std::pair<LocalObstacleMap::Bezier,LocalObstacleMap::Bezier> LocalObstacleMap::split(const Bezier &p,double t) {
  const Eigen::Vector3d a=(1.-t)*p[0]+t*p[1],b=(1.-t)*p[1]+t*p[2],c=(1.-t)*p[2]+t*p[3];
  const Eigen::Vector3d d=(1.-t)*a+t*b,e=(1.-t)*b+t*c,f=(1.-t)*d+t*e;
  return {{{p[0],a,d,f}},{{f,e,c,p[3]}}};
}
bool LocalObstacleMap::bezierClear(const Bezier &p,int depth) const {
  Eigen::Vector3d lo=p[0],hi=p[0];
  for(const auto &v:p) {lo=lo.cwiseMin(v);hi=hi.cwiseMax(v);}
  if(boxClear(lo,hi)) return true;
  if(blocked(p[0]) || blocked(p[3]) || depth>=14 || (hi-lo).norm()<1e-5) return false;
  const auto halves=split(p,.5);
  return bezierClear(halves.first,depth+1) && bezierClear(halves.second,depth+1);
}
bool LocalObstacleMap::segmentClear(const Eigen::Vector3d &a,const Eigen::Vector3d &b) const {
  return bezierClear({{a,a+(b-a)/3.,a+2.*(b-a)/3.,b}},0);
}
bool LocalObstacleMap::curveClear(UniformBspline curve,double from,double until) const {
  if(!valid_ || !std::isfinite(from) || std::isnan(until)) return false;
  const double duration=curve.getTimeSum();from=std::clamp(from,0.,duration);until=std::clamp(until,0.,duration);
  if(until<from) return false;
  if(until-from<1e-9) return !blocked(curve.evaluateDeBoorT(from));
  const auto c=curve.getControlPoint();const double dt=curve.getInterval();
  for(int i=0;i<c.cols()-3;++i) {
    const double a=i*dt,b=(i+1)*dt;
    if(b<=from || a>=until) continue;
    Bezier p{{(c.col(i)+4.*c.col(i+1)+c.col(i+2))/6.,
              (4.*c.col(i+1)+2.*c.col(i+2))/6.,
              (2.*c.col(i+1)+4.*c.col(i+2))/6.,
              (c.col(i+1)+4.*c.col(i+2)+c.col(i+3))/6.}};
    if(until<b) p=split(p,(until-a)/dt).first;
    if(from>a) p=split(p,(from-a)/(std::min(b,until)-a)).second;
    if(!bezierClear(p,0)) return false;
  }
  return true;
}
std::vector<Eigen::Vector3d> LocalObstacleMap::voxels(bool expanded) const {
  std::vector<Eigen::Vector3d> out;
  const auto &data=expanded?inflated_:raw_;
  for(size_t i=0;i<data.size();++i) if(data[i]) {
    const auto p=position(i);if(contains(p)) out.push_back(p);
  }
  return out;
}
} // namespace ego_planner

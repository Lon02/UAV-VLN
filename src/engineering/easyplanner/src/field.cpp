#include <ego_planner/field.h>
#include <rclcpp/rclcpp.hpp>
#include <algorithm>
#include <stdexcept>
namespace ego_planner {
void VehicleGeometry::validate() const {
  for(double v:{half_x,half_y,below,above,horizontal_error,extra_xy,vertical_error})
    if(!std::isfinite(v) || v<0.) throw std::invalid_argument("Invalid vehicle geometry/margin");
  if(half_x<=0. || half_y<=0. || below+above<=0.) throw std::invalid_argument("Empty vehicle envelope");
}
void FieldConfig::validate() const {
  vehicle.validate();
  if(!minimum.allFinite() || !maximum.allFinite() || !takeoff_offset.allFinite() ||
     (maximum.array()<=minimum.array()).any()) throw std::invalid_argument("Invalid field bounds/placement");
  const Eigen::Vector3d a(vehicle.clearanceXY(),vehicle.clearanceXY(),vehicle.clearanceUp());
  const Eigen::Vector3d b(vehicle.clearanceXY(),vehicle.clearanceXY(),vehicle.clearanceDown());
  if(((minimum+a).array()>=(maximum-b).array()).any()) throw std::invalid_argument("Field has no space after body/error clearance");
}
FieldConfig loadField(rclcpp::Node &node) {
  auto value=[&](const char *key,double v) {return node.declare_parameter(key,v);};
  auto vector=[&](const char *key,const std::vector<double> &v)->Eigen::Vector3d {
    auto a=node.declare_parameter(key,v);if(a.size()!=3) throw std::invalid_argument(std::string(key)+" requires 3 values");
    return {a[0],a[1],a[2]};
  };
  FieldConfig c;c.enabled=node.declare_parameter("field/enabled",false);
  c.minimum=vector("field/minimum",{-.6,-.6,-.26});c.maximum=vector("field/maximum",{5.4,5.4,2.74});
  c.takeoff_offset=vector("field/takeoff_offset",{0.,0.,0.});auto &v=c.vehicle;
  v.half_x=value("vehicle/half_x",.375);v.half_y=value("vehicle/half_y",.375);
  v.below=value("vehicle/below",.26);v.above=value("vehicle/above",.07);
  v.horizontal_error=value("vehicle/horizontal_error_margin",.26);
  v.extra_xy=value("vehicle/horizontal_extra_margin",.06);v.vertical_error=value("vehicle/vertical_error_margin",.04);
  c.validate();return c;
}
FieldFence::FieldFence(const FieldConfig &c):config_(c) {
  c.validate();const auto &v=c.vehicle;const double radius=v.physicalRadius()+v.extra_xy;
  lower_=c.odomMin()+Eigen::Vector3d(v.clearanceXY(),v.clearanceXY(),v.clearanceUp());
  upper_=c.odomMax()-Eigen::Vector3d(v.clearanceXY(),v.clearanceXY(),v.clearanceDown());
  body_lower_=c.odomMin()+Eigen::Vector3d(radius,radius,v.below);
  body_upper_=c.odomMax()-Eigen::Vector3d(radius,radius,v.above);
}
bool FieldFence::contains(const Eigen::Vector3d &p) const {
  return p.allFinite() && (p.array()>=lower_.array()-1e-9).all() && (p.array()<=upper_.array()+1e-9).all();
}
bool FieldFence::containsXY(const Eigen::Vector3d &p) const {
  return p.allFinite() && (p.head<2>().array()>=lower_.head<2>().array()-1e-9).all() &&
    (p.head<2>().array()<=upper_.head<2>().array()+1e-9).all();
}
bool FieldFence::actualBodyInside(const Eigen::Vector3d &p) const {
  return p.allFinite() && (p.array()>=body_lower_.array()-1e-9).all() && (p.array()<=body_upper_.array()+1e-9).all();
}
bool FieldFence::curveClear(UniformBspline curve,double from,double until) const {
  if(!std::isfinite(from) || std::isnan(until)) return false;
  const double T=curve.getTimeSum(),dt=curve.getInterval();const auto c=curve.getControlPoint();
  if(!c.allFinite() || !std::isfinite(T) || dt<=0. || !std::isfinite(dt)) return false;
  from=std::clamp(from,0.,T);until=std::clamp(until,0.,T);
  if(until<from || !contains(curve.evaluateDeBoorT(from)) || !contains(curve.evaluateDeBoorT(until))) return false;
  for(int i=0;i<c.cols()-3;++i) {
    if((i+1)*dt<=from || i*dt>=until) continue;
    const double lo=std::max(0.,(from-i*dt)/dt),hi=std::min(1.,(until-i*dt)/dt);
    for(int axis=0;axis<3;++axis) {
      const double p0=c(axis,i),p1=c(axis,i+1),p2=c(axis,i+2),p3=c(axis,i+3);
      const double a=(-p0+3*p1-3*p2+p3)/6.,b=(p0-2*p1+p2)/2.,d=(p0+4*p1+p2)/6.,cc=(p2-p0)/2.;
      auto inside=[&](double u) {const double x=((a*u+b)*u+cc)*u+d;
        return x>=lower_[axis]-1e-9 && x<=upper_[axis]+1e-9;};
      if(!inside(lo) || !inside(hi)) return false;
      auto root=[&](double u) {return u<=lo || u>=hi || inside(u);};
      const double A=3*a,B=2*b,C=cc;
      if(std::abs(A)<1e-12) {if(std::abs(B)>1e-12 && !root(-C/B)) return false;}
      else {
        const double disc=B*B-4*A*C;
        if(disc>=0.) {const double s=std::sqrt(disc);
          if(!root((-B-s)/(2*A)) || !root((-B+s)/(2*A))) return false;}
      }
    }
  }
  return true;
}
} // namespace ego_planner

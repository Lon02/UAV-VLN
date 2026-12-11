#pragma once
#include <bspline_opt/uniform_bspline.h>
#include <ego_planner/msg/bspline.hpp>
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <stdexcept>

namespace ego_planner {
struct PVA {
  Eigen::Vector3d p{Eigen::Vector3d::Zero()}, v{Eigen::Vector3d::Zero()}, a{Eigen::Vector3d::Zero()};
};
// Reuses native EGO evaluation and derivatives. No second interpolation/filter.
class ReferenceTrajectory {
 public:
  explicit ReferenceTrajectory(const msg::Bspline &m)
      : epoch(m.start_time), id(m.traj_id), final(m.final_segment) {
    const size_t n = m.pos_pts.size();
    if (m.order != 3 || n < 6 || m.knots.size() != n + 4)
      throw std::invalid_argument("Expected cubic B-spline with complete control points/knots");
    Eigen::MatrixXd points(3, n);
    Eigen::VectorXd knots(m.knots.size());
    for (size_t i=0;i<n;++i) points.col(i) << m.pos_pts[i].x, m.pos_pts[i].y, m.pos_pts[i].z;
    for (size_t i=0;i<m.knots.size();++i) knots(i)=m.knots[i];
    if (!points.allFinite() || !knots.allFinite()) throw std::invalid_argument("Non-finite spline");
    const double dt=knots(1)-knots(0);
    if (!(dt>0)) throw std::invalid_argument("Invalid knot interval");
    for (int i=1;i<knots.size();++i)
      if (std::abs(knots(i)-knots(i-1)-dt)>1e-6*dt)
        throw std::invalid_argument("This EGO sampler requires uniform, strictly increasing knots");
    curves[0]=UniformBspline(points,3,dt); curves[0].setKnot(knots);
    curves[1]=curves[0].getDerivative(); curves[2]=curves[1].getDerivative();
    duration=curves[0].getTimeSum();
    if (!std::isfinite(duration) || duration<=0) throw std::invalid_argument("Empty spline duration");
    if (final) {
      auto end=at(duration);
      if (end.v.norm()>1e-6 || end.a.norm()>1e-6)
        throw std::invalid_argument("Final segment must end at rest");
    }
  }
  PVA at(double t) {
    t=std::clamp(t,0.,duration);
    return {curves[0].evaluateDeBoorT(t),curves[1].evaluateDeBoorT(t),curves[2].evaluateDeBoorT(t)};
  }
  PVA at(const rclcpp::Time &now) { return at((now-epoch).seconds()); }
  UniformBspline positionCurve() const {return curves[0];}
  rclcpp::Time epoch;
  int64_t id;
  bool final;
  double duration;
 private:
  std::array<UniformBspline,3> curves;
};
inline double boundaryDifference(const PVA &a,const PVA &b) {
  return std::max({(a.p-b.p).norm(),(a.v-b.v).norm(),(a.a-b.a).norm()});
}
} // namespace ego_planner

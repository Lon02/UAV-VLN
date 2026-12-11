#pragma once
#include <bspline_opt/uniform_bspline.h>
#include <Eigen/Geometry>
#include <limits>
#include <cmath>
#include <memory>
namespace rclcpp {class Node;}
namespace ego_planner {
struct VehicleGeometry {
  double half_x{.375},half_y{.375},below{.26},above{.07};
  double horizontal_error{.26},extra_xy{.06},vertical_error{.04};
  double physicalRadius() const {return std::hypot(half_x,half_y);}
  double clearanceXY() const {return physicalRadius()+horizontal_error+extra_xy;}
  double clearanceDown() const {return above+vertical_error;}
  double clearanceUp() const {return below+vertical_error;}
  void validate() const;
};
struct FieldConfig {
  bool enabled{false};
  // Field coordinates are tied to the PREVIOUS takeoff origin. The new odom
  // origin is physically placed at takeoff_offset with the same +X heading.
  Eigen::Vector3d minimum{-.6,-.6,-.26},maximum{5.4,5.4,2.74};
  Eigen::Vector3d takeoff_offset{0.,0.,0.};
  VehicleGeometry vehicle;
  Eigen::Vector3d odomMin() const {return minimum-takeoff_offset;}
  Eigen::Vector3d odomMax() const {return maximum-takeoff_offset;}
  void validate() const;
};
FieldConfig loadField(rclcpp::Node &node);

// A rectangular virtual keep-in zone, independent of live voxel observations.
// Reference bounds reserve tracking allowance. Actual body monitoring does not
// subtract that same allowance a second time. Not a PX4/GPS geofence.
class FieldFence {
 public:
  using Ptr=std::shared_ptr<FieldFence>;
  explicit FieldFence(const FieldConfig &config);
  const FieldConfig &config() const {return config_;}
  Eigen::Vector3d minimum() const {return lower_;}
  Eigen::Vector3d maximum() const {return upper_;}
  bool contains(const Eigen::Vector3d &p) const;
  bool containsXY(const Eigen::Vector3d &p) const;
  bool actualBodyInside(const Eigen::Vector3d &p) const;
  // Exact extrema of each uniform cubic span, including an interior excursion
  // whose endpoints are both inside; no sampling gaps or control-hull false stop.
  bool curveClear(UniformBspline curve,double from=0.,double until=std::numeric_limits<double>::infinity()) const;
 private:
  FieldConfig config_;
  Eigen::Vector3d lower_,upper_,body_lower_,body_upper_;
};
} // namespace ego_planner

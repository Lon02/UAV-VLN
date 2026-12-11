#pragma once
#include <bspline_opt/uniform_bspline.h>
#include <Eigen/Geometry>
#include <array>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <utility>
#include <vector>

namespace ego_planner {
// Binary obstacle snapshots, not probabilistic free/unknown-space mapping.
// Bounds and timestamps describe where/when a query is usable separately.
struct LocalMapConfig {
  Eigen::Vector3d minimum{-.6,-.6,-.26},maximum{5.4,5.4,2.74};
  Eigen::Vector3d local_half_size{2.,2.,2.};
  double resolution{.1};
  double inflation_xy{.8},inflation_down{.11},inflation_up{.30};
  // Remaining body extent checked during queries, not added to voxel display.
  // Zero preserves point-query callers and maps already inflated vertically.
  double query_below{0.},query_above{0.};
  double retention_s{0.}; // 0 = current frame; optional short observation buffer.
  void validate() const;
};

class LocalObstacleMap {
 public:
  using Ptr=std::shared_ptr<LocalObstacleMap>;
  explicit LocalObstacleMap(const LocalMapConfig &config);
  // Input points are already deskewed and in odom. Old frames never refresh age.
  bool update(const std::vector<Eigen::Vector3d> &points,const Eigen::Vector3d &body,double stamp);
  void invalidate() {valid_=false;}
  bool fresh(double now,double timeout) const;
  bool valid() const {return valid_;}
  double stamp() const {return stamp_;}
  uint64_t revision() const {return revision_;}
  const LocalMapConfig &config() const {return config_;}
  Eigen::Vector3d queryMin() const {return lower_;}
  Eigen::Vector3d queryMax() const {return upper_;}
  bool contains(const Eigen::Vector3d &p) const;
  bool blocked(const Eigen::Vector3d &p) const;
  // Capped horizontal distance to the SAME inflated cells used by collision
  // queries, sweeping the reference body's vertical extent. Soft preference
  // only: this neither expands occupancy nor treats a window edge as a wall.
  std::pair<double,Eigen::Vector3d> clearanceXY(const Eigen::Vector3d &p,double limit) const;
  bool segmentClear(const Eigen::Vector3d &a,const Eigen::Vector3d &b) const;
  // Continuous cubic-curve check using conservative Bezier hull subdivision,
  // not endpoint-distance time steps that can skip a curved/thin collision.
  bool curveClear(UniformBspline curve,double from=0.,double until=std::numeric_limits<double>::infinity()) const;
  std::vector<Eigen::Vector3d> voxels(bool inflated) const;
  size_t occupiedCount() const {return occupied_.size();}
  size_t inflatedCount() const {return inflated_count_;}
 private:
  struct Frame {double stamp;std::vector<Eigen::Vector3d> points;};
  using Bezier=std::array<Eigen::Vector3d,4>;
  LocalMapConfig config_;
  Eigen::Vector3i size_;
  Eigen::Vector3d lower_,upper_;
  std::vector<uint8_t> raw_,inflated_;
  std::vector<Eigen::Vector3d> observed_min_,observed_max_;
  std::vector<size_t> occupied_;
  std::deque<Frame> frames_;
  size_t inflated_count_{0};
  bool valid_{false};double stamp_{0.};uint64_t revision_{0};
  bool inField(const Eigen::Vector3d &p) const;
  Eigen::Vector3i index(const Eigen::Vector3d &p) const;
  size_t address(const Eigen::Vector3i &i) const;
  Eigen::Vector3d position(size_t address) const;
  bool boxClear(const Eigen::Vector3d &low,const Eigen::Vector3d &high) const;
  bool bezierClear(const Bezier &points,int depth) const;
  static std::pair<Bezier,Bezier> split(const Bezier &p,double t);
};
} // namespace ego_planner

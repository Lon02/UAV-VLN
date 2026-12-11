#pragma once
#include <cmath>
#include <stdexcept>

namespace ego_planner {
// Temporary target-point range, NOT a vehicle-size margin or PX4 geofence.
struct Workspace {
  double x_min{0.}, x_max{5.4}, y_min{0.}, y_max{5.4}, floor_z{-.26};
  void validate() const {
    if (!std::isfinite(x_min) || !std::isfinite(x_max) || !std::isfinite(y_min) ||
        !std::isfinite(y_max) || !std::isfinite(floor_z) || x_min >= x_max || y_min >= y_max)
      throw std::invalid_argument("Invalid rectangular test workspace");
  }
  bool contains(double x, double y) const {
    return std::isfinite(x) && std::isfinite(y) &&
      x >= x_min && x <= x_max && y >= y_min && y <= y_max;
  }
};
}  // namespace ego_planner

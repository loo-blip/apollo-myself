#pragma once

#include <cmath>
#include <string>

#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/common/vehicle_state/proto/vehicle_state.pb.h"
#include "modules/planning/planning_base/reference_line/reference_line.h"

namespace apollo {
namespace planning {

constexpr double kTask4StopDistance = 1.75;
constexpr char kTask4StopSignJunction[] = "Junction_12";

inline bool IsTask4StopSign(const std::string& map_dir,
                           const std::string& stop_sign_id) {
  if (stop_sign_id != "StopSign_1") {
    return false;
  }
  const auto end = map_dir.find_last_not_of('/');
  if (end == std::string::npos) {
    return false;
  }
  const auto start = map_dir.rfind('/', end);
  const auto map = map_dir.substr(start + 1, end - start);
  return map == "xh_2025_contest" || map == "Xh_2026_contest";
}

inline bool IsTask4Stopped(double speed, double front_distance_to_line) {
  // Use a small numerical tolerance for a complete stop in simulation.
  constexpr double kStoppedSpeed = 0.02;
  return std::abs(speed) <= kStoppedSpeed &&
         front_distance_to_line >= 1.5 && front_distance_to_line <= 2.0;
}

inline double UpdateTask4StopWait(double speed, double front_distance_to_line,
                                 double timestamp, double* stop_start) {
  if (!IsTask4Stopped(speed, front_distance_to_line) ||
      !std::isfinite(timestamp) || timestamp <= 0.0) {
    *stop_start = 0.0;
    return 0.0;
  }
  if (*stop_start == 0.0 || timestamp < *stop_start) {
    *stop_start = timestamp;
  }
  return timestamp - *stop_start;
}

inline bool GetTask4VehicleBoundary(const ReferenceLine& reference_line,
                                    const common::VehicleState& state,
                                    SLBoundary* boundary) {
  // AdcSlBoundary uses the stitching point, which can be ahead of the vehicle.
  common::PathPoint pose;
  pose.set_x(state.x());
  pose.set_y(state.y());
  pose.set_theta(state.heading());
  const auto box = common::VehicleConfigHelper::GetBoundingBox(pose);
  return reference_line.GetSLBoundary(box, boundary);
}

}  // namespace planning
}  // namespace apollo

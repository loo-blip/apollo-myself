#pragma once

#include <algorithm>
#include <limits>
#include <utility>
#include <vector>

#include "modules/planning/planning_base/common/crosswalk_speed_zone.h"
#include "modules/planning/tasks/piecewise_jerk_speed/speed_bump_speed_util.h"

namespace apollo {
namespace planning {

// Reserve room for the solver's numeric residual and between-knot peaks.
constexpr double kLocalZoneQpSpeed = kLocalZoneTargetSpeed - 0.005;

inline bool CheckLocalZoneSpeed(
    const CrosswalkSpeedZone& zone,
    const std::vector<std::pair<double, double>>& limits,
    const std::vector<double>& s,
    const std::vector<double>& v, const std::vector<double>& a, double dt,
    std::vector<std::pair<double, double>>* bounds, double* peak) {
  *peak = -std::numeric_limits<double>::infinity();
  bool valid = true;
  for (size_t i = 1; i < s.size(); ++i) {
    if (!zone.Overlaps(s[i - 1], s[i])) {
      continue;
    }
    const double segment_peak = speed_bump_util::SegmentPeakSpeed(
        v[i - 1], v[i], a[i - 1], a[i], dt);
    *peak = std::max(*peak, segment_peak);
    const double cap = std::min(kLocalZoneTargetSpeed,
        speed_bump_util::MinSpeedLimit(limits, s[i - 1], s[i]));
    if (segment_peak > cap + 1e-6) {
      valid = false;
      const double tightened_cap = std::max(0.0, cap - 0.005);
      (*bounds)[i - 1].second = std::min((*bounds)[i - 1].second,
                                         tightened_cap);
      (*bounds)[i].second = std::min((*bounds)[i].second, tightened_cap);
    }
  }
  return valid;
}

}  // namespace planning
}  // namespace apollo

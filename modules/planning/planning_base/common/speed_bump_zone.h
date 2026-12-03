#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace apollo {
namespace hdmap {
class LaneInfo;
}
namespace planning {

// 使用完整车道坐标定义连续减速带区，避免第一条带移出局部参考线后，
// 两条带之间的限速被提前解除。单条带保持原有车体覆盖语义。
struct SpeedBumpZone {
  double start_s = std::numeric_limits<double>::infinity();
  double end_s = -std::numeric_limits<double>::infinity();

  void Extend(double start, double end) {
    start_s = std::min(start_s, start);
    end_s = std::max(end_s, end);
  }

  bool empty() const { return start_s > end_s; }

  double SpeedLimit(double lane_s, double front, double back, double target,
                    double deceleration) const {
    if (empty() || lane_s > end_s + back + 1.0) {
      return std::numeric_limits<double>::infinity();
    }
    const double distance = std::max(0.0, start_s - front - 3.0 - lane_s);
    return std::sqrt(target * target + 2.0 * deceleration * distance);
  }
};

SpeedBumpZone GetLaneSpeedBumpZone(const hdmap::LaneInfo& lane);

}  // namespace planning
}  // namespace apollo

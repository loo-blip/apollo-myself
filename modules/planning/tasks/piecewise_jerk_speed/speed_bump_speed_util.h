#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace apollo {
namespace planning {
namespace speed_bump_util {

// 与 SpeedLimit::GetSpeedLimitByS 的右侧采样语义一致，并检查整段路径，
// 防止两个时间采样点跨过窄限速区时漏检。
inline double MinSpeedLimit(
    const std::vector<std::pair<double, double>>& limits, double begin,
    double end) {
  if (limits.empty()) {
    return std::numeric_limits<double>::infinity();
  }
  if (begin > end) {
    std::swap(begin, end);
  }
  auto it = std::lower_bound(
      limits.begin(), limits.end(), begin,
      [](const std::pair<double, double>& point, double s) {
        return point.first < s;
      });
  if (it == limits.end()) {
    return limits.back().second;
  }
  double result = std::numeric_limits<double>::infinity();
  for (; it != limits.end(); ++it) {
    result = std::min(result, it->second);
    if (it->first >= end) {
      break;
    }
  }
  return result;
}

// 初始超速不能瞬间消除。以连续加速度、受限 jerk 推算恢复速度上界，
// 只允许短暂的物理过渡，随后恢复目标限速，不把整条轨迹放宽到全局速度。
inline double RecoverySpeedLimit(double initial_v, double initial_a,
                                 double target_v, double deceleration,
                                 double braking_jerk, double t) {
  deceleration = std::max(deceleration, -initial_a);
  const double ramp_time =
      std::max(0.0, (initial_a + deceleration) / braking_jerk);
  const double ramp_t = std::min(t, ramp_time);
  const double v = initial_v + initial_a * ramp_t -
                   0.5 * braking_jerk * ramp_t * ramp_t -
                   deceleration * std::max(0.0, t - ramp_time);
  return std::max(target_v, v);
}

// QP 的速度在节点间为二次曲线，极值可能不在端点。
inline double SegmentPeakSpeed(double v0, double v1, double a0, double a1,
                               double dt) {
  double peak = std::max(v0, v1);
  const double jerk = (a1 - a0) / dt;
  if (jerk < -1e-9) {
    const double t = -a0 / jerk;
    if (t > 0.0 && t < dt) {
      peak = std::max(peak, v0 + a0 * t + 0.5 * jerk * t * t);
    }
  }
  return peak;
}

// 返回 true 才能接受最终轨迹；失败时仅收紧约束，交给有次数上限的重解。
// recovery 为空表示严格限速，否则记录的是本次减速恢复的物理过渡上界。
inline bool ValidateAndTighten(
    const std::vector<std::pair<double, double>>& limits,
    const std::vector<double>& s, const std::vector<double>& v,
    const std::vector<double>& a, double dt,
    const std::vector<double>& recovery,
    std::vector<std::pair<double, double>>* bounds) {
  constexpr double kVelocityTolerance = 0.02;
  if (limits.empty() || s.size() < 2 || v.size() != s.size() ||
      a.size() != s.size() || bounds->size() != s.size() || dt <= 0.0 ||
      (!recovery.empty() && recovery.size() != s.size())) {
    return false;
  }
  for (size_t i = 0; i < s.size(); ++i) {
    if (!std::isfinite(s[i]) || !std::isfinite(v[i]) ||
        !std::isfinite(a[i]) || v[i] < -kVelocityTolerance ||
        (i > 0 && s[i] + 1e-3 < s[i - 1])) {
      return false;
    }
  }
  bool valid = true;
  for (size_t i = 1; i < s.size(); ++i) {
    double cap = MinSpeedLimit(limits, s[i - 1], s[i]);
    if (!recovery.empty()) {
      cap = std::max(cap, std::max(recovery[i - 1], recovery[i]));
    }
    if (SegmentPeakSpeed(v[i - 1], v[i], a[i - 1], a[i], dt) >
        cap + kVelocityTolerance) {
      valid = false;
      (*bounds)[i - 1].second = std::min((*bounds)[i - 1].second, cap);
      (*bounds)[i].second = std::min((*bounds)[i].second, cap);
    }
  }
  return valid;
}

}  // namespace speed_bump_util
}  // namespace planning
}  // namespace apollo

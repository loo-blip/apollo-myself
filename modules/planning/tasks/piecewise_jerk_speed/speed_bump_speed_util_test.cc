#include "modules/planning/tasks/piecewise_jerk_speed/speed_bump_speed_util.h"

#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "modules/planning/planning_base/common/speed_bump_zone.h"

namespace apollo {
namespace planning {
namespace speed_bump_util {

TEST(SpeedBumpSpeedUtilTest, ContinuousZoneIncludesGapBetweenActualBumps) {
  SpeedBumpZone zone;
  zone.Extend(186.32597392326053, 186.42597392326053);
  zone.Extend(237.06191263222001, 237.16191263222);
  // 最新录制中显示约 15 km/h 的位置也必须限制为 2.8 m/s。
  EXPECT_DOUBLE_EQ(zone.SpeedLimit(205.040470088, 3.89, 1.043, 2.8, 1.5), 2.8);
  for (double lane_s = zone.start_s - 3.89;
       lane_s <= zone.end_s + 1.043; lane_s += 0.1) {
    EXPECT_DOUBLE_EQ(zone.SpeedLimit(lane_s, 3.89, 1.043, 2.8, 1.5), 2.8);
  }
  EXPECT_TRUE(std::isinf(zone.SpeedLimit(zone.end_s + 2.044,
                                       3.89, 1.043, 2.8, 1.5)));
}

TEST(SpeedBumpSpeedUtilTest, ContinuousZoneUsesLaneCoordinatesAfterWindowMoves) {
  SpeedBumpZone zone;
  zone.Extend(186.3, 186.4);
  zone.Extend(237.0, 237.1);
  // 第一条带已落在参考线起点之后的历史区域，完整车道的区间仍然有效。
  const double reference_line_origin = 210.0;
  EXPECT_DOUBLE_EQ(zone.SpeedLimit(reference_line_origin + 10.0,
                                  3.89, 1.043, 2.8, 1.5), 2.8);
  EXPECT_GT(zone.SpeedLimit(150.0, 3.89, 1.043, 2.8, 1.5), 2.8);
}

TEST(SpeedBumpSpeedUtilTest, EmptyAndSingleBumpZones) {
  SpeedBumpZone zone;
  EXPECT_TRUE(std::isinf(zone.SpeedLimit(20.0, 3.89, 1.043, 2.8, 1.5)));
  zone.Extend(20.0, 20.1);
  EXPECT_DOUBLE_EQ(zone.SpeedLimit(20.0, 3.89, 1.043, 2.8, 1.5), 2.8);
  EXPECT_TRUE(std::isinf(zone.SpeedLimit(23.0, 3.89, 1.043, 2.8, 1.5)));
}

TEST(SpeedBumpSpeedUtilTest, MkzFrontEntryAndFullTailExitRemainLimited) {
  SpeedBumpZone zone;
  zone.Extend(186.32597392326053, 186.42597392326053);
  zone.Extend(237.06191263222001, 237.16191263222);
  constexpr double kFront = 3.89;
  constexpr double kBack = 1.043;
  // 车头进第一条带、后轴进带、车头出末条带，都仍处于连续限速区。
  for (double rear_axle_s : {zone.start_s - kFront, zone.start_s,
                            zone.end_s - kFront, zone.end_s,
                            zone.end_s + kBack}) {
    EXPECT_DOUBLE_EQ(zone.SpeedLimit(rear_axle_s, kFront, kBack, 2.8, 1.5), 2.8);
  }
  // 车尾完全离开后再保留 1 m 采样裕量，不能后轴一过带就加速。
  EXPECT_DOUBLE_EQ(zone.SpeedLimit(zone.end_s + kBack + 0.99,
                                  kFront, kBack, 2.8, 1.5), 2.8);
  EXPECT_TRUE(std::isinf(zone.SpeedLimit(zone.end_s + kBack + 1.01,
                                       kFront, kBack, 2.8, 1.5)));
  EXPECT_DOUBLE_EQ(zone.SpeedLimit(zone.start_s - kFront - 2.9,
                                  kFront, kBack, 2.8, 1.5), 2.8);
}

TEST(SpeedBumpSpeedUtilTest, MatchesRightSampleAndDoesNotLeakFutureLimit) {
  const std::vector<std::pair<double, double>> limits = {
      {0.0, 10.0}, {10.0, 10.0}, {11.0, 2.8}, {12.0, 10.0}, {50.0, 2.0}};
  EXPECT_DOUBLE_EQ(MinSpeedLimit(limits, 1.0, 2.0), 10.0);
  EXPECT_DOUBLE_EQ(MinSpeedLimit(limits, 10.1, 10.2), 2.8);
  EXPECT_DOUBLE_EQ(MinSpeedLimit(limits, 9.0, 12.0), 2.8);
  EXPECT_DOUBLE_EQ(MinSpeedLimit(limits, 51.0, 52.0), 2.0);
}

TEST(SpeedBumpSpeedUtilTest, RejectsEarlyReleaseAtOptimizedPosition) {
  // 历史日志：粗规划已经离开，优化轨迹还在 2.8 区域并加速到 3.45。
  const std::vector<std::pair<double, double>> limits = {
      {0.0, 10.0}, {11.0, 2.8}, {14.0, 2.8}, {15.0, 10.0}};
  std::vector<std::pair<double, double>> bounds(2, {0.0, 10.0});
  EXPECT_FALSE(ValidateAndTighten(limits, {12.0, 12.345}, {3.45, 3.45},
                                {0.0, 0.0}, 0.1, {}, &bounds));
  EXPECT_DOUBLE_EQ(bounds[0].second, 2.8);
  EXPECT_DOUBLE_EQ(bounds[1].second, 2.8);
}

TEST(SpeedBumpSpeedUtilTest, DetectsLimitBetweenTimeKnots) {
  const std::vector<std::pair<double, double>> limits = {
      {0.0, 10.0}, {1.0, 10.0}, {1.1, 2.8}, {1.2, 10.0}, {3.0, 10.0}};
  std::vector<std::pair<double, double>> bounds(2, {0.0, 10.0});
  EXPECT_FALSE(ValidateAndTighten(limits, {0.9, 1.3}, {4.0, 4.0},
                                {0.0, 0.0}, 0.1, {}, &bounds));
}

TEST(SpeedBumpSpeedUtilTest, ChecksInteriorVelocityPeak) {
  EXPECT_NEAR(SegmentPeakSpeed(2.8, 2.8, 1.0, -1.0, 0.1), 2.825, 1e-9);
  const std::vector<std::pair<double, double>> limits = {{0.0, 2.8}, {5.0, 2.8}};
  std::vector<std::pair<double, double>> bounds(2, {0.0, 2.8});
  EXPECT_FALSE(ValidateAndTighten(limits, {0.0, 0.28}, {2.8, 2.8},
                                {1.0, -1.0}, 0.1, {}, &bounds));
  EXPECT_TRUE(ValidateAndTighten(limits, {0.0, 0.28}, {2.8, 2.8},
                               {0.0, 0.0}, 0.1, {}, &bounds));
}

TEST(SpeedBumpSpeedUtilTest, RecoveryPreservesInitialStateAndReachesLimit) {
  EXPECT_DOUBLE_EQ(RecoverySpeedLimit(3.1, 0.0, 2.8, 1.5, 4.0, 0.0), 3.1);
  EXPECT_NEAR(RecoverySpeedLimit(3.1, 0.0, 2.8, 1.5, 4.0, 0.1), 3.08, 1e-9);
  EXPECT_DOUBLE_EQ(RecoverySpeedLimit(3.1, 0.0, 2.8, 1.5, 4.0, 2.0), 2.8);
  // 正初始加速度要用 jerk 连续收回，不能把初始速度/加速度直接清零。
  EXPECT_GT(RecoverySpeedLimit(3.1, 1.0, 2.8, 1.5, 4.0, 0.1), 3.1);
  const double ramp_time = (1.0 + 1.5) / 4.0;
  EXPECT_NEAR(RecoverySpeedLimit(5.0, 1.0, 2.8, 1.5, 4.0, ramp_time - 1e-6),
              RecoverySpeedLimit(5.0, 1.0, 2.8, 1.5, 4.0, ramp_time + 1e-6),
              4e-6);
  EXPECT_DOUBLE_EQ(RecoverySpeedLimit(3.1, -3.0, 2.8, 1.5, 4.0, 0.0), 3.1);
}

TEST(SpeedBumpSpeedUtilTest, RecoveryDoesNotAuthorizePermanentOverspeed) {
  const std::vector<std::pair<double, double>> limits = {{0.0, 2.8}, {10.0, 2.8}};
  std::vector<std::pair<double, double>> bounds(2, {0.0, 3.1});
  EXPECT_FALSE(ValidateAndTighten(limits, {3.0, 3.31}, {3.1, 3.1},
                                {0.0, 0.0}, 0.1, {2.8, 2.8}, &bounds));
  EXPECT_DOUBLE_EQ(bounds[1].second, 2.8);
}

TEST(SpeedBumpSpeedUtilTest, RejectsInvalidAndNonmonotonicTrajectory) {
  const std::vector<std::pair<double, double>> limits = {{0.0, 2.8}, {10.0, 2.8}};
  std::vector<std::pair<double, double>> bounds(2, {0.0, 2.8});
  EXPECT_FALSE(ValidateAndTighten(limits, {1.0, 0.0}, {2.0, 2.0},
                                {0.0, 0.0}, 0.1, {}, &bounds));
  EXPECT_FALSE(ValidateAndTighten(
      limits, {0.0, 0.2}, {2.0, std::numeric_limits<double>::quiet_NaN()},
      {0.0, 0.0}, 0.1, {}, &bounds));
}

}  // namespace speed_bump_util
}  // namespace planning
}  // namespace apollo

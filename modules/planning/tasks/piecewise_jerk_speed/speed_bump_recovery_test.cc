#include <array>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "modules/planning/planning_base/math/piecewise_jerk/piecewise_jerk_speed_problem.h"
#include "modules/planning/tasks/piecewise_jerk_speed/speed_bump_speed_util.h"

namespace apollo {
namespace planning {

// 用实际 OSQP 问题验证恢复上界可行，而不是只检查限速公式。
class SpeedBumpRecoveryTest : public ::testing::Test {
 protected:
  void CheckRecovery(double initial_a, double stop_s, double target_v) {
    constexpr int kKnots = 71;
    constexpr double kDt = 0.1;
    PiecewiseJerkSpeedProblem problem(kKnots, kDt, {0.0, 3.1, initial_a});
    problem.set_scale_factor({1.0, 10.0, 100.0});
    problem.set_weight_ddx(1.0);
    problem.set_weight_dddx(3.0);
    problem.set_x_bounds(0.0, stop_s);
    problem.set_dx_ref(10.0, target_v);
    problem.set_dddx_bound(-4.0, 2.0);
    std::vector<std::pair<double, double>> speed_bounds;
    std::vector<std::pair<double, double>> acceleration_bounds;
    for (int i = 0; i < kKnots; ++i) {
      speed_bounds.emplace_back(0.0, speed_bump_util::RecoverySpeedLimit(
                                        3.1, initial_a, 2.8, 1.5, 4.0, i * kDt));
      acceleration_bounds.emplace_back(-6.0,
                                        std::max(0.0, initial_a - 4.0 * i * kDt));
    }
    problem.set_dx_bounds(speed_bounds);
    problem.set_ddx_bounds(acceleration_bounds);
    ASSERT_TRUE(problem.Optimize());
    EXPECT_NEAR(problem.opt_dx().front(), 3.1, 0.01);
    EXPECT_NEAR(problem.opt_ddx().front(), initial_a, 0.01);
    for (int i = 0; i < kKnots; ++i) {
      EXPECT_LE(problem.opt_dx()[i], speed_bounds[i].second + 0.02);
      EXPECT_LE(problem.opt_x()[i], stop_s + 0.02);
      EXPECT_LE(problem.opt_ddx()[i], acceleration_bounds[i].second + 0.02);
    }
    EXPECT_LE(problem.opt_dx().back(), target_v + 0.05);
  }
};

TEST_F(SpeedBumpRecoveryTest, InitialOverspeedCanDecelerateToLimit) {
  CheckRecovery(0.0, 100.0, 2.8);
}

TEST_F(SpeedBumpRecoveryTest, PositiveInitialAccelerationRemainsContinuous) {
  CheckRecovery(1.0, 100.0, 2.8);
}

TEST_F(SpeedBumpRecoveryTest, ExistingStopWallStillConstrainsRecovery) {
  CheckRecovery(0.0, 5.0, 0.0);
}

}  // namespace planning
}  // namespace apollo

/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/
/**
 * @file construction_reverse_stage.cc
 */
#include "modules/planning/scenarios/construction/construction_reverse_stage.h"

#include <algorithm>
#include <string>
#include <vector>

#include "cyber/common/log.h"
#include "modules/planning/planning_base/common/frame.h"
#include "modules/planning/planning_base/common/util/common.h"

namespace apollo {
namespace planning {

using apollo::common::Status;
using apollo::common::TrajectoryPoint;

StageResult ConstructionReverseStage::Process(
    const TrajectoryPoint& planning_init_point, Frame* frame) {
  apollo::common::VehicleState vehicle_state =
      injector_->vehicle_state()->vehicle_state();

  // Shift into reverse gear first.
  if (vehicle_state.gear() != canbus::Chassis::GEAR_REVERSE) {
    frame->mutable_open_space_info()->set_is_on_open_space_trajectory(true);
    auto* traj_pair =
        frame->mutable_open_space_info()->mutable_publishable_trajectory_data();
    static constexpr double gear_shift_max_t = 5.0;
    static constexpr double gear_shift_unit_t = 0.1;
    for (double t = 0.0; t < gear_shift_max_t; t += gear_shift_unit_t) {
      TrajectoryPoint point;
      point.mutable_path_point()->set_x(frame->vehicle_state().x());
      point.mutable_path_point()->set_y(frame->vehicle_state().y());
      point.mutable_path_point()->set_theta(frame->vehicle_state().heading());
      point.mutable_path_point()->set_s(0.0);
      point.mutable_path_point()->set_kappa(0);
      point.set_relative_time(t);
      point.set_v(0.0);
      point.set_a(0.0);
      traj_pair->first.emplace_back(point);
    }
    traj_pair->second = apollo::canbus::Chassis::GEAR_REVERSE;
    AINFO << "Construction reverse: generating gear-shift trajectory.";
    return StageResult(StageStatusType::RUNNING);
  }

  auto& reference_line_info = frame->mutable_reference_line_info()->back();
  const auto& reference_line = reference_line_info.reference_line();
  const double adc_start_s = reference_line_info.AdcSlBoundary().start_s();

  // Latch the reverse stop point once: reverse_distance meters behind the ADC.
  if (stop_point_ == nullptr) {
    const double reverse_distance =
        GetContextAs<ConstructionContext>()->scenario_config.reverse_distance();
    const double target_s = std::max(0.0, adc_start_s - reverse_distance);
    auto ref_point = reference_line.GetReferencePoint(target_s);
    stop_point_ = std::make_shared<common::PathPoint>(ref_point.ToPathPoint(0.0));
    AINFO << "Construction reverse: stop point at s=" << target_s;
  }

  common::SLPoint sl_point;
  reference_line.XYToSL(*stop_point_, &sl_point);
  std::vector<std::string> wait_for_obstacles;
  planning::util::BuildStopDecision(
      "construction_reverse_stop", sl_point.s(), 0.1,
      StopReasonCode::STOP_REASON_STOP_SIGN, wait_for_obstacles,
      "construction reverse stop", frame,
      &(frame->mutable_reference_line_info()->front()), 10.0);

  StageResult result = ExecuteTaskOnReferenceLine(planning_init_point, frame);

  // 只有车真正倒起来过（速度曾 > 0.05），之后又停下，才允许结束；
  // 否则车还没起步就被误判成「倒完停下」而提前切到 bypass。
  if (std::fabs(vehicle_state.linear_velocity()) > 0.05) {
    has_reversed_ = true;
    stop_check_count_ = 0;
  } else if (has_reversed_) {
    ++stop_check_count_;
  }
  if (stop_check_count_ > 5) {
    AINFO << "Construction reverse finished.";
    return FinishStage();
  }
  return result.SetStageStatus(StageStatusType::RUNNING);
}

StageResult ConstructionReverseStage::FinishStage() {
  next_stage_ = "AFTER_REVERSE_BYPASS";
  stop_point_ = nullptr;
  stop_check_count_ = 0;
  has_reversed_ = false;
  return StageResult(StageStatusType::FINISHED);
}

}  // namespace planning
}  // namespace apollo

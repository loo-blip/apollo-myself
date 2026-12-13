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
 * @file construction_after_reverse_bypass_stage.cc
 */
#include "modules/planning/scenarios/construction/construction_after_reverse_bypass_stage.h"

#include "cyber/common/log.h"
#include "modules/planning/planning_base/common/frame.h"
#include "modules/planning/planning_base/common/reference_line_info.h"

namespace apollo {
namespace planning {

namespace {
// Lane_1711 参考线（l=0 在第三车道）：先进入第一车道（l>6.0），
// 再回到第二车道（l<5.5）才退出，避免退出太早导致后续撞障碍物。
constexpr double kReturnedToLane1Threshold = 6.0;
constexpr double kReachedLane2Threshold = 5.5;
// 连续 N 帧满足退出条件才退出（抗抖动）。
constexpr int kExitHysteresisFrames = 5;
}  // namespace

StageResult ConstructionAfterReverseBypassStage::Process(
    const common::TrajectoryPoint& planning_init_point, Frame* frame) {
  if (frame->reference_line_info().empty()) {
    return FinishScenario();
  }

  // 跑任务（lane_borrow_path 用 force_borrow + force_left_borrow 向左借两条）。
  StageResult result = LaneFollowStage::Process(planning_init_point, frame);

  const auto& front_rli = frame->reference_line_info().front();
  const double ego_l = (front_rli.AdcSlBoundary().start_l() +
                        front_rli.AdcSlBoundary().end_l()) / 2.0;
  const double adc_end_s = front_rli.AdcSlBoundary().end_s();
  const bool ref_is_lane3 =
      injector_->planning_context()
          ->planning_status()
          .path_decider()
          .construction_ref_lane_index() == 2;

  if (ref_is_lane3) {
    // Lane_1711：先经过第一车道（l>6.0），再回到第二车道（l<5.5）才退出，
    // 避免一进第一车道就退、导致后面 BYPASS 向右借道时撞障碍物。
    if (ego_l > kReturnedToLane1Threshold) {
      passed_lane1_ = true;
    }
    if (passed_lane1_ && ego_l < kReachedLane2Threshold) {
      if (++returned_count_ >= kExitHysteresisFrames) {
        AINFO << "After-reverse-bypass: passed lane 1 and back to lane 2, "
                 "exiting.";
        injector_->planning_context()->mutable_planning_status()
            ->mutable_path_decider()->set_is_in_path_lane_borrow_scenario(false);
        injector_->planning_context()->mutable_planning_status()
            ->mutable_path_decider()->set_construction_reverse_done(true);
        injector_->planning_context()->mutable_planning_status()
            ->mutable_path_decider()->set_construction_reverse_exit_s(adc_end_s);
        return FinishScenario();
      }
    } else {
      returned_count_ = 0;
    }
  } else {
    // Lane_1707：保持原逻辑（l>6.0 退出）。
    if (ego_l > kReturnedToLane1Threshold) {
      if (++returned_count_ >= kExitHysteresisFrames) {
        AINFO << "After-reverse-bypass: returned to lane 1, exiting scenario.";
        injector_->planning_context()->mutable_planning_status()
            ->mutable_path_decider()->set_is_in_path_lane_borrow_scenario(false);
        injector_->planning_context()->mutable_planning_status()
            ->mutable_path_decider()->set_construction_reverse_done(true);
        injector_->planning_context()->mutable_planning_status()
            ->mutable_path_decider()->set_construction_reverse_exit_s(adc_end_s);
        return FinishScenario();
      }
    } else {
      returned_count_ = 0;
    }
  }

  return result;
}

}  // namespace planning
}  // namespace apollo

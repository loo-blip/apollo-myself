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
 * @file construction_bypass_stage.cc
 */
#include "modules/planning/scenarios/construction/construction_bypass_stage.h"

#include "cyber/common/log.h"
#include "modules/planning/planning_base/common/frame.h"
#include "modules/planning/planning_base/common/reference_line_info.h"
#include "modules/planning/scenarios/construction/construction_scenario.h"
#include "modules/planning/scenarios/construction/context.h"

namespace apollo {
namespace planning {

namespace {
// Construction zone speed limit: 30 km/h = 8.33 m/s.
constexpr double kConstructionSpeedLimit = 8.33;
// Consecutive frames without dense cones before exiting the scenario.
constexpr int kExitHysteresisFrames = 10;
// 限定条件：主车走到第二车道最深处（l <= -3.24）才触发借道到第三车道。
constexpr double kBorrowToLane3Threshold = -3.24;
// 限定条件：主车已到第三车道深处（l <= -7.15，实测最深约 -7.19），开始返回第一车道，
// 之后只把第一车道锥桶改左绕。锁存：置位后不随 ego_l 回升而复位。
constexpr double kReturnToLane1Threshold = -7.15;
// 退出条件：主车已回到第一车道（ego_l > -1.0）才允许切回 lanefollow，避免提前退出。
constexpr double kReturnedToLane1Threshold = -1.0;
}  // namespace

StageResult ConstructionBypassStage::Process(
    const common::TrajectoryPoint& planning_init_point, Frame* frame) {
  if (frame->reference_line_info().empty()) {
    return FinishScenario();
  }

  auto* context = GetContextAs<ConstructionContext>();

  // Cap speed at 30 km/h while inside the construction zone. The limit is only
  // added in this stage, so it disappears automatically once the scenario
  // exits back to LANE_FOLLOW.
  for (auto& reference_line_info : *frame->mutable_reference_line_info()) {
    auto* reference_line = reference_line_info.mutable_reference_line();
    reference_line->AddSpeedLimit(0.0, reference_line->Length(),
                                  kConstructionSpeedLimit);
  }

  // 限定条件：主车走到第二车道最深处（l <= -3.24）才触发借道。
  const auto& front_rli = frame->reference_line_info().front();
  // 参考线在第三车道（ref_lane_index==2）时 l 方向与第一车道相反，取反后复用
  // 第一车道的同一套阈值（位置点按对应的算）。
  const bool ref_is_lane3 =
      injector_->planning_context()
          ->planning_status()
          .path_decider()
          .construction_ref_lane_index() == 2;
  const double l_sign = ref_is_lane3 ? -1.0 : 1.0;
  const double ego_l =
      l_sign * (front_rli.AdcSlBoundary().start_l() +
                front_rli.AdcSlBoundary().end_l()) / 2.0;

  auto* path_decider_status = injector_->planning_context()
                                  ->mutable_planning_status()
                                  ->mutable_path_decider();

  // 主车已到第三车道深处 → 锁存「返回第一车道」状态，之后借道 nudge 全改左绕。
  if (ego_l <= kReturnToLane1Threshold) {
    path_decider_status->set_construction_return_to_lane1(true);
    AINFO << "Construction return-to-lane1 latched: ego_l=" << ego_l;
  }

  if (ego_l <= kBorrowToLane3Threshold) {
    const std::string blocking_cone_id =
        ConstructionScenario::FindNearestConeAhead(*frame);
    if (!blocking_cone_id.empty()) {
      path_decider_status->set_front_static_obstacle_id(blocking_cone_id);
      path_decider_status->set_front_static_obstacle_cycle_counter(1);
      AINFO << "Borrow triggered: ego_l=" << ego_l
            << ", cone=" << blocking_cone_id;
    }
  } else {
    path_decider_status->set_front_static_obstacle_cycle_counter(0);
  }

  StageResult result = LaneFollowStage::Process(planning_init_point, frame);

  // Exit once the dense cones are gone AND the ego has returned to lane 1
  // (with hysteresis to resist cone flicker from perception). Requiring the
  // ego to be back in lane 1 prevents switching to LANE_FOLLOW too early while
  // the ego is still in lane 2/3.
  if (!ConstructionScenario::HasDenseConesAhead(
          *frame, context->scenario_config) &&
      ego_l > kReturnedToLane1Threshold) {
    if (++no_cone_count_ >= kExitHysteresisFrames) {
      AINFO << "Construction zone passed, exiting scenario.";
      path_decider_status->set_construction_return_to_lane1(false);
      return FinishScenario();
    }
  } else {
    no_cone_count_ = 0;
  }

  return result;
}

}  // namespace planning
}  // namespace apollo

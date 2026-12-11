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
  const double ego_l = (front_rli.AdcSlBoundary().start_l() +
                        front_rli.AdcSlBoundary().end_l()) / 2.0;

  auto* path_decider_status = injector_->planning_context()
                                  ->mutable_planning_status()
                                  ->mutable_path_decider();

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

  // Exit once the dense cones are gone (with hysteresis to resist cone
  // flicker from perception).
  if (!ConstructionScenario::HasDenseConesAhead(
          *frame, context->scenario_config)) {
    if (++no_cone_count_ >= kExitHysteresisFrames) {
      AINFO << "Construction zone passed, exiting scenario.";
      return FinishScenario();
    }
  } else {
    no_cone_count_ = 0;
  }

  return result;
}

}  // namespace planning
}  // namespace apollo

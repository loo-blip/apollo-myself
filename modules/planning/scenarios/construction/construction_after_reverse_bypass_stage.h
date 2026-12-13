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
 * @file construction_after_reverse_bypass_stage.h
 */
#pragma once

#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/planning/planning_interface_base/scenario_base/stage.h"
#include "modules/planning/scenarios/lane_follow/lane_follow_stage.h"

namespace apollo {
namespace planning {

// Runs after the reverse stage: borrows LEFT two lanes back to the first lane
// (Lane_1707), then exits the scenario once the ego has returned to lane 1.
class ConstructionAfterReverseBypassStage : public LaneFollowStage {
 public:
  StageResult Process(const common::TrajectoryPoint& planning_init_point,
                      Frame* frame) override;

 private:
  int returned_count_ = 0;
  bool passed_lane1_ = false;
};

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(
    apollo::planning::ConstructionAfterReverseBypassStage, Stage)

}  // namespace planning
}  // namespace apollo

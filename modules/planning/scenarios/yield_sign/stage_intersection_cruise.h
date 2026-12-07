/******************************************************************************
 * Copyright 2018 The Apollo Authors. All Rights Reserved.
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
 * @file stage_intersection_cruise.h
 * 赛题四 U 型弯：CREEP 之后增加的过弯巡航阶段，软限速慢速走完掉头，
 * 而不是 CREEP 一结束就直接回 LANE_FOLLOW（过早恢复避让会卡死）。
 **/

#pragma once

#include <string>

#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/planning/planning_interface_base/scenario_base/base_stage_cruise.h"

namespace apollo {
namespace planning {

class YieldSignStageIntersectionCruise : public BaseStageCruise {
 public:
  StageResult Process(const common::TrajectoryPoint& planning_init_point,
                      Frame* frame) override;

 private:
  StageResult FinishStage();

  hdmap::PathOverlap* GetTrafficSignOverlap(
      const ReferenceLineInfo& reference_line_info,
      const PlanningContext* context) const override;
};

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(
    apollo::planning::YieldSignStageIntersectionCruise, Stage)

}  // namespace planning
}  // namespace apollo

/******************************************************************************
 * Copyright 2019 The Apollo Authors. All Rights Reserved.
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
 * @file
 **/

#pragma once

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "modules/common_msgs/planning_msgs/planning.pb.h"
#include "modules/planning/scenarios/yield_sign/proto/yield_sign.pb.h"
#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/common/util/factory.h"
#include "modules/map/hdmap/hdmap.h"
#include "modules/planning/planning_interface_base/scenario_base/scenario.h"

namespace apollo {
namespace planning {

// stage context
struct YieldSignContext : public ScenarioContext {
  ScenarioYieldSignConfig scenario_config;
  std::vector<std::string> current_yield_sign_overlap_ids;
  double creep_start_time = 0.0;
  double creep_init_heading = 0.0;  // 进入 CREEP 时的车航向，判断掉头转过 45°
  bool creep_heading_inited = false;
  double creep_t_cross = 0.0;       // CREEP 上一帧的横穿耗时
  double cruise_start_time = 0.0;  // cruise 阶段开始时间，用于汇入车流的等待衰减
  double cruise_t_cross = 0.0;     // 上一帧的横穿耗时（轨迹 time duration）
  double cruise_init_heading = 0.0;  // 进入 cruise 时的车航向，判断掉头转过 45°
  bool cruise_heading_inited = false;  // 是否已记录初始航向
};

class YieldSignScenario : public Scenario {
 public:
  bool Init(std::shared_ptr<DependencyInjector> injector,
            const std::string& name) override;

  /**
   * @brief Get the scenario context.
   */
  YieldSignContext* GetContext() override { return &context_; }

  bool IsTransferable(const Scenario* const other_scenario,
                      const Frame& frame) override;

  bool Exit(Frame* frame) override;

  bool Enter(Frame* frame) override;

 private:
  bool init_ = false;
  YieldSignContext context_;
};

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::planning::YieldSignScenario,
                                     Scenario)

}  // namespace planning
}  // namespace apollo

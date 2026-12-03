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
 * @file lane_change_speed_limit.h
 * @brief 变道区限速规则：变道期间把参考线限速压到配置值。
 *        判定用 ChangeLaneStatus 状态机 + IsChangeLanePath() 兜底首帧，
 *        不持有任何跨帧状态，不修改任何全局变量。
 **/

#pragma once

#include <memory>
#include <string>

#include "modules/planning/planning_base/common/planning_context.h"
#include "modules/planning/planning_interface_base/traffic_rules_base/traffic_rule.h"
#include "modules/planning/traffic_rules/lane_change_speed_limit/lane_change_speed_limit.pb.h"

namespace apollo {
namespace planning {

class LaneChangeSpeedLimit : public TrafficRule {
 public:
  bool Init(const std::string& name,
            const std::shared_ptr<DependencyInjector>& injector) override;
  virtual ~LaneChangeSpeedLimit() = default;

  common::Status ApplyRule(
      Frame* const frame,
      ReferenceLineInfo* const reference_line_info) override;

  // 无跨帧状态，Reset 什么都不用做。
  void Reset() override {}

 private:
  bool IsInLaneChange(
      const ReferenceLineInfo* const reference_line_info) const;

  LaneChangeSpeedLimitConfig config_;
};

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::planning::LaneChangeSpeedLimit,
                                     TrafficRule)

}  // namespace planning
}  // namespace apollo

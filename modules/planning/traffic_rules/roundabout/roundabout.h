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
 * @file
 **/

#pragma once

#include <memory>
#include <string>

#include "modules/planning/traffic_rules/roundabout/proto/roundabout.pb.h"

#include "modules/planning/planning_base/common/planning_context.h"
#include "modules/planning/planning_interface_base/traffic_rules_base/traffic_rule.h"

namespace apollo {
namespace planning {

class Roundabout : public TrafficRule {
 public:
  bool Init(const std::string& name,
            const std::shared_ptr<DependencyInjector>& injector) override;
  virtual ~Roundabout() = default;
  common::Status ApplyRule(Frame* const frame,
                           ReferenceLineInfo* const reference_line_info);
  void Reset() override {}

 private:
  bool FindRoundabout(ReferenceLineInfo* const reference_line_info);
  bool IsRoundaboutLane(const std::string& lane_id) const;
  // Mark the moving in-circle vehicles as ignored so the ego does not wait
  // forever for the continuous traffic; the low approach speed keeps it safe.
  void IgnoreDynamicObstacles(ReferenceLineInfo* const reference_line_info);

 private:
  RoundaboutConfig config_;
  double roundabout_entry_s_ = -1.0;
  double roundabout_exit_s_ = -1.0;
};

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::planning::Roundabout, TrafficRule)

}  // namespace planning
}  // namespace apollo

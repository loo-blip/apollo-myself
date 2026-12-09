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

#include "modules/planning/traffic_rules/roundabout/roundabout.h"

#include "modules/planning/planning_base/common/frame.h"

namespace apollo {
namespace planning {

using apollo::common::Status;

bool Roundabout::Init(const std::string& name,
                      const std::shared_ptr<DependencyInjector>& injector) {
  if (!TrafficRule::Init(name, injector)) {
    return false;
  }
  // Load the config this task.
  return TrafficRule::LoadConfig<RoundaboutConfig>(&config_);
}

Status Roundabout::ApplyRule(Frame* const frame,
                             ReferenceLineInfo* const reference_line_info) {
  CHECK_NOTNULL(frame);
  CHECK_NOTNULL(reference_line_info);

  if (!config_.enabled()) {
    return Status::OK();
  }

  // The roundabout is a plain-lane ring (no junction overlap), so detect it by
  // the lane ids of the circle instead of a junction/sign overlap.
  if (!FindRoundabout(reference_line_info)) {
    return Status::OK();
  }

  const double entry_s = roundabout_entry_s_;
  const double exit_s = roundabout_exit_s_;

  if (entry_s < 0.0 || exit_s <= entry_s) {
    AWARN << "Roundabout detected but entry/exit s is invalid: entry_s["
          << entry_s << "] exit_s[" << exit_s << "]";
    return Status::OK();
  }

  auto* reference_line = reference_line_info->mutable_reference_line();

  // Decelerate on the approach before the roundabout entry.
  const double approach_start = std::max(0.0, entry_s - config_.approach_distance());
  reference_line->AddSpeedLimit(approach_start, entry_s, config_.approach_speed());

  // Cap the speed while circulating inside the roundabout (30 km/h).
  reference_line->AddSpeedLimit(entry_s, exit_s, config_.in_roundabout_speed());

  // Decelerate before the roundabout exit. The speed is free to recover after
  // exit_s, so no limit is added past the exit.
  const double exit_start = std::max(entry_s, exit_s - config_.exit_distance());
  reference_line->AddSpeedLimit(exit_start, exit_s, config_.exit_speed());

  // Do not yield to the continuous in-circle traffic: the ego follows the
  // reference line and the low approach speed keeps it safe.
  IgnoreDynamicObstacles(reference_line_info);

  AINFO << "Roundabout rule: entry_s[" << entry_s << "] exit_s[" << exit_s
        << "] approach[" << approach_start << "," << entry_s << "]@"
        << config_.approach_speed() << " circle[" << entry_s << "," << exit_s
        << "]@" << config_.in_roundabout_speed() << " exit[" << exit_start
        << "," << exit_s << "]@" << config_.exit_speed();
  return Status::OK();
}

bool Roundabout::FindRoundabout(
    ReferenceLineInfo* const reference_line_info) {
  CHECK_NOTNULL(reference_line_info);

  roundabout_entry_s_ = -1.0;
  roundabout_exit_s_ = -1.0;

  // Walk the routing lane segments and accumulate the route s. A lane segment
  // spans [route_s, route_s + (end_s - start_s)] along the reference line.
  double route_s = 0.0;
  bool inside = false;
  for (const auto& seg : reference_line_info->Lanes()) {
    const double seg_start = route_s;
    route_s += seg.end_s - seg.start_s;
    const bool is_roundabout = IsRoundaboutLane(seg.lane->id().id());
    if (is_roundabout && !inside) {
      inside = true;
      roundabout_entry_s_ = seg_start;
    } else if (!is_roundabout && inside) {
      roundabout_exit_s_ = seg_start;
      break;
    }
  }

  if (inside && roundabout_exit_s_ < 0.0) {
    roundabout_exit_s_ = route_s;
  }

  return roundabout_entry_s_ >= 0.0;
}

bool Roundabout::IsRoundaboutLane(const std::string& lane_id) const {
  for (const auto& id : config_.roundabout_lane_id()) {
    if (lane_id == id) {
      return true;
    }
  }
  return false;
}

void Roundabout::IgnoreDynamicObstacles(
    ReferenceLineInfo* const reference_line_info) {
  auto* path_decision = reference_line_info->path_decision();
  ObjectDecisionType ignore;
  ignore.mutable_ignore();
  for (const auto* obstacle : path_decision->obstacles().Items()) {
    if (obstacle->IsStatic()) {
      continue;
    }
    path_decision->AddLongitudinalDecision("roundabout/no-wait",
                                           obstacle->Id(), ignore);
    path_decision->AddLateralDecision("roundabout/no-wait",
                                      obstacle->Id(), ignore);
  }
}

}  // namespace planning
}  // namespace apollo

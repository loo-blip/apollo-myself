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
 * @file construction_scenario.cc
 */
#include "modules/planning/scenarios/construction/construction_scenario.h"

#include <algorithm>

#include "cyber/common/log.h"
#include "modules/common_msgs/perception_msgs/perception_obstacle.pb.h"

namespace apollo {
namespace planning {

using apollo::perception::PerceptionObstacle;

namespace {
// Half-width around the reference line within which a cone is considered to
// block the ego's lane. Cones further sideways are ignored as blocking
// obstacles.
constexpr double kLaneBlockingHalfWidth = 2.0;
}  // namespace

bool ConstructionScenario::Init(std::shared_ptr<DependencyInjector> injector,
                                const std::string& name) {
  if (!Scenario::Init(injector, name)) {
    AERROR << "failed to init scenario " << Name();
    return false;
  }
  if (!Scenario::LoadConfig<ScenarioConstructionConfig>(
          &context_.scenario_config)) {
    AERROR << "fail to get config of scenario " << Name();
    return false;
  }
  return true;
}

bool ConstructionScenario::HasDenseConesAhead(
    const Frame& frame, const ScenarioConstructionConfig& config) {
  if (frame.reference_line_info().empty()) {
    return false;
  }
  const auto& reference_line_info = frame.reference_line_info().front();
  const double adc_end_s = reference_line_info.AdcSlBoundary().end_s();
  const double lookahead = config.lookahead_distance();

  double min_l = 1e9;
  double max_l = -1e9;
  int cone_count = 0;
  for (const auto* obstacle :
       reference_line_info.path_decision().obstacles().Items()) {
    if (obstacle == nullptr || !obstacle->IsStatic() || obstacle->IsVirtual()) {
      continue;
    }
    const auto obstacle_type = obstacle->Perception().type();
    if (obstacle_type != PerceptionObstacle::UNKNOWN &&
        obstacle_type != PerceptionObstacle::UNKNOWN_UNMOVABLE) {
      continue;
    }
    const auto& sl = obstacle->PerceptionSLBoundary();
    if (sl.end_s() < adc_end_s) {
      continue;  // behind the ego
    }
    if (sl.start_s() - adc_end_s > lookahead) {
      continue;  // too far ahead
    }
    ++cone_count;
    min_l = std::min(min_l, sl.start_l());
    max_l = std::max(max_l, sl.end_l());
  }

  if (cone_count < config.min_cone_count()) {
    return false;
  }
  return (max_l - min_l) >= config.min_lateral_span();
}

bool ConstructionScenario::IsTransferable(const Scenario* other_scenario,
                                          const Frame& frame) {
  if (!frame.local_view().planning_command->has_lane_follow_command()) {
    return false;
  }
  if (frame.reference_line_info().empty() ||
      frame.reference_line_info().size() > 1) {
    return false;
  }
  return HasDenseConesAhead(frame, context_.scenario_config);
}

std::string ConstructionScenario::FindNearestConeAhead(const Frame& frame) {
  if (frame.reference_line_info().empty()) {
    return "";
  }
  const auto& reference_line_info = frame.reference_line_info().front();
  const double adc_end_s = reference_line_info.AdcSlBoundary().end_s();

  std::string nearest_id = "";
  double nearest_s = 1e9;
  for (const auto* obstacle :
       reference_line_info.path_decision().obstacles().Items()) {
    if (obstacle == nullptr || !obstacle->IsStatic() || obstacle->IsVirtual()) {
      continue;
    }
    const auto obstacle_type = obstacle->Perception().type();
    if (obstacle_type != PerceptionObstacle::UNKNOWN &&
        obstacle_type != PerceptionObstacle::UNKNOWN_UNMOVABLE) {
      continue;
    }
    const auto& sl = obstacle->PerceptionSLBoundary();
    if (sl.end_s() < adc_end_s) {
      continue;
    }
    // Only consider cones that overlap the ego's lane (i.e. actually block the
    // path), not cones far off to the side (e.g. l < -2 in this scene).
    if (sl.start_l() > kLaneBlockingHalfWidth ||
        sl.end_l() < -kLaneBlockingHalfWidth) {
      continue;
    }
    if (sl.start_s() < nearest_s) {
      nearest_s = sl.start_s();
      nearest_id = obstacle->Id();
    }
  }
  return nearest_id;
}

bool ConstructionScenario::NeedReverse(const Frame& frame) {
  if (frame.reference_line_info().empty()) {
    return false;
  }
  const auto& reference_line_info = frame.reference_line_info().front();
  const double adc_end_s = reference_line_info.AdcSlBoundary().end_s();

  const std::string nearest_id = FindNearestConeAhead(frame);
  if (nearest_id.empty()) {
    return false;
  }
  const Obstacle* nearest_cone =
      reference_line_info.path_decision().Find(nearest_id);
  if (nearest_cone == nullptr) {
    return false;
  }
  return (nearest_cone->PerceptionSLBoundary().start_s() - adc_end_s) <
         context_.scenario_config.reverse_trigger_distance();
}

ScenarioResult ConstructionScenario::Process(
    const common::TrajectoryPoint& planning_init_point, Frame* frame) {
  // Judge the reverse need exactly once, at scenario entry. After the first
  // Process call current_stage_ is non-null, so this never runs again.
  if (current_stage_ == nullptr) {
    context_.reverse_needed = NeedReverse(*frame);
    const std::string first_stage = context_.reverse_needed
                                        ? "CONSTRUCTION_REVERSE"
                                        : "CONSTRUCTION_BYPASS";
    auto it = stage_pipeline_map_.find(first_stage);
    if (it == stage_pipeline_map_.end()) {
      AERROR << "Failed to find config for stage: " << first_stage;
      scenario_result_.SetStageResult(StageStatusType::ERROR);
      return scenario_result_;
    }
    current_stage_ = CreateStage(*it->second);
    if (current_stage_ == nullptr) {
      AERROR << "Create stage " << first_stage << " failed!";
      scenario_result_.SetStageResult(StageStatusType::ERROR);
      return scenario_result_;
    }
    AINFO << "Construction scenario starts at stage: " << first_stage
          << " (reverse_needed=" << context_.reverse_needed << ")";
  }
  return Scenario::Process(planning_init_point, frame);
}

}  // namespace planning
}  // namespace apollo

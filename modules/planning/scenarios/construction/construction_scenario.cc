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
// 施工场景隔离条件「每个车道都有锥桶」的三车道 l 区间（参考线在第一车道中心
// l=0，负 l 朝第三车道，车道宽 3.5m，中心在 0/-3.5/-7，不靠车道 ID 识别）。
constexpr double kLane1MinL = -1.75;
constexpr double kLane1MaxL = 1.75;
constexpr double kLane2MinL = -5.25;
constexpr double kLane2MaxL = -1.75;
constexpr double kLane3MinL = -8.75;
constexpr double kLane3MaxL = -5.25;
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
  // 隔离条件之一「每个车道都有锥桶」：按 l 区间分三条车道（不靠车道 ID）。
  bool lane1_has_cone = false;  // 第一车道
  bool lane2_has_cone = false;  // 第二车道
  bool lane3_has_cone = false;  // 第三车道（参考线所在）
  // 参考线在第几车道决定 l 方向。车道区间常量（kLane1/2/3）是按「第一车道参考线、
  // 负 l 朝第三车道」写的。用左右 forward 邻居判断，不靠车道 ID：
  // 第一车道（最左）→ 常量本来就匹配，l 不取反；第三车道（最右）→ l 取反。
  double l_sign = 1.0;  // 默认第一车道：常量就是负 l，不取反
  const auto& lanes = reference_line_info.Lanes();
  if (!lanes.empty()) {
    const auto& lane = lanes.front().lane->lane();
    const bool has_left = lane.left_neighbor_forward_lane_id_size() > 0;
    const bool has_right = lane.right_neighbor_forward_lane_id_size() > 0;
    if (!has_left && has_right) {
      l_sign = 1.0;  // 第一车道（最左），负 l 朝第三车道，常量匹配不取反
    } else if (has_left && !has_right) {
      l_sign = -1.0;  // 第三车道（最右），正 l 要取反成负 l 才能匹配常量
    }
  }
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
    const double obs_l = l_sign * (sl.start_l() + sl.end_l()) / 2.0;
    if (obs_l >= kLane3MinL && obs_l <= kLane3MaxL) {
      lane3_has_cone = true;
    } else if (obs_l >= kLane2MinL && obs_l <= kLane2MaxL) {
      lane2_has_cone = true;
    } else if (obs_l >= kLane1MinL && obs_l <= kLane1MaxL) {
      lane1_has_cone = true;
    }
  }

  // 隔离条件三合一：锥桶密集（总数）+ 多车道（横向跨度）+ 每个车道都有锥桶。
  if (cone_count < config.min_cone_count()) {
    return false;
  }
  if (max_l - min_l < config.min_lateral_span()) {
    return false;
  }
  if (!lane1_has_cone || !lane2_has_cone || !lane3_has_cone) {
    return false;
  }
  return true;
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
  // 已经跑完倒车流程（CONSTRUCTION_REVERSE -> AFTER_REVERSE_BYPASS），
  // 场景重新进入时不再倒车。
  if (injector_->planning_context()
          ->planning_status()
          .path_decider()
          .construction_reverse_done()) {
    return false;
  }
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
    // 进场时判断参考线在第几车道（0=最左/第一车道, 1=中间/第二车道,
    // 2=最右/第三车道）。用左/右 forward 邻居判断位置，不依赖车道 ID（换系统会变）。
    int ref_lane_index = -1;
    const auto& front_rli = frame->reference_line_info().front();
    const auto& lanes = front_rli.Lanes();
    if (!lanes.empty()) {
      const auto& lane = lanes.front().lane->lane();
      const bool has_left = lane.left_neighbor_forward_lane_id_size() > 0;
      const bool has_right = lane.right_neighbor_forward_lane_id_size() > 0;
      if (!has_left && has_right) {
        ref_lane_index = 0;
      } else if (has_left && has_right) {
        ref_lane_index = 1;
      } else if (has_left && !has_right) {
        ref_lane_index = 2;
      }
    }
    injector_->planning_context()
        ->mutable_planning_status()
        ->mutable_path_decider()
        ->set_construction_ref_lane_index(ref_lane_index);
    AINFO << "Construction ref_lane_index=" << ref_lane_index;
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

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
 * @file
 **/
#include "modules/planning/scenarios/yield_sign/stage_creep.h"

#include <string>

#include "modules/common_msgs/perception_msgs/perception_obstacle.pb.h"
#include "modules/common_msgs/planning_msgs/decision.pb.h"
#include "cyber/common/log.h"
#include "cyber/time/clock.h"
#include "modules/common/vehicle_state/vehicle_state_provider.h"
#include "modules/map/pnc_map/path.h"
#include "modules/planning/planning_base/common/frame.h"
#include "modules/planning/planning_base/common/path_decision.h"
#include "modules/planning/planning_base/common/planning_context.h"
#include "modules/planning/planning_base/common/speed_profile_generator.h"
#include "modules/planning/planning_base/common/util/common.h"
#include "modules/planning/planning_base/common/util/util.h"

namespace apollo {
namespace planning {

using apollo::common::TrajectoryPoint;
using apollo::cyber::Clock;
using apollo::hdmap::PathOverlap;

bool YieldSignStageCreep::Init(
    const StagePipeline& config,
    const std::shared_ptr<DependencyInjector>& injector,
    const std::string& config_dir, void* context) {
  CHECK_NOTNULL(context);
  bool ret = Stage::Init(config, injector, config_dir, context);
  if (!ret) {
    AERROR << Name() << "init failed!";
    return false;
  }
  return ret;
}

StageResult YieldSignStageCreep::Process(
    const TrajectoryPoint& planning_init_point, Frame* frame) {
  ADEBUG << "stage: Creep";
  CHECK_NOTNULL(frame);

  auto scenario_context = GetContextAs<YieldSignContext>();
  scenario_config_.CopyFrom(scenario_context->scenario_config);

  if (!pipeline_config_.enabled()) {
    return FinishStage();
  }

  // 赛题四 U 型弯：CREEP 阶段处理障碍物。
  // 1) 对向来车(VEHICLE)：只纵向 ignore（移除 STOP，不停车），保留横向 nudge
  //    绕行（掉头时不撞对向车）。
  // 2) 静态锥桶/路障(UNKNOWN/UNKNOWN_UNMOVABLE)：只纵向 ignore，移除 STOP，
  //    保留横向 nudge 绕行。
  for (auto& reference_line_info : *frame->mutable_reference_line_info()) {
    auto* path_decision = reference_line_info.path_decision();
    if (path_decision == nullptr) {
      continue;
    }
    ObjectDecisionType ignore_decision;
    ignore_decision.mutable_ignore();
    for (const auto* obstacle : path_decision->obstacles().Items()) {
      if (obstacle == nullptr || obstacle->IsVirtual()) {
        continue;
      }
      const auto type = obstacle->Perception().type();
      if (type == apollo::perception::PerceptionObstacle::VEHICLE) {
        path_decision->AddLongitudinalDecision("yield_creep_ignore_vehicle",
                                               obstacle->Id(), ignore_decision);
      } else if (type == apollo::perception::PerceptionObstacle::UNKNOWN ||
                 type ==
                     apollo::perception::PerceptionObstacle::UNKNOWN_UNMOVABLE) {
        path_decision->AddLongitudinalDecision("yield_creep_ignore_static",
                                               obstacle->Id(), ignore_decision);
      }
    }
  }

  // 安全逻辑：车掉头转过 45° 后，对向车（动态 UNKNOWN）在前方 D_safe 内 → 就地停观察。
  // 对向车距离 > D_safe → 继续掉头。
  if (!scenario_context->creep_heading_inited) {
    scenario_context->creep_init_heading =
        planning_init_point.path_point().theta();
    scenario_context->creep_heading_inited = true;
  }
  const double creep_wait_time =
      Clock::NowInSeconds() - scenario_context->creep_start_time;
  double t_buffer = 2.0;
  if (creep_wait_time >= 10.0) {
    t_buffer = 0.8;
  } else if (creep_wait_time >= 5.0) {
    t_buffer = 1.2;
  }
  double t_cross = scenario_context->creep_t_cross;
  if (t_cross <= 0.0) {
    t_cross = 20.0 / std::max(planning_init_point.v(), 1.0);
  }
  static constexpr double kPi = 3.141592653589793;
  double heading_diff =
      std::fabs(planning_init_point.path_point().theta() -
                scenario_context->creep_init_heading);
  if (heading_diff > kPi) {
    heading_diff = 2.0 * kPi - heading_diff;
  }
  const bool turned_45_deg = heading_diff >= kPi / 4.0;

  bool should_wait = false;
  const auto& front_rli = frame->reference_line_info().front();
  const double adc_s = front_rli.AdcSlBoundary().end_s();
  for (const auto* obstacle :
       front_rli.path_decision().obstacles().Items()) {
    if (obstacle == nullptr || obstacle->IsVirtual()) {
      continue;
    }
    const auto type = obstacle->Perception().type();
    if (type != apollo::perception::PerceptionObstacle::UNKNOWN &&
        type != apollo::perception::PerceptionObstacle::UNKNOWN_UNMOVABLE) {
      continue;
    }
    if (obstacle->IsStatic()) {
      continue;
    }
    const double v_opp = obstacle->speed();
    const double d_safe = v_opp * (t_cross + t_buffer);
    const double obs_s = obstacle->PerceptionSLBoundary().start_s();
    if (obs_s > adc_s && obs_s - adc_s <= d_safe) {
      should_wait = true;
      break;
    }
  }
  if (turned_45_deg && should_wait) {
    auto& rli = frame->mutable_reference_line_info()->front();
    std::vector<std::string> wait_for_obstacles;
    util::BuildStopDecision("yield_creep_wait", adc_s, 0.5,
                            StopReasonCode::STOP_REASON_YIELD_SIGN,
                            wait_for_obstacles, "yield_creep", frame, &rli);
  }

  // Run creep decider：只在摆正前蠕行（慢速掉头）。摆正后安全时加速通过、
  // 不安全时停观察（已在上面 BuildStopDecision），都不再蠕行。
  if (!turned_45_deg) {
    for (auto& reference_line_info : *frame->mutable_reference_line_info()) {
      if (!reference_line_info.IsDrivable()) {
        AERROR << "The generated path is not drivable";
        break;
      }

      const auto ret = ProcessCreep(frame, &reference_line_info);
      if (!ret.ok()) {
        AERROR << "Failed to run CreepDecider ], Error message: "
               << ret.error_message();
        break;
      }
    }
  }

  StageResult result = ExecuteTaskOnReferenceLine(planning_init_point, frame);
  if (result.HasError()) {
    AERROR << "YieldSignStageCreep planning error";
  }
  // 更新横穿耗时：用当帧轨迹的 time duration。
  const auto& traj = frame->reference_line_info().front().trajectory();
  if (traj.size() >= 2) {
    scenario_context->creep_t_cross =
        traj.back().relative_time() - traj.front().relative_time();
  }

  if (scenario_context->current_yield_sign_overlap_ids.empty()) {
    return FinishScenario();
  }

  const auto& reference_line_info = frame->reference_line_info().front();
  const std::string yield_sign_overlap_id =
      scenario_context->current_yield_sign_overlap_ids[0];

  // get overlap along reference line
  PathOverlap* current_yield_sign_overlap =
      reference_line_info.GetOverlapOnReferenceLine(
          yield_sign_overlap_id, ReferenceLineInfo::YIELD_SIGN);
  if (!current_yield_sign_overlap) {
    return FinishScenario();
  }

  // set right_of_way_status
  const double yield_sign_start_s = current_yield_sign_overlap->start_s;
  reference_line_info.SetJunctionRightOfWay(yield_sign_start_s, false);

  const double yield_sign_end_s = current_yield_sign_overlap->end_s;
  const double wait_time =
      Clock::NowInSeconds() - scenario_context->creep_start_time;
  const double timeout_sec = scenario_config_.creep_timeout_sec();

  double creep_stop_s =
      GetCreepFinishS(yield_sign_end_s, *frame, reference_line_info);
  const double distance =
      creep_stop_s - reference_line_info.AdcSlBoundary().end_s();
  if (distance <= 0.0) {
    auto& rfl_info = frame->mutable_reference_line_info()->front();
    *(rfl_info.mutable_speed_data()) =
        SpeedProfileGenerator::GenerateFixedDistanceCreepProfile(0.0, 0);
  }

  if (CheckCreepDone(*frame, reference_line_info, yield_sign_end_s, wait_time,
                     timeout_sec)) {
    return FinishStage();
  }

  return result.SetStageStatus(StageStatusType::RUNNING);
}

const CreepStageConfig& YieldSignStageCreep::GetCreepStageConfig() const {
  return GetContextAs<YieldSignContext>()->scenario_config.creep_stage_config();
}

bool YieldSignStageCreep::GetOverlapStopInfo(
    Frame* frame, ReferenceLineInfo* reference_line_info, double* overlap_end_s,
    std::string* overlap_id) const {
  std::string yield_sign_overlap_id;
  if (injector_->planning_context()
          ->planning_status()
          .yield_sign()
          .current_yield_sign_overlap_id_size() > 0) {
    yield_sign_overlap_id = injector_->planning_context()
                                ->planning_status()
                                .yield_sign()
                                .current_yield_sign_overlap_id(0);
  }

  if (!yield_sign_overlap_id.empty()) {
    // get overlap along reference line
    PathOverlap* current_yield_sign_overlap =
        reference_line_info->GetOverlapOnReferenceLine(
            yield_sign_overlap_id, ReferenceLineInfo::YIELD_SIGN);
    if (current_yield_sign_overlap) {
      // 赛题四 U 型弯：掉头弧长较长，默认 GetCreepFinishS = overlap_end_s + 2.0
      // 太短，车刚过让行标志 2m 就退出 CREEP，掉头没走完就被切回 lane_follow。
      // 这里把 overlap_end_s 往后挪 12m，让 CREEP 阶段覆盖完整掉头（走外圈）。
      *overlap_end_s = current_yield_sign_overlap->end_s + 12.0;
      *overlap_id = yield_sign_overlap_id;
      return true;
    }
  }
  return false;
}

StageResult YieldSignStageCreep::FinishStage() {
  // 赛题四 U 型弯：CREEP 完成后先进入过弯巡航阶段（软限速走完掉头），
  // 而不是直接回 lane_follow 过早恢复避让。
  next_stage_ = "YIELD_SIGN_INTERSECTION_CRUISE";
  return StageResult(StageStatusType::FINISHED);
}

}  // namespace planning
}  // namespace apollo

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
 * @file stage_intersection_cruise.cc
 **/

#include "modules/planning/scenarios/yield_sign/stage_intersection_cruise.h"

#include "cyber/common/log.h"
#include "cyber/time/clock.h"
#include "modules/common_msgs/perception_msgs/perception_obstacle.pb.h"
#include "modules/common_msgs/planning_msgs/decision.pb.h"
#include "modules/map/pnc_map/path.h"
#include "modules/planning/planning_base/common/frame.h"
#include "modules/planning/planning_base/common/path_decision.h"
#include "modules/planning/planning_base/common/planning_context.h"
#include "modules/planning/planning_base/common/reference_line_info.h"
#include "modules/planning/planning_base/common/util/common.h"
#include "modules/planning/scenarios/yield_sign/yield_sign_scenario.h"

namespace apollo {
namespace planning {

using apollo::cyber::Clock;

StageResult YieldSignStageIntersectionCruise::Process(
    const common::TrajectoryPoint& planning_init_point, Frame* frame) {
  ADEBUG << "stage: IntersectionCruise";
  CHECK_NOTNULL(frame);

  auto& reference_line_info = frame->mutable_reference_line_info()->front();

  hdmap::PathOverlap* traffic_sign_overlap =
      GetTrafficSignOverlap(reference_line_info, injector_->planning_context());

  // 赛题四 U 型弯：车掉头转过 45°（车身摆正、车头对准对向车道）后，
  // 用 TTC/PET 判断对向车是否安全：D_safe = V_opp × (T_cross + T_buffer)。
  // 对向车距离 <= D_safe → 停观察；> D_safe → 汇入。
  // T_buffer 随时间衰减（激进一点，防死锁）：初始 2.0s，>5s→1.2s，>10s→0.8s。
  auto* scenario_context = GetContextAs<YieldSignContext>();
  if (!scenario_context->cruise_heading_inited) {
    scenario_context->cruise_init_heading =
        planning_init_point.path_point().theta();
    scenario_context->cruise_heading_inited = true;
  }
  if (scenario_context->cruise_start_time == 0.0) {
    scenario_context->cruise_start_time = Clock::NowInSeconds();
  }
  const double wait_time =
      Clock::NowInSeconds() - scenario_context->cruise_start_time;
  double t_buffer = 2.0;
  if (wait_time >= 10.0) {
    t_buffer = 0.8;
  } else if (wait_time >= 5.0) {
    t_buffer = 1.2;
  }
  double t_cross = 2.0;  // 横穿耗时固定 2.0s

  static constexpr double kPi = 3.141592653589793;
  // 掉头在 CREEP 阶段已完成，进入 cruise 时车已转过 180°。若拿 cruise 起始航向
  // 当基准，heading_diff≈0 → turned_45_deg 恒 false → 软限速不解除、停下观察不触发。
  // 改成拿 CREEP 起始航向（掉头前）当基准，才能算出真实的掉头角度。
  double heading_diff =
      std::fabs(planning_init_point.path_point().theta() -
                scenario_context->creep_init_heading);
  if (heading_diff > kPi) {
    heading_diff = 2.0 * kPi - heading_diff;
  }
  const bool turned_45_deg = heading_diff >= kPi / 4.0;

  bool should_wait = false;
  const double adc_s = reference_line_info.AdcSlBoundary().end_s();
  for (const auto* obstacle :
       reference_line_info.path_decision()->obstacles().Items()) {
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
    // 汇入阶段：只等"从后方追上来的对向车"(obs_s < adc_s)。它超过主车后(obs_s > adc_s)
    // 就不等了，主车紧跟着它后面汇入。若用前后都查，会让主车等已超到前方的车、拉不开距离。
    if (obs_s < adc_s && adc_s - obs_s <= d_safe) {
      should_wait = true;
      break;
    }
  }

  // 软限速：只在摆正前（掉头过弯中）加 3m/s；摆正后安全时解除软限速（加速插入）。
  if (traffic_sign_overlap != nullptr && !turned_45_deg) {
    static constexpr double kSlowPassSpeed = 3.0;     // unit: m/s
    static constexpr double kLimitStartBuffer = 2.0;  // before yield sign, m
    static constexpr double kLimitEndBuffer = 10.0;   // past overlap end, m
    reference_line_info.mutable_reference_line()->AddSpeedLimit(
        traffic_sign_overlap->start_s - kLimitStartBuffer,
        traffic_sign_overlap->end_s + kLimitEndBuffer, kSlowPassSpeed);
    // Keep yielding right-of-way while passing the intersection.
    reference_line_info.SetJunctionRightOfWay(traffic_sign_overlap->start_s,
                                              false);
  }

  if (turned_45_deg && should_wait) {
    // 车已摆正且对向车在后方逼近：就地停下观察（不往前钻），等对向车过。
    std::vector<std::string> wait_for_obstacles;
    util::BuildStopDecision(
        "yield_cruise_wait", adc_s, 0.5,
        StopReasonCode::STOP_REASON_YIELD_SIGN, wait_for_obstacles,
        "yield_cruise", frame, &reference_line_info);
  }

  // 汇入阶段：后车已超过(不在后方逼近)、且前方有刚超过的车 → 追它，紧跟汇入。
  if (turned_45_deg && !should_wait) {
    static constexpr double kFollowDistance = 20.0;  // 前车 20m 内才追
    static constexpr double kFollowMargin = 0.5;     // 比前车略快，慢慢贴上去
    double min_gap = kFollowDistance + 1.0;
    double follow_speed = -1.0;
    for (const auto* obstacle :
         reference_line_info.path_decision()->obstacles().Items()) {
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
      const double obs_s = obstacle->PerceptionSLBoundary().start_s();
      if (obs_s > adc_s && obs_s - adc_s <= kFollowDistance &&
          obs_s - adc_s < min_gap) {
        min_gap = obs_s - adc_s;
        follow_speed = obstacle->speed();
      }
    }
    if (follow_speed > 0.0) {
      reference_line_info.mutable_reference_line()->AddSpeedLimit(
          adc_s, adc_s + 30.0, follow_speed + kFollowMargin);
    }
  }

  StageResult result = ExecuteTaskOnReferenceLine(planning_init_point, frame);
  if (result.HasError()) {
    AERROR << "YieldSignStageIntersectionCruise plan error";
  }

  // 跳出条件：车前后都有动态车（说明已插进对向车流）再回 lane_follow。
  // 找到让行标志时：还要车尾过标志 20m；找不到（车已掉头、overlap 消失）：
  // 只靠"前后都有动态车"判断。
  const double adc_front_s = reference_line_info.AdcSlBoundary().end_s();
  const double adc_back_edge_s = reference_line_info.AdcSlBoundary().start_s();
  bool has_dynamic_car_ahead = false;
  bool has_dynamic_car_behind = false;
  for (const auto* obstacle :
       reference_line_info.path_decision()->obstacles().Items()) {
    if (obstacle == nullptr || obstacle->IsVirtual()) {
      continue;
    }
    const auto type = obstacle->Perception().type();
    if (type != apollo::perception::PerceptionObstacle::UNKNOWN &&
        type != apollo::perception::PerceptionObstacle::UNKNOWN_UNMOVABLE) {
      continue;
    }
    if (obstacle->IsStatic()) {
      continue;  // 只关心动态车（对向车流）
    }
    const double obs_s = obstacle->PerceptionSLBoundary().start_s();
    if (obs_s > adc_front_s) {
      has_dynamic_car_ahead = true;
    } else {
      has_dynamic_car_behind = true;
    }
  }
  const bool car_in_traffic = has_dynamic_car_ahead && has_dynamic_car_behind;

  static constexpr double kIntersectionPassDist = 20.0;  // unit: m
  bool should_finish = car_in_traffic;
  if (traffic_sign_overlap != nullptr) {
    should_finish =
        car_in_traffic &&
        (adc_back_edge_s - traffic_sign_overlap->end_s >= kIntersectionPassDist);
  }
  if (should_finish) {
    return FinishStage();
  }

  return result.SetStageStatus(StageStatusType::RUNNING);
}

StageResult YieldSignStageIntersectionCruise::FinishStage() {
  return FinishScenario();
}

hdmap::PathOverlap*
YieldSignStageIntersectionCruise::GetTrafficSignOverlap(
    const ReferenceLineInfo& reference_line_info,
    const PlanningContext* context) const {
  const auto& yield_sign_status = context->planning_status().yield_sign();
  if (yield_sign_status.current_yield_sign_overlap_id_size() == 0) {
    return nullptr;
  }
  const std::string overlap_id =
      yield_sign_status.current_yield_sign_overlap_id(0);
  return reference_line_info.GetOverlapOnReferenceLine(
      overlap_id, ReferenceLineInfo::YIELD_SIGN);
}

}  // namespace planning
}  // namespace apollo

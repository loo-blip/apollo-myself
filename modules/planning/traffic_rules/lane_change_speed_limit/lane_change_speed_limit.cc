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
 * @file lane_change_speed_limit.cc
 **/

#include "modules/planning/traffic_rules/lane_change_speed_limit/lane_change_speed_limit.h"

#include <algorithm>

#include "cyber/common/log.h"
#include "modules/planning/planning_base/proto/planning_status.pb.h"

namespace apollo {
namespace planning {

using apollo::common::Status;

bool LaneChangeSpeedLimit::Init(
    const std::string& name,
    const std::shared_ptr<DependencyInjector>& injector) {
  if (!TrafficRule::Init(name, injector)) {
    return false;
  }
  // 配置路径由 PluginManager 依据 plugins.xml 自动定位到
  // <规则目录>/conf/default_conf.pb.txt，不需要写死绝对路径。
  return TrafficRule::LoadConfig<LaneChangeSpeedLimitConfig>(&config_);
}

bool LaneChangeSpeedLimit::IsInLaneChange(
    const ReferenceLineInfo* const reference_line_info) const {
  CHECK_NOTNULL(reference_line_info);

  // 几何兜底：变道参考线一进入 frame，这条就是 true，比状态机早一帧生效。
  if (reference_line_info->IsChangeLanePath()) {
    return true;
  }

  const auto& lane_change_status =
      injector_->planning_context()->planning_status().change_lane();
  // 坑：proto2 枚举没有 0，未赋值时 status() 返回 IN_CHANGE_LANE。
  // 必须先判 has_status()，否则启动首帧会被误判为"正在变道"。
  if (!lane_change_status.has_status()) {
    return false;
  }
  return lane_change_status.status() == ChangeLaneStatus::IN_CHANGE_LANE;
}

Status LaneChangeSpeedLimit::ApplyRule(
    Frame* const frame, ReferenceLineInfo* const reference_line_info) {
  CHECK_NOTNULL(frame);
  CHECK_NOTNULL(reference_line_info);

  if (!IsInLaneChange(reference_line_info)) {
    return Status::OK();
  }

  const double v_limit = config_.speed_limit();
  if (v_limit <= 0.0) {
    return Status::OK();
  }

  auto* reference_line = reference_line_info->mutable_reference_line();
  const double length = reference_line->Length();
  const double s0 =
      std::max(0.0, reference_line_info->AdcSlBoundary().start_s());
  if (s0 >= length) {
    return Status::OK();
  }

  const double zone_end_s =
      std::min(s0 + config_.change_lane_zone_length(), length);
  const double ramp_end_s = std::min(s0 + config_.ramp_distance(), zone_end_s);
  const double ramp_len = ramp_end_s - s0;

  // ---- 缓冲段：把上界从 min(当前车速, ratio×limit) 阶梯降到 limit ----
  const int steps = std::max(1, static_cast<int>(config_.ramp_step_count()));
  if (ramp_len > 0.0) {
    const double v_now = reference_line_info->vehicle_state().linear_velocity();
    const double v_top =
        std::min(std::max(v_now, v_limit), v_limit * config_.ramp_speed_ratio());
    const double ds = ramp_len / steps;
    for (int i = 0; i < steps; ++i) {
      const double band_start_s = s0 + ds * i;
      const double band_end_s =
          (i == steps - 1) ? ramp_end_s : s0 + ds * (i + 1);
      const double bound = v_top + (v_limit - v_top) * (i + 1) / steps;
      reference_line->AddSpeedLimit(band_start_s, band_end_s,
                                    std::max(bound, v_limit));
    }
  }

  // ---- 主体：变道区剩余部分直接压到限速值 ----
  if (zone_end_s > ramp_end_s) {
    reference_line->AddSpeedLimit(ramp_end_s, zone_end_s, v_limit);
  }

  // 可选兜底：没有 s 维度，默认关，原因见文档 §5。
  if (config_.enable_cruise_cap()) {
    reference_line_info->LimitCruiseSpeed(v_limit);
  }

  AINFO << "[XHDBG] LCSL applied s0=" << s0 << " zone_end=" << zone_end_s
        << " ramp_end=" << ramp_end_s << " v_limit=" << v_limit
        << " v_now=" << reference_line_info->vehicle_state().linear_velocity()
        << " rli=" << (reference_line_info->IsChangeLanePath() ? "CL" : "EGO");
  return Status::OK();
}

}  // namespace planning
}  // namespace apollo

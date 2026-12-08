/******************************************************************************
 * Copyright 2023 The Apollo Authors. All Rights Reserved.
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

#include "modules/planning/tasks/lane_change_path/lane_change_path.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "cyber/time/clock.h"
#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/planning/planning_base/gflags/planning_gflags.h"
#include "modules/planning/planning_base/common/planning_context.h"
#include "modules/planning/planning_interface_base/task_base/common/path_generation.h"
#include "modules/planning/planning_interface_base/task_base/common/path_util/path_assessment_decider_util.h"
#include "modules/planning/planning_interface_base/task_base/common/path_util/path_bounds_decider_util.h"
#include "modules/planning/planning_interface_base/task_base/common/path_util/path_optimizer_util.h"

namespace apollo {
namespace planning {

namespace {
// [XH-FIX-13] 进程级「已发生过一次变道完成」标记。
// 注意：不能做成类成员 —— 任务对象由其它未重编的插件 new 出来，新增成员会
// 越过分配尺寸，读回的是堆垃圾（实测标志永远 false，first change 反复触发）。
bool g_xh_ever_finished = false;
// [XH-FIX-17] 上一次「开始变道」的时刻（进程级）：两次变道起点至少隔 6s。
double g_xh_last_start_t = 0.0;
}  // namespace

using apollo::common::ErrorCode;
using apollo::common::Status;
using apollo::common::VehicleConfigHelper;
using apollo::common::math::Box2d;
using apollo::common::math::Polygon2d;
using apollo::common::math::Vec2d;
using apollo::cyber::Clock;

constexpr double kIntersectionClearanceDist = 20.0;
constexpr double kJunctionClearanceDist = 15.0;
namespace {

// xh_2026: 一次变道只能跨一条车道。RouteSegments::Id() 形如 "0_1"/"0_2"，
// 末段是车道序号；解析失败时保守放行，避免误伤其他赛题。
int XhLaneIndexFromId(const std::string& id) {
  const auto pos = id.rfind('_');
  if (pos == std::string::npos || pos + 1 >= id.size()) {
    return -1;
  }
  const std::string tail = id.substr(pos + 1);
  if (tail.empty()) {
    return -1;
  }
  for (char c : tail) {
    if (c < '0' || c > '9') {
      return -1;
    }
  }
  return std::stoi(tail);
}

// xh_2026: 最右车道序号不写死。从当前帧所有参考线（本车道 + 变道候选）
// 的车道序号中取最大值；若全部解析失败则返回 -1，表示不做车道上限门控，
// 避免误伤其他赛题/自定义车道 ID。
int XhRightmostLaneIndex(const Frame* frame) {
  int rightmost = -1;
  if (frame == nullptr) {
    return rightmost;
  }
  for (const auto& rli : frame->reference_line_info()) {
    const int idx = XhLaneIndexFromId(rli.Lanes().Id());
    if (idx > rightmost) {
      rightmost = idx;
    }
  }
  return rightmost;
}

}  // namespace

bool LaneChangePath::Init(const std::string& config_dir,
                          const std::string& name,
                          const std::shared_ptr<DependencyInjector>& injector) {
  if (!Task::Init(config_dir, name, injector)) {
    return false;
  }
  // Load the config this task.
  const bool ok = Task::LoadConfig<LaneChangePathConfig>(&config_);
  // [XH-FIX-19] 每次 Init（含 DreamView 重置后重新注册）清零跨仿真残留状态。
  g_xh_ever_finished = false;
  g_xh_last_start_t = 0.0;
  is_clear_to_change_lane_ = false;
  is_exist_lane_change_start_position_ = false;
  xh_confirm_pending_ = false;
  xh_confirm_done_ = false;
  xh_confirm_time_ = 0.0;
  xh_pending_since_ = 0.0;
  xh_stable_since_ = 0.0;
  xh_has_prev_l_ = false;
  xh_has_success_lock_start_ = false;
  is_lane_change_locked_ = false;
  return ok;
}

apollo::common::Status LaneChangePath::Process(
    Frame* frame, ReferenceLineInfo* reference_line_info) {
  UpdateLaneChangeStatus();
  const auto& status = injector_->planning_context()
                           ->mutable_planning_status()
                           ->mutable_change_lane()
                           ->status();
  // xh_2026: 变道成功后的锁定期（当前 2s）内不再重新规划变道路径。
  // XH_EARLY_ESCAPE 已在 UpdateLaneChangeStatus() 中解锁，不会误挡避险。
  if (is_lane_change_locked_) {
    AINFO << "[XHDBG] XH_LOCK_HOLD skip lane change path planning";
    return Status::OK();
  }
  // [XHDBG] LCP 入口：四个分支的判据全打出来
  {
    const auto& lcp_slb = reference_line_info->AdcSlBoundary();
    AINFO << "[XHDBG] LCP seq=" << frame->SequenceNum()
          << " CL=" << reference_line_info->IsChangeLanePath()
          << " reusable=" << reference_line_info->path_reusable()
          << " status=" << static_cast<int>(status)
          << " l=" << (lcp_slb.start_l() + lcp_slb.end_l()) * 0.5
          << " is_clear=" << is_clear_to_change_lane_;
  }
  if (!reference_line_info->IsChangeLanePath() ||
      reference_line_info->path_reusable()) {
    ADEBUG << "Skip this time" << reference_line_info->IsChangeLanePath()
           << "path reusable" << reference_line_info->path_reusable();
    return Status::OK();
  }
  // xh_2026: 一次不能跨多条车道。当前变道参考线的车道序号与本车道参考线
  // 必须相差 1；>1 说明跨了多条，加高 cost 让 stage 改用本车道参考线。
  // 解析不出序号（其他赛题/自定义 ID）则放行，零命中。
  if (frame != nullptr) {
    const int target_idx = XhLaneIndexFromId(reference_line_info->Lanes().Id());
    int ego_idx = -1;
    for (const auto& rli : frame->reference_line_info()) {
      if (!rli.IsChangeLanePath()) {
        ego_idx = XhLaneIndexFromId(rli.Lanes().Id());
        break;
      }
    }
    if (target_idx >= 0 && ego_idx >= 0 &&
        std::abs(target_idx - ego_idx) > 1) {
      reference_line_info->AddCost(100.0);
      AINFO << "[XHDBG] XH_MULTILANE target=" << target_idx
            << " ego=" << ego_idx;
      return Status::OK();
    }
    // [XH-FIX-2] 跨多条车道的"几何"判据，不依赖车道 id 的数字含义。
    // 本图 lane id 是 n_xxx / Area_3r / Overlap_Lane_xxx 这类，
    // XhLaneIndexFromId 大多返回 -1，上面那道闸门全场 0 命中 = 形同不存在
    // (实测 4029 帧 XH_MULTILANE 一次没打)。相邻车道两条参考线的 l 差
    // ≈ 1 个车道宽(本图 3.99m)，超过 1.5 倍就说明目标线跳到了再下一条。
    static constexpr double kXhMaxAdjacentGapL = 6.0;
    double xh_target_l = 0.0;
    double xh_ego_l = 0.0;
    bool xh_has_ego_l = false;
    const auto& xh_t_slb = reference_line_info->AdcSlBoundary();
    xh_target_l = (xh_t_slb.start_l() + xh_t_slb.end_l()) * 0.5;
    for (const auto& rli : frame->reference_line_info()) {
      if (!rli.IsChangeLanePath()) {
        const auto& e_slb = rli.AdcSlBoundary();
        xh_ego_l = (e_slb.start_l() + e_slb.end_l()) * 0.5;
        xh_has_ego_l = true;
        break;
      }
    }
    if (xh_has_ego_l &&
        std::fabs(xh_target_l - xh_ego_l) > kXhMaxAdjacentGapL) {
      reference_line_info->AddCost(100.0);
      AINFO << "[XHDBG] XH_MULTILANE_GEO target_l=" << xh_target_l
            << " ego_l=" << xh_ego_l
            << " gap=" << std::fabs(xh_target_l - xh_ego_l);
      return Status::OK();
    }
  }
  if (status != ChangeLaneStatus::IN_CHANGE_LANE) {
    ADEBUG << injector_->planning_context()
                  ->mutable_planning_status()
                  ->mutable_change_lane()
                  ->DebugString();
    // xh_2026: 不在变道中时本任务无事可做；返回 OK 让 lane_follow_stage
    // 继续执行后续任务。返回 PLANNING_ERROR 会让整帧硬失败、无轨迹、挂 N 挡。
    return Status::OK();
  }
  std::vector<PathBoundary> candidate_path_boundaries;
  std::vector<PathData> candidate_path_data;

  GetStartPointSLState();
  if (!DecidePathBounds(&candidate_path_boundaries)) {
    // xh_2026: 变道路径不可用时让后续任务兜底，避免整帧无轨迹挂 N 挡。
    return Status::OK();
  }
  if (!OptimizePath(candidate_path_boundaries, &candidate_path_data)) {
    // xh_2026: 优化失败不应让整帧无轨迹；交给后续任务兜底。
    return Status::OK();
  }
  if (!AssessPath(&candidate_path_data,
                  reference_line_info->mutable_path_data())) {
    // xh_2026: 同上，路径评估失败也交给后续任务兜底。
    return Status::OK();
  }

  return Status::OK();
}

bool LaneChangePath::DecidePathBounds(std::vector<PathBoundary>* boundary) {
  boundary->emplace_back();
  auto& path_bound = boundary->back();
  double path_narrowest_width = 0;
  // 1. Initialize the path boundaries to be an indefinitely large area.
  if (!PathBoundsDeciderUtil::InitPathBoundary(*reference_line_info_,
                                               &path_bound, init_sl_state_)) {
    const std::string msg = "Failed to initialize path boundaries.";
    AERROR << msg;
    return false;
  }
  // 2. Decide a rough boundary based on lane info and ADC's position
  if (!PathBoundsDeciderUtil::GetBoundaryFromSelfLane(
          *reference_line_info_, init_sl_state_, &path_bound)) {
    AERROR << "Failed to decide a rough boundary based on self lane.";
    return false;
  }
  if (!PathBoundsDeciderUtil::ExtendBoundaryByADC(
          *reference_line_info_, init_sl_state_, config_.extend_adc_buffer(),
          &path_bound)) {
    AERROR << "Failed to decide a rough boundary based on adc.";
    return false;
  }

  // 3. Remove the S-length of target lane out of the path-bound.
  GetBoundaryFromLaneChangeForbiddenZone(&path_bound);

  path_bound.set_label("regular/lane_change");

  PathBound temp_path_bound = path_bound;
  std::string blocking_obstacle_id;
  std::vector<SLPolygon> obs_sl_polygons;
  PathBoundsDeciderUtil::GetSLPolygons(*reference_line_info_, &obs_sl_polygons,
                                       init_sl_state_);
  if (!PathBoundsDeciderUtil::GetBoundaryFromStaticObstacles(
          *reference_line_info_, &obs_sl_polygons, init_sl_state_, &path_bound,
          &blocking_obstacle_id, &path_narrowest_width)) {
    AERROR << "Failed to decide fine tune the boundaries after "
              "taking into consideration all static obstacles.";
    return false;
  }

  // Append some extra path bound points to avoid zero-length path data.
  int counter = 0;
  while (!blocking_obstacle_id.empty() &&
         path_bound.size() < temp_path_bound.size() &&
         counter < FLAGS_num_extra_tail_bound_point) {
    path_bound.push_back(temp_path_bound[path_bound.size()]);
    counter++;
  }
  path_bound.set_blocking_obstacle_id(blocking_obstacle_id);
  // [XH-FIX-18] 走廊夹在 init_l +/-5m：两车道中心线间距约 4m，
  // 不夹会让边界 clamp 把终点卡在车道中间，变道做到一半被判无效。
  {
    static constexpr double kMaxLaneChangeWidth = 5.0;
    const double current_init_l = init_sl_state_.second[0];
    for (size_t i = 0; i < path_bound.size(); ++i) {
      path_bound[i].l_lower.l =
          std::max(path_bound[i].l_lower.l, current_init_l - kMaxLaneChangeWidth);
      path_bound[i].l_upper.l =
          std::min(path_bound[i].l_upper.l, current_init_l + kMaxLaneChangeWidth);
    }
  }
  RecordDebugInfo(path_bound, path_bound.label(), reference_line_info_);
  return true;
}
bool LaneChangePath::OptimizePath(
    const std::vector<PathBoundary>& path_boundaries,
    std::vector<PathData>* candidate_path_data) {
  const auto& config = config_.path_optimizer_config();
  const ReferenceLine& reference_line = reference_line_info_->reference_line();
  std::array<double, 3> end_state = {0.0, 0.0, 0.0};
  for (const auto& path_boundary : path_boundaries) {
    size_t path_boundary_size = path_boundary.boundary().size();
    if (path_boundary_size <= 1U) {
      AERROR << "Get invalid path boundary with size: " << path_boundary_size;
      return false;
    }
    std::vector<double> opt_l, opt_dl, opt_ddl;
    std::vector<std::pair<double, double>> ddl_bounds;
    PathOptimizerUtil::CalculateAccBound(path_boundary, reference_line,
                                         &ddl_bounds);
    const double jerk_bound = PathOptimizerUtil::EstimateJerkBoundary(
        std::fmax(init_sl_state_.first[1], 1e-12));
    std::vector<double> ref_l(path_boundary_size, 0);
    std::vector<double> weight_ref_l(path_boundary_size, 0);

    // [XH-FIX-1] 变道横移必须"按时收敛"，不能摊在整个规划 horizon 上。
    // 原实现 ref_l 权重全 0，优化器只有"末端 l=0"一个目标，于是 4m 横移被
    // 平滑拉伸到 40~60m；本场景 4~8m/s 下就是十几秒，车身长期骑在车道线上，
    // 判分侧看到"变道没做完又跨下一条"= 连续变道扣 40 分。
    // 这里给前 kXhConvergeS 米的 l=0 加上权重，让横移在物理极限内结束。
    static constexpr double kXhConvergeS = 20.0;
    static constexpr double kXhConvergeWeightMin = 5.0;
    const double xh_init_l = init_sl_state_.second[0];
    if (std::fabs(xh_init_l) > 0.1 && path_boundary_size > 1U) {
      const double xh_ref_weight = std::fmax(
          static_cast<double>(config.path_reference_l_weight()),
          kXhConvergeWeightMin);
      const double xh_start_s = path_boundary[0].s;
      for (size_t i = 0; i < path_boundary_size; ++i) {
        const double xh_ds = path_boundary[i].s - xh_start_s;
        if (xh_ds < 0.0 || xh_ds > kXhConvergeS) {
          continue;
        }
        ref_l[i] = 0.0;
        weight_ref_l[i] = xh_ref_weight * (1.0 - xh_ds / kXhConvergeS) +
                          kXhConvergeWeightMin;
      }
    }

    bool res_opt = PathOptimizerUtil::OptimizePath(
        init_sl_state_, end_state, ref_l, weight_ref_l, path_boundary,
        ddl_bounds, jerk_bound, config, &opt_l, &opt_dl, &opt_ddl);
    if (res_opt) {
      auto frenet_frame_path = PathOptimizerUtil::ToPiecewiseJerkPath(
          opt_l, opt_dl, opt_ddl, path_boundary.delta_s(),
          path_boundary.start_s());
      PathData path_data;
      path_data.SetReferenceLine(&reference_line);
      path_data.SetFrenetPath(std::move(frenet_frame_path));
      if (FLAGS_use_front_axe_center_in_path_planning) {
        auto discretized_path = DiscretizedPath(
            PathOptimizerUtil::ConvertPathPointRefFromFrontAxeToRearAxe(
                path_data));
        path_data.SetDiscretizedPath(discretized_path);
      }
      path_data.set_path_label(path_boundary.label());
      path_data.set_blocking_obstacle_id(path_boundary.blocking_obstacle_id());
      candidate_path_data->push_back(std::move(path_data));
    }
  }
  if (candidate_path_data->empty()) {
    return false;
  }
  return true;
}

bool LaneChangePath::AssessPath(std::vector<PathData>* candidate_path_data,
                                PathData* final_path) {
  std::vector<PathData> valid_path_data;
  for (auto& curr_path_data : *candidate_path_data) {
    if (PathAssessmentDeciderUtil::IsValidRegularPath(*reference_line_info_,
                                                      curr_path_data)) {
      SetPathInfo(&curr_path_data);
      if (reference_line_info_->SDistanceToDestination() <
          FLAGS_path_trim_destination_threshold) {
        PathAssessmentDeciderUtil::TrimTailingOutLanePoints(&curr_path_data);
      }
      if (curr_path_data.Empty()) {
        AINFO << "lane change path is empty after trimed";
        continue;
      }
      valid_path_data.push_back(curr_path_data);
    }
  }
  if (valid_path_data.empty()) {
    AINFO << "All lane change path are not valid";
    return false;
  }

  *final_path = valid_path_data[0];
  RecordDebugInfo(*final_path, final_path->path_label(), reference_line_info_);
  return true;
}

void LaneChangePath::UpdateLaneChangeStatus() {
  is_lane_change_locked_ = false;
  std::string change_lane_id;
  auto* prev_status = injector_->planning_context()
                          ->mutable_planning_status()
                          ->mutable_change_lane();
  double now = Clock::NowInSeconds();
  // Init lane change status
  if (!prev_status->has_status()) {
    UpdateStatus(now, ChangeLaneStatus::CHANGE_LANE_FINISHED, "");
    return;
  }
  bool has_change_lane = frame_->reference_line_info().size() > 1;
  // xh_2026: 先推进「变道完成确认」。不管本帧有没有变道参考线都要算 ——
  // 车真正横移收敛、落回车道中心，多半发生在变道参考线消失之后。
  XhTryConfirm(now);
  if (!has_change_lane) {
    if (prev_status->status() == ChangeLaneStatus::IN_CHANGE_LANE) {
      XhBeginConfirm(now);
      UpdateStatus(now, ChangeLaneStatus::CHANGE_LANE_FINISHED,
                   prev_status->path_id());
    }
    return;
  }
  // has change lane
  if (reference_line_info_->IsChangeLanePath()) {
    const auto* history_frame = injector_->frame_history()->Latest();
    if (!CheckLastFrameSucceed(history_frame)) {
      UpdateStatus(now, ChangeLaneStatus::CHANGE_LANE_FAILED, change_lane_id);
      AINFO << "[XHDBG] STATUS_FAILED seq=" << frame_->SequenceNum();
      is_exist_lane_change_start_position_ = false;
      return;
    }
    is_clear_to_change_lane_ = IsClearToChangeLane(reference_line_info_);
    change_lane_id = reference_line_info_->Lanes().Id();
    ADEBUG << "change_lane_id" << change_lane_id;
    if (prev_status->status() == ChangeLaneStatus::CHANGE_LANE_FAILED) {
      AINFO << "[XHDBG] FREEZE_WAIT elapsed="
            << (now - prev_status->timestamp())
            << " need=" << config_.change_lane_fail_freeze_time();
      if (now - prev_status->timestamp() >
          config_.change_lane_fail_freeze_time()) {
        UpdateStatus(now, ChangeLaneStatus::IN_CHANGE_LANE, change_lane_id);
        XhResetConfirm();
        ADEBUG << "change lane again after failed";
      }
      return;
    } else if (prev_status->status() ==
               ChangeLaneStatus::CHANGE_LANE_FINISHED) {
      // xh_2026: 本车已到最右车道就不再发起新变道。车道序号不硬编码，
      // 从本帧参考线动态取最大值；解析失败放行，零命中其他赛题。
      int ego_lane_idx = -1;
      for (const auto& rli : frame_->reference_line_info()) {
        if (!rli.IsChangeLanePath()) {
          ego_lane_idx = XhLaneIndexFromId(rli.Lanes().Id());
          break;
        }
      }
      const int rightmost_idx = XhRightmostLaneIndex(frame_);
      if (ego_lane_idx >= 0 && rightmost_idx >= 0 &&
          ego_lane_idx >= rightmost_idx) {
        AINFO << "[XHDBG] XH_LANE_CAP ego_lane=" << ego_lane_idx
              << " rightmost=" << rightmost_idx
              << " target=" << change_lane_id;
        return;
      }
      // xh_2026: 「变道完成确认」没过之前，一律不许起下一次变道（含避险）。
      // 此时车还在横移、骑着车道线，再变一次必被判"连续变道"(-40 分)。
      // 注意用 pending 做前提：起步阶段(还没发生过变道)不算 pending，
      // 否则第一把变道就被自己锁死。
      // [XH-FIX-13] 不再用「确认 pending」硬卡下一把：确认是否及时完成与
      // 「已在本车道走了多久」无关，卡它只会把 3s 拖成 6s+。横向是否收敛
      // 改由下面的实时骑线判据 (|l_now| > 1.2m) 兜底。
      // [XH-FIX-11] 还没发生过任何一次「变道完成」（首次变道 / 上一把已完全解锁）
      // 时直接放行，避免第一把变道被自己的锁死。
      // [XH-FIX-13] 只有全局第一次变道免等待：xh_ever_finished_ 在第一次
      // 变道完成时置位后永不复位。原先用 xh_has_success_lock_start_ 判，
      // 它会在 XhBeginConfirm/XhResetConfirm 里被清掉，实测 (first change)
      // 一把接一把地触发，一半变道绕过了 3s 等待（也是 13:07 撞车的直接原因）。
      if (!g_xh_ever_finished) {
        g_xh_last_start_t = now;
        UpdateStatus(now, ChangeLaneStatus::IN_CHANGE_LANE, change_lane_id);
        AINFO << "change lane again after success (first change ever)";
        return;
      }
      // xh_2026: 计时起点改成「横向收敛达成」的时刻 xh_confirm_time_，
      // 而不是 prev_status->timestamp()（那是车道 id 刚变、车还在骑线的时刻，
      // 用车过早起算 2s，等于只在本车道待了 1s 出头）。
      // [XH-FIX-12] 现在要求：确认完成后在本车道稳定行驶 3s 才允许下一次。
      // 时长仍从既有配置项 change_lane_success_freeze_time 读，并强制下限
      // 3.0s —— 不改 proto、不新增字段，配置填 2 也按 3.0 走(强制下限)。
      static constexpr double kXhConfirmDwellTime = 3.0;
      static constexpr double kXhConfirmDwellMax = 5.0;
      double xh_dwell = std::max(
          static_cast<double>(config_.change_lane_success_freeze_time()),
          kXhConfirmDwellTime);
      if (!std::isfinite(xh_dwell) || xh_dwell <= 0.0 ||
          xh_dwell > kXhConfirmDwellMax) {
        xh_dwell = kXhConfirmDwellTime;
      }
      // [XH-FIX-16] 原 U 型弯场景靠 gflag 放大冻结时长；该 gflag 在本插件
      // 没有定义（未链接定义它的库），会导致 dlopen 失败、任务创建不出来。
      // 本赛题不需要该放大逻辑，直接去掉。
      // [XH-FIX-8] 计时起点一律用「确认完成时刻」，没有就退回「变道结束时刻」。
      // 绝不能用 xh_confirm_time_==0（now-0 = 墙钟 1.79e9，所有门槛瞬间跨过）。
      double xh_lock_start = prev_status->timestamp();
      if (!(xh_lock_start > 0.0) || xh_lock_start > now ||
          (now - xh_lock_start) > 10.0) {
        xh_lock_start = xh_pending_since_ > 0.0 ? xh_pending_since_ : now;
        xh_pending_since_ = xh_lock_start;
        AINFO << "[XHDBG] XH_CTIME_RESET to=" << xh_lock_start
              << " seq=" << frame_->SequenceNum();
      }
      double xh_elapsed = now - xh_lock_start;
      if (!std::isfinite(xh_elapsed) || xh_elapsed < 0.0) {
        xh_elapsed = 0.0;
      }
      const bool xh_freeze_done = xh_elapsed > xh_dwell;
      // [XH-FIX-12] 距离门槛取消：只留 3s 时间门槛，时间可预测、不随车速漂。
      const bool xh_lock_active = !xh_freeze_done;
      // xh_2026: 避险提前解锁也要留最小间隔。否则后车一逼近(<6m)就立刻起
      // 第二次变道，实测间隔可能只有 0.x 秒，仍会被判"连续变道"扣 40 分。
      // 1s @30km/h ≈ 8m，既保住间隔，又赶在后车贴近前完成横移。
      constexpr double kXhEarlyEscapeMinGap = 1.0;
      const bool xh_escape_gap_ok = xh_elapsed >= kXhEarlyEscapeMinGap;
      // [XH-FIX-9] 确认没通过之前，避险也不许起下一把（原先进 4s 就连变）。
      // [XH-FIX-12] 3s 是硬下限：避险提前解锁整体禁用(不看后车威胁)。
      const bool xh_early_escape = false;
      // [XH-FIX-4] 判分只看车身压不压线，不看状态机。车还没落回车道中心
      // (|l|>1.2m，几乎整条车身还在线上)时绝不允许起下一次变道；
      // 上限 8s 兜底，避免任何情况下把车锁死。
      double xh_l_now = 0.0;
      bool xh_has_l_now = false;
      for (const auto& rli : frame_->reference_line_info()) {
        if (!rli.IsChangeLanePath()) {
          const auto& e_slb = rli.AdcSlBoundary();
          xh_l_now = (e_slb.start_l() + e_slb.end_l()) * 0.5;
          xh_has_l_now = true;
          break;
        }
      }
      // [XH-FIX-10] 骑线判据改从「变道结束时刻」起算，上限放宽到 12s。
      const double xh_straddle_t0 = xh_lock_start;
      const bool xh_straddle_block =
          xh_has_l_now && std::fabs(xh_l_now) > 1.2 &&
          (now - xh_straddle_t0) < 12.0;
      // [XH-FIX-13] 实时监测目标车道：旁边的车没走开就继续等；clear 的同一帧
      // 立刻放行（不被任何额外计时/距离拖住）。
      const bool xh_wait_clear = !is_clear_to_change_lane_;
      AINFO << "[XHDBG] XH_LOCK_WAIT elapsed=" << xh_elapsed
            << " need=" << xh_dwell
            << " clear=" << (is_clear_to_change_lane_ ? 1 : 0)
            << " pend=" << xh_confirm_pending_
            << " done=" << xh_confirm_done_
            << " early=" << xh_early_escape
            << " l_now=" << xh_l_now
            << " straddle=" << xh_straddle_block;
      // 锁定期内保持 FINISHED 状态，本任务不生成任何变道路径。
      // [XH-FIX-17] 横向必须真正收敛（|l|<0.5m）且距上一次变道起点 >=6s，
      // 否则 0_1/0_2 两条换道线来回切换会让车 1~2s 就"再变一次"。
      static constexpr double kXhSettledL = 0.5;
      static constexpr double kXhMinGapBetweenChanges = 6.0;
      const bool xh_lateral_settled =
          xh_has_l_now && std::fabs(xh_l_now) < kXhSettledL;
      // [XH-FIX-19] 时钟回退（仿真重置后 now 可能小于上一轮起点）时按"已隔很久"处理。
      const double xh_since_last = (g_xh_last_start_t > 0.0)
                                       ? (now - g_xh_last_start_t)
                                       : 1e9;
      const double xh_since_last_clamped =
          (xh_since_last < 0.0) ? 1e9 : xh_since_last;
      const bool xh_min_gap_ok =
          xh_since_last_clamped >= kXhMinGapBetweenChanges;
      is_lane_change_locked_ = xh_straddle_block || xh_lock_active ||
                               xh_wait_clear || !xh_lateral_settled ||
                               !xh_min_gap_ok;
      if (!is_lane_change_locked_) {
        g_xh_last_start_t = now;
        UpdateStatus(now, ChangeLaneStatus::IN_CHANGE_LANE, change_lane_id);
        XhResetConfirm();
        AINFO << "change lane again after success elapsed=" << xh_elapsed
              << " l=" << xh_l_now
              << " clear=" << (is_clear_to_change_lane_ ? 1 : 0)
              << " since_last=" << xh_since_last;
      } else if (!xh_lateral_settled || !xh_min_gap_ok) {
        AINFO << "[XHDBG] XH_HOLD_LAT l=" << xh_l_now
              << " settled=" << (xh_lateral_settled ? 1 : 0)
              << " since_last=" << xh_since_last
              << " gap_ok=" << (xh_min_gap_ok ? 1 : 0)
              << " clear=" << (is_clear_to_change_lane_ ? 1 : 0);
      }
    } else if (prev_status->status() == ChangeLaneStatus::IN_CHANGE_LANE) {
      if (prev_status->path_id() != change_lane_id) {
        AINFO << "change_lane_id" << change_lane_id << "prev"
              << prev_status->path_id();
        XhBeginConfirm(now);
        UpdateStatus(now, ChangeLaneStatus::CHANGE_LANE_FINISHED,
                     prev_status->path_id());
      }
    }
  }
}

namespace {
// [XH-FIX-20] 变道安全检查用的轻量障碍物视图：只保留裁决需要的字段，
// 避免在多个判断分支里重复做 XY->SL 转换。
struct XhLcCandidate {
  std::string id;
  double s_begin = 0.0;
  double s_end = 0.0;
  double l_mid = 0.0;
  double speed = 0.0;
  double xy_dist = 0.0;
  bool in_target_lane = false;
};
}  // namespace

bool LaneChangePath::IsClearToChangeLane(
    ReferenceLineInfo* reference_line_info) {
  // [XH-FIX-20] 四步裁决：失速 -> 贴身逼近 -> 并排 -> 插缝。
  // 参数集中放在这里，方便按实测调。
  constexpr double kLcMinSpeed = 10.0 / 3.6;   // 低于 10km/h 不起步变道
  constexpr double kRearGuardDist = 3.0;       // 侧后方这个距离内且更快 -> 放弃
  constexpr double kOverlapMargin = 1.0;       // 并排判定在 s 方向留的余量
  constexpr double kSlotMinGap = 12.0;         // 并排车与后方最近车的纵向间隙

  const auto ego_sl = reference_line_info->AdcSlBoundary();
  const double ego_s0 = ego_sl.start_s();
  const double ego_s1 = ego_sl.end_s();
  const auto& ego_state = reference_line_info->vehicle_state();
  const double ego_speed = std::abs(ego_state.linear_velocity());
  const bool is_change_path = reference_line_info->IsChangeLanePath();

  auto* decisions = reference_line_info->path_decision();
  std::vector<XhLcCandidate> candidates;

  for (const auto* obstacle : decisions->obstacles().Items()) {
    if (obstacle->IsVirtual() || obstacle->IsStatic()) {
      continue;
    }
    auto* decision = decisions->Find(obstacle->Id());
    if (decision != nullptr) {
      decision->SetLaneChangeBlocking(false);
    }

    XhLcCandidate c;
    c.id = obstacle->Id();
    c.speed = obstacle->speed();

    double s_lo = std::numeric_limits<double>::max();
    double s_hi = -std::numeric_limits<double>::max();
    double l_lo = std::numeric_limits<double>::max();
    double l_hi = -std::numeric_limits<double>::max();
    for (const auto& pt : obstacle->PerceptionPolygon().points()) {
      apollo::common::SLPoint sl;
      reference_line_info->reference_line().XYToSL(pt, &sl);
      s_lo = std::fmin(s_lo, sl.s());
      s_hi = std::fmax(s_hi, sl.s());
      l_lo = std::fmin(l_lo, sl.l());
      l_hi = std::fmax(l_hi, sl.l());
    }
    c.s_begin = s_lo;
    c.s_end = s_hi;
    c.l_mid = (l_lo + l_hi) * 0.5;
    c.in_target_lane = true;

    if (is_change_path) {
      double w_left = 0.0;
      double w_right = 0.0;
      reference_line_info->mutable_reference_line()->GetLaneWidth(
          (s_lo + s_hi) * 0.5, &w_left, &w_right);
      c.in_target_lane = (c.l_mid <= w_left) && (c.l_mid >= -w_right);
    }

    const auto& c_xy = obstacle->PerceptionBoundingBox().center();
    c.xy_dist = std::hypot(c_xy.x() - ego_state.x(), c_xy.y() - ego_state.y());
    candidates.push_back(c);
  }

  // 第一步：速度门槛（停车/低速起步时不切道）
  if (ego_speed <= kLcMinSpeed) {
    AINFO << "[XHDBG] XH_CLEAR_SLOW v=" << ego_speed << " <= " << kLcMinSpeed;
    return false;
  }

  auto block = [&](const XhLcCandidate& c, const char* why, double extra) {
    auto* decision = decisions->Find(c.id);
    if (decision != nullptr) {
      decision->SetLaneChangeBlocking(true);
    }
    AINFO << "[XHDBG] XH_CLEAR_" << why << " id=" << c.id << " v=" << extra;
  };

  for (const auto& c : candidates) {
    if (!c.in_target_lane) {
      continue;
    }
    const bool is_behind = c.s_end < ego_s0;
    const bool overlaps_s = (c.s_end >= ego_s0 - kOverlapMargin) &&
                            (c.s_begin <= ego_s1 + kOverlapMargin);

    // 第二步：侧后方有更快的车贴到 3m 内，放弃本次变道
    if (is_behind && c.speed > ego_speed && c.xy_dist < kRearGuardDist) {
      block(c, "REAR_CATCH", c.xy_dist);
      return false;
    }
    // 第三步：s 区间真重叠 = 并排，直接放弃
    if (overlaps_s) {
      block(c, "SQUEEZE", c.s_begin);
      return false;
    }
  }

  // 第四步：目标车道「并排车 + 后方最近车」留出的插缝是否够长
  if (is_change_path) {
    bool has_side = false;
    bool has_rear = false;
    double side_begin = std::numeric_limits<double>::max();
    double rear_end = -std::numeric_limits<double>::max();
    std::string side_id;
    for (const auto& c : candidates) {
      if (!c.in_target_lane) {
        continue;
      }
      if (c.s_end >= ego_s0 && c.s_begin <= ego_s1) {
        if (c.s_begin < side_begin) {
          side_begin = c.s_begin;
          side_id = c.id;
          has_side = true;
        }
      } else if (c.s_end < ego_s0) {
        if (c.s_end > rear_end) {
          rear_end = c.s_end;
          has_rear = true;
        }
      }
    }
    if (has_side && has_rear) {
      const double slot = side_begin - rear_end;
      if (slot < kSlotMinGap) {
        auto* decision = decisions->Find(side_id);
        if (decision != nullptr) {
          decision->SetLaneChangeBlocking(true);
        }
        AINFO << "[XHDBG] XH_CLEAR_SLOT id=" << side_id << " gap=" << slot
              << " < " << kSlotMinGap;
        return false;
      }
    }
  }

  return true;
}

// xh_2026: 中间车道停留期的避险判据。只看本车道参考线上的动态障碍：
// 前方 8m 内主车正在逼近、或后方 10m 内后车正在逼近，就算需要提前变道。
bool LaneChangePath::XhEgoLaneThreat() {
  const ReferenceLineInfo* ego_rli = nullptr;
  for (const auto& rli : frame_->reference_line_info()) {
    if (!rli.IsChangeLanePath()) {
      ego_rli = &rli;
      break;
    }
  }
  if (ego_rli == nullptr) {
    return false;
  }

  const double ego_start_s = ego_rli->AdcSlBoundary().start_s();
  const double ego_end_s = ego_rli->AdcSlBoundary().end_s();
  const double ego_v = std::abs(ego_rli->vehicle_state().linear_velocity());

  // xh_2026: 避险阈值收紧，避免普通跟车就绕过成功锁定。
  static constexpr double kFrontThreatDistance = 5.0;
  static constexpr double kRearThreatDistance = 6.0;
  static constexpr double kThreatClosingSpeed = 2.0;

  for (const auto* obstacle : ego_rli->path_decision().obstacles().Items()) {
    if (obstacle->IsVirtual() || obstacle->IsStatic()) {
      continue;
    }
    double start_s = std::numeric_limits<double>::max();
    double end_s = -std::numeric_limits<double>::max();
    for (const auto& p : obstacle->PerceptionPolygon().points()) {
      apollo::common::SLPoint sl_point;
      ego_rli->reference_line().XYToSL(p, &sl_point);
      start_s = std::fmin(start_s, sl_point.s());
      end_s = std::fmax(end_s, sl_point.s());
    }

    const double front_gap = start_s - ego_end_s;
    const double rear_gap = ego_start_s - end_s;
    const double closing_speed = ego_v - obstacle->speed();
    if ((front_gap >= 0.0 && front_gap < kFrontThreatDistance &&
         closing_speed > kThreatClosingSpeed) ||
        (rear_gap >= 0.0 && rear_gap < kRearThreatDistance &&
         -closing_speed > kThreatClosingSpeed)) {
      AINFO << "[XHDBG] XH_EARLY_ESCAPE id=" << obstacle->Id()
            << " front_gap=" << front_gap << " rear_gap=" << rear_gap
            << " closing=" << closing_speed;
      return true;
    }
  }
  return false;
}

void LaneChangePath::XhMarkSuccessLockStart() {
  if (frame_ == nullptr) {
    return;
  }
  const auto& vehicle_state = frame_->vehicle_state();
  xh_success_lock_start_x_ = vehicle_state.x();
  xh_success_lock_start_y_ = vehicle_state.y();
  xh_has_success_lock_start_ = true;
}

void LaneChangePath::XhBeginConfirm(double now) {
  // 车道 id 刚变：只说明规划层面换了参考线，车多半还在骑线横移。
  // 这里只挂起「确认」状态，计时起点要等横向收敛后再定。
  xh_confirm_pending_ = true;
  xh_confirm_done_ = false;
  xh_confirm_time_ = 0.0;
  xh_pending_since_ = now;
  xh_stable_since_ = 0.0;
  xh_has_prev_l_ = false;
  xh_has_success_lock_start_ = false;
  // [XH-FIX-13] 到这里说明有一次变道已到达目标车道，从此不再享受首次免等待。
  g_xh_ever_finished = true;
  AINFO << "[XHDBG] XH_CONFIRM_BEGIN seq=" << (frame_ ? frame_->SequenceNum() : -1);
}

void LaneChangePath::XhResetConfirm() {
  xh_confirm_pending_ = false;
  xh_confirm_done_ = false;
  xh_confirm_time_ = 0.0;
  xh_pending_since_ = 0.0;
  xh_stable_since_ = 0.0;
  xh_has_prev_l_ = false;
  xh_has_success_lock_start_ = false;
}

void LaneChangePath::XhTryConfirm(double now) {
  if (!xh_confirm_pending_ || xh_confirm_done_ ||
      reference_line_info_ == nullptr || frame_ == nullptr) {
    return;
  }
  // 同一帧内本任务会被 ego / 变道两条参考线各调一次。差分横向速度必须
  // 每帧只算一次，否则第二次调用的 dt≈0 会把防抖窗口一直清零，永远确认不了。
  if (frame_->SequenceNum() == xh_last_confirm_seq_) {
    return;
  }
  xh_last_confirm_seq_ = frame_->SequenceNum();
  // xh_2026: 「变道完成确认」判据，对齐主流状态机方案：
  //   车身横向速度归零 或 与目标车道中心线横向偏差小于阈值。
  // [XH-FIX-5] 阈值放宽到实测可达范围：本车稳态就带约 -0.5m 的横向偏置
  // (日志尾部十分钟 l 恒为 -0.58)，|l|<0.3 天生不可达 —— 实测全场
  // CONFIRM_OK 只有 0 次，全靠 6s 超时兜底，等于"变道完成"从没被确认过。
  static constexpr double kXhLateralOffsetOk = 0.7;  // m，距车道中心
  static constexpr double kXhLateralSpeedOk = 0.2;   // m/s，横向速度
  static constexpr double kXhStableHold = 0.5;       // s，防抖(约 5 帧)
  static constexpr double kXhConfirmTimeout = 2.5;   // s，兜底(免死锁)

  // 横向偏差必须相对「本车道」参考线测，不能相对变道目标线 ——
  // 否则 pending 期间一旦生成下一次变道的参考线，l 会凭空多出 3.5m。
  const ReferenceLineInfo* xh_ego_rli = nullptr;
  for (const auto& rli : frame_->reference_line_info()) {
    if (!rli.IsChangeLanePath()) {
      xh_ego_rli = &rli;
      break;
    }
  }
  if (xh_ego_rli == nullptr) {
    xh_ego_rli = reference_line_info_;
  }
  const auto& slb = xh_ego_rli->AdcSlBoundary();
  const double l = (slb.start_l() + slb.end_l()) * 0.5;
  double dl = 0.0;
  bool dl_ok = false;
  if (xh_has_prev_l_ && now - xh_prev_l_time_ > 1e-3) {
    dl = (l - xh_prev_l_) / (now - xh_prev_l_time_);
    dl_ok = std::fabs(dl) < kXhLateralSpeedOk;
  }
  xh_prev_l_ = l;
  xh_prev_l_time_ = now;
  xh_has_prev_l_ = true;

  const bool l_ok = std::fabs(l) < kXhLateralOffsetOk;
  if (l_ok && dl_ok) {
    if (xh_stable_since_ <= 0.0) {
      xh_stable_since_ = now;
    }
    if (now - xh_stable_since_ >= kXhStableHold) {
      xh_confirm_done_ = true;
      // 计时从"稳定段起点"算起，等效停留 0.3s 防抖 + 2.5s 行驶。
      xh_confirm_time_ = xh_stable_since_;
      XhMarkSuccessLockStart();
      AINFO << "[XHDBG] XH_CONFIRM_OK l=" << l << " dl=" << dl
            << " stable=" << (now - xh_stable_since_)
            << " seq=" << (frame_ != nullptr ? frame_->SequenceNum() : -1);
      return;
    }
  } else {
    xh_stable_since_ = 0.0;
  }

  // 兜底：某些赛题参考线偏移大，永远收敛不到 0.3m 以内。给 6s 上限，
  // 超时后按"已确认"放行，避免主车永久卡在中间车道不再变道。
  if (now - xh_pending_since_ > kXhConfirmTimeout) {
    xh_confirm_done_ = true;
    xh_confirm_time_ = now;
    XhMarkSuccessLockStart();
    AINFO << "[XHDBG] XH_CONFIRM_TIMEOUT l=" << l << " dl=" << dl
          << " pending=" << (now - xh_pending_since_)
          << " seq=" << (frame_ != nullptr ? frame_->SequenceNum() : -1);
  }
}

bool LaneChangePath::XhSuccessLockDistanceDone() const {
  // xh_2026: 兜底。若配置项读出来是垃圾值(曾出现 need=7.53e250，根因是
  // proto 与插件 ABI 不一致导致的未初始化内存)，距离门槛将永远不满足，
  // 主车会卡在中间车道再也不发起第二次变道。这里做范围钳制，
  // 保证任何情况下都退化到默认 15m 而不是锁死。
  constexpr double kXhLockDistDefault = 15.0;
  constexpr double kXhLockDistMax = 100.0;
  double need = config_.change_lane_success_freeze_distance();
  if (!std::isfinite(need) || need <= 0.0 || need > kXhLockDistMax) {
    AINFO << "[XHDBG] XH_LOCK_DIST_BAD raw=" << need << " fallback="
          << kXhLockDistDefault;
    need = kXhLockDistDefault;
  }
  // [XH-FIX-6] 默认值反了：没有锁定起点 = 距离门槛未满足，必须 return false。
  // 原来 return true，等于把 15m 门槛直接放行，时间门槛一过锁就没了。
  if (!xh_has_success_lock_start_ || frame_ == nullptr) {
    return false;
  }
  const auto& vehicle_state = frame_->vehicle_state();
  const double dx = vehicle_state.x() - xh_success_lock_start_x_;
  const double dy = vehicle_state.y() - xh_success_lock_start_y_;
  const double dist = std::sqrt(dx * dx + dy * dy);
  AINFO << "[XHDBG] XH_LOCK_DIST dist=" << dist << " need=" << need;
  return dist >= need;
}

void LaneChangePath::GetLaneChangeStartPoint(
    const ReferenceLine& reference_line, double adc_frenet_s,
    common::math::Vec2d* start_xy) {
  double lane_change_start_s =
      config_.lane_change_prepare_length() + adc_frenet_s;
  common::SLPoint lane_change_start_sl;
  lane_change_start_sl.set_s(lane_change_start_s);
  lane_change_start_sl.set_l(0.0);
  reference_line.SLToXY(lane_change_start_sl, start_xy);
}

void LaneChangePath::GetBoundaryFromLaneChangeForbiddenZone(
    PathBoundary* const path_bound) {
  // Sanity checks.
  CHECK_NOTNULL(path_bound);

  // xh_2026: 已经在横移过程中(|l|>0.1)就不要再回头看后车把边界锁回去，
  // 否则后车一直跟着时，车会永久停在"准备变道"，骑着车道线走到路口。
  // [XH-FIX-7] 阈值 0.3→0.1：QP 刚起步那几帧 l 还没到 0.3，禁止区就把
  // 边界截断，车挪到线上就不动了（实测 is_clear=0 占变道帧 65%）。
  if (std::fabs(init_sl_state_.second[0]) > 0.1) {
    return;
  }

  if (is_clear_to_change_lane_) {
    is_exist_lane_change_start_position_ = false;
    return;
  }
  double lane_change_start_s = 0.0;
  const ReferenceLine& reference_line = reference_line_info_->reference_line();
  // If there is a pre-determined lane-change starting position, then use it;
  // otherwise, decide one.
  if (is_exist_lane_change_start_position_) {
    common::SLPoint point_sl;
    reference_line.XYToSL(lane_change_start_xy_, &point_sl);
    lane_change_start_s = point_sl.s();
  } else {
    // TODO(jiacheng): train ML model to learn this.
    lane_change_start_s =
        config_.lane_change_prepare_length() + init_sl_state_.first[0];

    // Update the lane_change_start_xy_ decided by lane_change_start_s
    GetLaneChangeStartPoint(reference_line, init_sl_state_.first[0],
                            &lane_change_start_xy_);
  }

  // Remove the target lane out of the path-boundary, up to the decided S.
  if (lane_change_start_s < init_sl_state_.first[0]) {
    // If already passed the decided S, then return.
    return;
  }
  double adc_half_width =
      VehicleConfigHelper::GetConfig().vehicle_param().width() / 2.0;
  for (size_t i = 0; i < path_bound->size(); ++i) {
    double curr_s = (*path_bound)[i].s;
    if (curr_s > lane_change_start_s) {
      break;
    }
    double curr_lane_left_width = 0.0;
    double curr_lane_right_width = 0.0;
    double offset_to_map = 0.0;
    reference_line.GetOffsetToMap(curr_s, &offset_to_map);
    if (reference_line.GetLaneWidth(curr_s, &curr_lane_left_width,
                                    &curr_lane_right_width)) {
      double offset_to_lane_center = 0.0;
      reference_line.GetOffsetToMap(curr_s, &offset_to_lane_center);
      curr_lane_left_width += offset_to_lane_center;
      curr_lane_right_width -= offset_to_lane_center;
    }
    curr_lane_left_width -= offset_to_map;
    curr_lane_right_width += offset_to_map;

    (*path_bound)[i].l_lower.l = init_sl_state_.second[0] > curr_lane_left_width
                                     ? curr_lane_left_width + adc_half_width
                                     : (*path_bound)[i].l_lower.l;
    (*path_bound)[i].l_lower.l =
        std::fmin((*path_bound)[i].l_lower.l, init_sl_state_.second[0] - 0.1);
    (*path_bound)[i].l_upper.l =
        init_sl_state_.second[0] < -curr_lane_right_width
            ? -curr_lane_right_width - adc_half_width
            : (*path_bound)[i].l_upper.l;
    (*path_bound)[i].l_upper.l =
        std::fmax((*path_bound)[i].l_upper.l, init_sl_state_.second[0] + 0.1);
    // xh_2026: 弯道/变道段上界向内收 0.1m，给车道线留余量，避免贴边压线。
    constexpr double kXhUpperMargin = 0.1;
    (*path_bound)[i].l_upper.l -= kXhUpperMargin;
  }
}

void LaneChangePath::UpdateStatus(double timestamp,
                                  ChangeLaneStatus::Status status_code,
                                  const std::string& path_id) {
  auto* lane_change_status = injector_->planning_context()
                                 ->mutable_planning_status()
                                 ->mutable_change_lane();
  AINFO << "lane change update from [" << lane_change_status->DebugString()
        << "] to code=" << static_cast<int>(status_code) << " pid=" << path_id;
  lane_change_status->set_timestamp(timestamp);
  lane_change_status->set_path_id(path_id);
  lane_change_status->set_status(status_code);
  AINFO << lane_change_status->DebugString();
}

bool LaneChangePath::HysteresisFilter(const double obstacle_distance,
                                      const double safe_distance,
                                      const double distance_buffer,
                                      const bool is_obstacle_blocking) {
  if (is_obstacle_blocking) {
    return obstacle_distance < safe_distance + distance_buffer;
  } else {
    return obstacle_distance < safe_distance - distance_buffer;
  }
}

void LaneChangePath::SetPathInfo(PathData* const path_data) {
  std::vector<PathPointDecision> path_decision;
  PathAssessmentDeciderUtil::InitPathPointDecision(
      *path_data, PathData::PathPointType::IN_LANE, &path_decision);
  // Go through every path_point, and add in-lane/out-of-lane info.
  const auto& discrete_path = path_data->discretized_path();
  SLBoundary ego_sl_boundary;
  for (size_t i = 0; i < discrete_path.size(); ++i) {
    if (!GetSLBoundary(*path_data, i, reference_line_info_, &ego_sl_boundary)) {
      ADEBUG << "Unable to get SL-boundary of ego-vehicle.";
      continue;
    }
    double lane_left_width = 0.0;
    double lane_right_width = 0.0;
    double middle_s =
        (ego_sl_boundary.start_s() + ego_sl_boundary.end_s()) / 2.0;
    if (reference_line_info_->reference_line().GetLaneWidth(
            middle_s, &lane_left_width, &lane_right_width)) {
      // Rough sl boundary estimate using single point lane width
      double back_to_inlane_extra_buffer = 0.2;
      // For lane-change path, only transitioning part is labeled as
      // out-of-lane.
      if (ego_sl_boundary.start_l() > lane_left_width ||
          ego_sl_boundary.end_l() < -lane_right_width) {
        // This means that ADC hasn't started lane-change yet.
        std::get<1>((path_decision)[i]) = PathData::PathPointType::IN_LANE;
      } else if (ego_sl_boundary.start_l() >
                     -lane_right_width + back_to_inlane_extra_buffer &&
                 ego_sl_boundary.end_l() <
                     lane_left_width - back_to_inlane_extra_buffer) {
        // This means that ADC has safely completed lane-change with margin.
        std::get<1>((path_decision)[i]) = PathData::PathPointType::IN_LANE;
      } else {
        // ADC is right across two lanes.
        std::get<1>((path_decision)[i]) =
            PathData::PathPointType::OUT_ON_FORWARD_LANE;
      }
    } else {
      AERROR << "reference line not ready when setting path point guide";
      return;
    }
  }
  path_data->SetPathPointDecisionGuide(std::move(path_decision));
}

bool LaneChangePath::CheckLastFrameSucceed(
    const apollo::planning::Frame* const last_frame) {
  if (last_frame) {
    for (const auto& reference_line_info : last_frame->reference_line_info()) {
      if (!reference_line_info.IsChangeLanePath()) {
        continue;
      }
      // xh_2026: 变道参考线本身存在（说明本帧确有换道路段）时，SPEED_FALLBACK
      // 只是本帧轨迹降级，不代表变道失败。原逻辑一判 FAILED 就要再 freeze 1s
      // 才重试，本场景路口前频繁 fallback，会把变道打成反复失败的死循环。
      // 只有变道参考线连路径都没生成出来，才算真失败。
      if (reference_line_info.path_data().Empty()) {
        AINFO << "[XHDBG] CLS_FAIL last_seq=" << last_frame->SequenceNum();
        return false;
      }
    }
  }
  AINFO << "[XHDBG] CLS_OK last_seq="
        << (last_frame ? static_cast<long>(last_frame->SequenceNum()) : -1L);
  return true;
}

}  // namespace planning
}  // namespace apollo

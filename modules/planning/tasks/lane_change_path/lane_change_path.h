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

/**
 * @file
 **/

#pragma once

#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include "modules/planning/tasks/lane_change_path/proto/lane_change_path.pb.h"
#include "cyber/plugin_manager/plugin_manager.h"
#include "modules/planning/planning_interface_base/task_base/common/path_generation.h"

namespace apollo {
namespace planning {

enum SidePassDirection { LEFT_BORROW = 1, RIGHT_BORROW = 2 };
class LaneChangePath : public PathGeneration {
 public:
  bool Init(const std::string& config_dir, const std::string& name,
            const std::shared_ptr<DependencyInjector>& injector) override;

 private:
  apollo::common::Status Process(
      Frame* frame, ReferenceLineInfo* reference_line_info) override;

  /**
   * @brief Calculate all path boundaries
   * @param boundary is calculated path boundaries
   */
  bool DecidePathBounds(std::vector<PathBoundary>* boundary);
  /**
   * @brief Optimize paths for each path boundary
   * @param path_boundaries is input path boundaries
   * @param candidate_path_data is output paths
   */
  bool OptimizePath(const std::vector<PathBoundary>& path_boundaries,
                    std::vector<PathData>* candidate_path_data);
  /**
   * @brief Assess the feasibility of each path and select the best one
   * @param candidate_path_data is input paths
   * @param final_path is output the best path
   */
  bool AssessPath(std::vector<PathData>* candidate_path_data,
                  PathData* final_path);
  /**
   * @brief Update lane change status
   */
  void UpdateLaneChangeStatus();
  /**
   * @brief Correct the boundary based on the starting point of lane change
   * @param path_bound is input path bound
   */
  void GetBoundaryFromLaneChangeForbiddenZone(PathBoundary* const path_bound);
  /**
   * @brief Calculate starting point of lane change
   * @param adc_frenet_s is adc current position
   * @param start_xy is output starting point of lane change
   */
  void GetLaneChangeStartPoint(const ReferenceLine& reference_line,
                               double adc_frenet_s,
                               common::math::Vec2d* start_xy);
  /**
   * @brief Determine if the space before and after changing lanes is safe
   */
  bool IsClearToChangeLane(ReferenceLineInfo* reference_line_info);
  /**
   * @brief xh_2026: 中间车道停留期内本车道是否有车快速逼近
   */
  bool XhEgoLaneThreat();
  /**
   * @brief xh_2026: 记录变道成功瞬间的位置，用于锁定距离门槛
   */
  void XhMarkSuccessLockStart();
  /**
   * @brief xh_2026: 成功后是否已沿中间车道走满配置的最小距离
   */
  bool XhSuccessLockDistanceDone() const;
  /**
   * @brief xh_2026: 进入「变道完成确认」状态（id 已变，等横向收敛）
   */
  void XhBeginConfirm(double now);
  /**
   * @brief xh_2026: 每帧推进「变道完成确认」；横向收敛后才开始计停留时间
   */
  void XhTryConfirm(double now);
  /**
   * @brief xh_2026: 清空确认状态（开始新的变道时调用）
   */
  void XhResetConfirm();
  /**
   * @brief Update Planning context lane change status
   */
  void UpdateStatus(double timestamp, ChangeLaneStatus::Status status_code,
                    const std::string& path_id);
  /**
   * @brief Determine whether the obstacle meets the safe distance
   */
  bool HysteresisFilter(const double obstacle_distance,
                        const double safe_distance,
                        const double distance_buffer,
                        const bool is_obstacle_blocking);
  void SetPathInfo(PathData* const path_data);

  bool CheckLastFrameSucceed(const apollo::planning::Frame* const last_frame);

 private:
  LaneChangePathConfig config_;
  bool is_clear_to_change_lane_ = false;
  bool is_exist_lane_change_start_position_ = false;
  // xh_2026: 变道成功后的锁定期内为真；此时不再重新规划变道路径。
  bool is_lane_change_locked_ = false;
  double xh_success_lock_start_x_ = 0.0;
  double xh_success_lock_start_y_ = 0.0;
  bool xh_has_success_lock_start_ = false;
  // xh_2026: 「变道完成确认」状态机（对齐"车道保持→准备→执行中→完成确认"）
  // pending=车道 id 已变但车还在横移；done=横向已收敛，可以开始计停留时间。
  bool xh_confirm_pending_ = false;
  bool xh_confirm_done_ = false;
  double xh_confirm_time_ = 0.0;
  double xh_pending_since_ = 0.0;
  double xh_stable_since_ = 0.0;
  double xh_prev_l_ = 0.0;
  double xh_prev_l_time_ = 0.0;
  bool xh_has_prev_l_ = false;
  // 同一帧内本任务会被 ego/变道两条参考线各调一次，确认判定只算一次
  int xh_last_confirm_seq_ = -1;
  common::math::Vec2d lane_change_start_xy_;
};

CYBER_PLUGIN_MANAGER_REGISTER_PLUGIN(apollo::planning::LaneChangePath, Task)
}  // namespace planning
}  // namespace apollo

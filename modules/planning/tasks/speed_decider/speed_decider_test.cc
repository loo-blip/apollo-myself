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

#include "modules/planning/tasks/speed_decider/speed_decider.h"

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "modules/common/configs/vehicle_config_helper.h"
#include "modules/map/hdmap/hdmap_util.h"
#include "modules/planning/tasks/speed_bounds_decider/st_boundary_mapper.h"

namespace apollo {
namespace planning {

class SpeedDeciderTest : public ::testing::Test {
 protected:
  void SetUp() override {
    old_map_ = FLAGS_map_dir;
    old_drivable_ = FLAGS_use_st_drivable_boundary;
    FLAGS_map_dir = "/maps/xh_2025_contest";
    FLAGS_use_st_drivable_boundary = false;
    common::VehicleConfig vehicle;
    auto* param = vehicle.mutable_vehicle_param();
    param->set_front_edge_to_center(3.89);
    param->set_back_edge_to_center(1.043);
    param->set_left_edge_to_center(1.055);
    param->set_right_edge_to_center(1.055);
    param->set_length(4.933);
    param->set_width(2.11);
    common::VehicleConfigHelper::Init(vehicle);
    FLAGS_map_dir = "/apollo/modules/map/data/xh_2025_contest";
    auto lane = hdmap::HDMapUtil::BaseMap().GetLaneById(
        hdmap::MakeMapId("Lane_1674"));
    ASSERT_NE(nullptr, lane);
    std::vector<ReferencePoint> points;
    for (int i = 0; i <= 1000; ++i) {
      const double lane_s = 125.0 + i * 0.1;
      const auto p = lane->GetSmoothPoint(lane_s);
      points.emplace_back(
          hdmap::MapPathPoint(common::math::Vec2d(p.x(), p.y()),
                             lane->Heading(lane_s),
                             hdmap::LaneWaypoint(lane, lane_s)),
          0.0, 0.0);
    }
    info_.reset(new ReferenceLineInfo(common::VehicleState(),
                                      common::TrajectoryPoint(),
                                      ReferenceLine(points),
                                      hdmap::RouteSegments()));
    decider_.reference_line_ = &info_->reference_line();
    decider_.reference_line_info_ = info_.get();
    decider_.injector_ = std::make_shared<DependencyInjector>();
    front_s_ = 10.0 + common::VehicleConfigHelper::GetConfig()
                         .vehicle_param().front_edge_to_center();
    decider_.adc_sl_boundary_.set_end_s(front_s_);
    decider_.adc_sl_boundary_.set_start_s(9.0);
    decider_.init_point_.set_v(0.773848);
    // 录制失败帧：CW STOP 允许前进 3.081423 m，行人原始 ST 下界
    // 为 5.99 m。通用 6 m 停车距离曾使最终 STOP 下界变成 0。
    stop_s_ = front_s_ + 3.081423;
  }

  void TearDown() override {
    FLAGS_map_dir = old_map_;
    FLAGS_use_st_drivable_boundary = old_drivable_;
  }

  STBoundary Boundary(double lower, double upper,
                      STBoundary::BoundaryType type) {
    STBoundary result({{STPoint(lower, 0.0), STPoint(upper, 0.0)},
                       {STPoint(lower, 7.0), STPoint(upper, 7.0)}});
    result.SetBoundaryType(type);
    return result;
  }

  Obstacle* AddPedestrian(double collision_s = 5.99,
                         double physical_gap = 3.0,
                         bool is_static = true) {
    perception::PerceptionObstacle perception;
    perception.set_id(3060);
    perception.set_type(perception::PerceptionObstacle::PEDESTRIAN);
    const auto point = info_->reference_line().GetReferencePoint(
        stop_s_ + physical_gap + 0.5);
    perception.mutable_position()->set_x(point.x());
    perception.mutable_position()->set_y(point.y());
    perception.set_theta(point.heading());
    perception.set_length(1.0);
    perception.set_width(1.0);
    perception.set_height(1.8);
    if (!is_static) {
      perception.mutable_velocity()->set_y(0.5);
    }
    Obstacle obstacle("3060_0", perception,
                      prediction::ObstaclePriority::NORMAL, is_static);
    SLBoundary sl;
    sl.set_start_s(stop_s_ + physical_gap);
    sl.set_end_s(sl.start_s() + 1.0);
    obstacle.SetPerceptionSlBoundary(sl);
    obstacle.set_path_st_boundary(
        Boundary(collision_s, collision_s + 2.0,
                 STBoundary::BoundaryType::UNKNOWN));
    return info_->path_decision()->AddObstacle(obstacle);
  }

  void AddWall(const std::string& id = "CW_Crosswalk_62",
               const std::string& waiting = "3060_0",
               StopReasonCode reason = STOP_REASON_CROSSWALK) {
    const auto point = info_->reference_line().GetReferencePoint(stop_s_);
    const auto wall_point =
        info_->reference_line().GetReferencePoint(stop_s_ + 1.8);
    auto wall = Obstacle::CreateStaticVirtualObstacles(
        id, common::math::Box2d(
                common::math::Vec2d(wall_point.x(), wall_point.y()),
                wall_point.heading(), 0.1, 4.0));
    ObjectDecisionType decision;
    auto* stop = decision.mutable_stop();
    stop->set_reason_code(reason);
    stop->set_distance_s(-1.8);
    stop->mutable_stop_point()->set_x(point.x());
    stop->mutable_stop_point()->set_y(point.y());
    stop->set_stop_heading(point.heading());
    stop->add_wait_for_obstacle(waiting);
    wall->AddLongitudinalDecision("CROSSWALK", decision);
    wall->set_path_st_boundary(
        Boundary(3.081423, 90.0, STBoundary::BoundaryType::STOP));
    ASSERT_NE(nullptr, info_->path_decision()->AddObstacle(*wall));
  }

  bool Coordinate(const Obstacle& obstacle) {
    ObjectDecisionType decision;
    return decider_.CreateCrosswalkStopDecision(obstacle, &decision);
  }

  void RunDecisions(bool stop_for_pedestrian = false) {
    decider_.config_.set_is_stop_for_pedestrain(stop_for_pedestrian);
    SpeedData speed;
    speed.AppendSpeedPoint(0.0, 0.0, 0.773848, -0.170971, 0.0);
    speed.AppendSpeedPoint(3.0, 7.0, 0.0, 0.0, 0.0);
    ASSERT_TRUE(decider_.MakeObjectDecision(speed, info_->path_decision()).ok());
  }

  void MoveVehicleFront(double front_s) {
    decider_.adc_sl_boundary_.set_end_s(front_s);
  }

  double StopS(const Obstacle& obstacle) {
    common::SLPoint sl;
    EXPECT_TRUE(info_->reference_line().XYToSL(
        obstacle.LongitudinalDecision().stop().stop_point(), &sl));
    return sl.s();
  }

  void CheckFinalBoundary() {
    auto* path = info_->mutable_path_data();
    path->SetReferenceLine(&info_->reference_line());
    std::vector<common::PathPoint> points;
    for (int i = 0; i <= 80; ++i) {
      common::PathPoint p;
      const auto point = info_->reference_line().GetReferencePoint(10.0 + i);
      p.set_x(point.x());
      p.set_y(point.y());
      p.set_s(i);
      p.set_theta(point.heading());
      points.push_back(p);
    }
    ASSERT_TRUE(path->SetDiscretizedPath(DiscretizedPath(points)));
    // 最终边界生成前与 SpeedBoundsDecider 一致，清除先验 ST。
    info_->path_decision()->EraseStBoundaries();
    SpeedBoundsDeciderConfig config;
    STBoundaryMapper mapper(config, info_->reference_line(), *path, 80.0,
                            7.0, decider_.injector_);
    ASSERT_TRUE(mapper.ComputeSTBoundary(info_->path_decision()).ok());
    bool found_stop = false;
    for (const auto* obstacle : info_->path_decision()->obstacles().Items()) {
      const auto& boundary = obstacle->path_st_boundary();
      if (!boundary.IsEmpty() &&
          boundary.boundary_type() == STBoundary::BoundaryType::STOP) {
        EXPECT_NEAR(3.081423, boundary.min_s(), 1e-6);
        found_stop = true;
      }
    }
    EXPECT_TRUE(found_stop);
  }

  std::string old_map_;
  bool old_drivable_ = false;
  double front_s_ = 0.0;
  double stop_s_ = 0.0;
  std::unique_ptr<ReferenceLineInfo> info_;
  SpeedDecider decider_;
};

TEST_F(SpeedDeciderTest, StaticPedestrianKeepsCrosswalkStopAndPositiveST) {
  auto* pedestrian = AddPedestrian();
  AddWall();
  RunDecisions();
  ASSERT_TRUE(pedestrian->LongitudinalDecision().has_stop());
  EXPECT_NEAR(stop_s_, StopS(*pedestrian), 1e-6);
  EXPECT_EQ(STOP_REASON_CROSSWALK,
            pedestrian->LongitudinalDecision().stop().reason_code());
  CheckFinalBoundary();
}

TEST_F(SpeedDeciderTest, MovingPedestrianKeepsSameStop) {
  auto* pedestrian = AddPedestrian(5.99, 3.0, false);
  AddWall();
  RunDecisions(true);
  ASSERT_TRUE(pedestrian->LongitudinalDecision().has_stop());
  EXPECT_NEAR(stop_s_, StopS(*pedestrian), 1e-6);
  CheckFinalBoundary();
}

TEST_F(SpeedDeciderTest, DefaultConfigMovingPedestrianKeepsSameStop) {
  auto* pedestrian = AddPedestrian(5.99, 3.0, false);
  AddWall();
  RunDecisions();
  ASSERT_TRUE(pedestrian->LongitudinalDecision().has_stop());
  EXPECT_NEAR(stop_s_, StopS(*pedestrian), 1e-6);
  CheckFinalBoundary();
}

TEST_F(SpeedDeciderTest, PredictedIncursionRetainsOriginalEarlierStop) {
  auto* pedestrian = AddPedestrian(3.5);
  AddWall();
  EXPECT_FALSE(Coordinate(*pedestrian));
  RunDecisions();
  ASSERT_TRUE(pedestrian->LongitudinalDecision().has_stop());
  EXPECT_LT(StopS(*pedestrian), stop_s_);
}

TEST_F(SpeedDeciderTest, CurrentFootprintTooCloseRejectsCoordination) {
  auto* pedestrian = AddPedestrian(5.99, 0.5);
  AddWall();
  EXPECT_FALSE(Coordinate(*pedestrian));
}

TEST_F(SpeedDeciderTest, OtherMapRetainsOriginalStop) {
  auto* pedestrian = AddPedestrian();
  AddWall();
  FLAGS_map_dir = "/maps/other";
  EXPECT_FALSE(Coordinate(*pedestrian));
  RunDecisions();
  ASSERT_TRUE(pedestrian->LongitudinalDecision().has_stop());
  EXPECT_LT(StopS(*pedestrian), stop_s_);
}

TEST_F(SpeedDeciderTest, CanonicalMapWithTrailingSlashIsSupported) {
  auto* pedestrian = AddPedestrian();
  AddWall();
  FLAGS_map_dir = "/maps/Xh_2026_contest/";
  EXPECT_TRUE(Coordinate(*pedestrian));
}

TEST_F(SpeedDeciderTest, NoWallRetainsOriginalStop) {
  auto* pedestrian = AddPedestrian();
  EXPECT_FALSE(Coordinate(*pedestrian));
  RunDecisions();
  ASSERT_TRUE(pedestrian->LongitudinalDecision().has_stop());
  EXPECT_LT(StopS(*pedestrian), stop_s_);
}

TEST_F(SpeedDeciderTest, UnrelatedPedestrianIsNotCoordinated) {
  auto* pedestrian = AddPedestrian();
  AddWall("CW_Crosswalk_62", "another_pedestrian");
  EXPECT_FALSE(Coordinate(*pedestrian));
}

TEST_F(SpeedDeciderTest, OtherCrosswalkIsNotCoordinated) {
  auto* pedestrian = AddPedestrian();
  AddWall("CW_Crosswalk_63");
  EXPECT_FALSE(Coordinate(*pedestrian));
}

TEST_F(SpeedDeciderTest, TrafficLightStopIsNotCoordinated) {
  auto* pedestrian = AddPedestrian();
  AddWall("CW_Crosswalk_62", "3060_0", STOP_REASON_SIGNAL);
  EXPECT_FALSE(Coordinate(*pedestrian));
}

TEST_F(SpeedDeciderTest, MissingPriorWallBoundaryRejectsCoordination) {
  auto* pedestrian = AddPedestrian();
  AddWall();
  info_->path_decision()->Find("CW_Crosswalk_62")->EraseStBoundary();
  EXPECT_FALSE(Coordinate(*pedestrian));
}

TEST_F(SpeedDeciderTest, WallBehindVehicleRejectsCoordination) {
  auto* pedestrian = AddPedestrian();
  AddWall();
  MoveVehicleFront(stop_s_ + 0.1);
  EXPECT_FALSE(Coordinate(*pedestrian));
}

TEST_F(SpeedDeciderTest, DrivableBoundaryModeRejectsCoordination) {
  auto* pedestrian = AddPedestrian();
  AddWall();
  FLAGS_use_st_drivable_boundary = true;
  EXPECT_FALSE(Coordinate(*pedestrian));
}

TEST_F(SpeedDeciderTest, ExistingEarlierPedestrianDecisionIsPreserved) {
  auto* pedestrian = AddPedestrian();
  AddWall();
  ObjectDecisionType earlier;
  earlier.mutable_stop()->mutable_stop_point()->set_x(stop_s_ - 2.0);
  earlier.mutable_stop()->set_distance_s(-5.0);
  pedestrian->AddLongitudinalDecision("other_task", earlier);
  RunDecisions();
  EXPECT_DOUBLE_EQ(stop_s_ - 2.0,
                   pedestrian->LongitudinalDecision().stop().stop_point().x());
}

}  // namespace planning
}  // namespace apollo

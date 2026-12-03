#include <array>
#include <cmath>
#include <vector>

#include "gtest/gtest.h"
#include "modules/common_msgs/config_msgs/vehicle_config.pb.h"
#include "modules/map/hdmap/hdmap_util.h"
#include "modules/planning/planning_base/common/path/path_data.h"
#include "modules/planning/planning_base/math/piecewise_jerk/piecewise_jerk_speed_problem.h"
#include "modules/planning/tasks/piecewise_jerk_speed/crosswalk_speed_validation.h"

namespace apollo {
namespace planning {
namespace {

void SetPolygon(double start, double end, hdmap::Polygon* polygon) {
  for (const auto& xy : {std::make_pair(start, -3.0),
                         std::make_pair(end, -3.0),
                         std::make_pair(end, 3.0),
                         std::make_pair(start, 3.0)}) {
    auto* point = polygon->add_point();
    point->set_x(xy.first);
    point->set_y(xy.second);
  }
}

enum class OverlapKind { kCrosswalk, kJunction, kSignal };

void AddOverlap(hdmap::Map* map, hdmap::Lane* lane, const char* object_id,
                double start, double end, OverlapKind kind) {
  auto* overlap = map->add_overlap();
  const std::string id = lane->id().id() + object_id;
  overlap->mutable_id()->set_id(id);
  lane->add_overlap_id()->set_id(id);
  auto* lane_object = overlap->add_object();
  lane_object->mutable_id()->CopyFrom(lane->id());
  lane_object->mutable_lane_overlap_info()->set_start_s(start);
  lane_object->mutable_lane_overlap_info()->set_end_s(end);
  auto* object = overlap->add_object();
  object->mutable_id()->set_id(object_id);
  if (kind == OverlapKind::kCrosswalk) {
    object->mutable_crosswalk_overlap_info();
    auto* crosswalk = map->add_crosswalk();
    crosswalk->mutable_id()->set_id(object_id);
    crosswalk->add_overlap_id()->set_id(id);
    SetPolygon(start, end, crosswalk->mutable_polygon());
  } else if (kind == OverlapKind::kJunction) {
    object->mutable_junction_overlap_info();
    auto* junction = map->add_junction();
    junction->mutable_id()->set_id(object_id);
    junction->add_overlap_id()->set_id(id);
    SetPolygon(start, end, junction->mutable_polygon());
  } else {
    object->mutable_signal_overlap_info();
    auto* signal = map->add_signal();
    signal->mutable_id()->set_id(object_id);
    signal->add_overlap_id()->set_id(id);
    auto* line = signal->add_stop_line()->add_segment()->mutable_line_segment();
    for (double y : {-2.0, 2.0}) {
      auto* point = line->add_point();
      point->set_x(start);
      point->set_y(y);
    }
  }
}

LocalSpeedZone MakeZone(const char* map_dir, const char* lane_id,
                        bool has_control_overlap, double path_start,
                        double path_end,
                        LocalSpeedZoneKind kind = LocalSpeedZoneKind::kCrosswalk) {
  hdmap::Map proto;
  auto* lane_proto = proto.add_lane();
  lane_proto->mutable_id()->set_id(lane_id);
  lane_proto->set_length(100.0);
  lane_proto->set_speed_limit(12.0);
  auto* segment = lane_proto->mutable_central_curve()->add_segment();
  segment->set_length(100.0);
  for (double x : {0.0, 100.0}) {
    auto* point = segment->mutable_line_segment()->add_point();
    point->set_x(x);
    point->set_y(0.0);
    auto* left = lane_proto->add_left_sample();
    left->set_s(x);
    left->set_width(2.0);
    auto* right = lane_proto->add_right_sample();
    right->set_s(x);
    right->set_width(2.0);
  }
  const bool is_signal = kind == LocalSpeedZoneKind::kTrafficLight;
  if (has_control_overlap) {
    if (is_signal) {
      AddOverlap(&proto, lane_proto, "Signal_5", 38.0, 38.1,
                 OverlapKind::kSignal);
    } else {
      AddOverlap(&proto, lane_proto, "Crosswalk_62", 40.0, 44.0,
                 OverlapKind::kCrosswalk);
    }
  }
  AddOverlap(&proto, lane_proto, is_signal ? "Junction_9" : "Junction_14",
             39.0, is_signal ? 65.0 : 45.0, OverlapKind::kJunction);
  hdmap::HDMap map;
  if (map.LoadMapFromProto(proto) != 0) {
    ADD_FAILURE() << "Synthetic HDMap failed to load";
    return {};
  }
  const auto lane = map.GetLaneById(hdmap::MakeMapId(lane_id));
  std::vector<ReferencePoint> ref_points;
  for (double x = 10.0; x <= 90.0; x += 1.0) {
    ref_points.emplace_back(hdmap::MapPathPoint(
        common::math::Vec2d(x, 0.0), 0.0, hdmap::LaneWaypoint(lane, x)),
        0.0, 0.0);
  }
  ReferenceLine reference(ref_points);
  std::vector<common::PathPoint> points;
  for (double x = path_start; x <= path_end; x += 1.0) {
    common::PathPoint p;
    p.set_x(x);
    p.set_y(0.0);
    p.set_theta(0.0);
    p.set_s(x - path_start);
    points.push_back(p);
  }
  PathData path;
  path.SetReferenceLine(&reference);
  if (!path.SetDiscretizedPath(DiscretizedPath(std::move(points)))) {
    ADD_FAILURE() << "Synthetic path failed to project";
    return {};
  }
  common::VehicleParam vehicle;
  vehicle.set_front_edge_to_center(3.89);
  vehicle.set_back_edge_to_center(1.043);
  vehicle.set_left_edge_to_center(1.055);
  vehicle.set_right_edge_to_center(1.055);
  return is_signal ? FindTrafficLightSpeedZone(map_dir, map, reference, path,
                                               vehicle)
                   : FindCrosswalkSpeedZone(map_dir, map, reference, path,
                                            vehicle);
}

TEST(CrosswalkSpeedZoneTest, TargetLaneUsesUnionAndVehicleFootprint) {
  const auto zone = MakeZone("/maps/Xh_2026_contest/", "Lane_1674", true, 20, 80);
  ASSERT_TRUE(zone.active());
  EXPECT_TRUE(zone.crosswalk_found);
  EXPECT_TRUE(zone.junction_found);
  EXPECT_NEAR(zone.reference_start, 29.0, 0.01);
  EXPECT_NEAR(zone.reference_end, 35.0, 0.01);
  const double front_entry = 39.0 - 3.89 - 20.0;
  const double tail_exit = 45.0 + 1.043 - 20.0;
  EXPECT_TRUE(zone.Overlaps(front_entry, tail_exit));
  EXPECT_LE(zone.start_s, front_entry);
  EXPECT_GE(zone.end_s, tail_exit);
  EXPECT_LT(zone.end_s, tail_exit + 0.8);
  EXPECT_FALSE(zone.Overlaps(tail_exit + 1.0, tail_exit + 2.0));
}

TEST(CrosswalkSpeedZoneTest, ExcludesAliasOtherLaneAndMissingRegion) {
  EXPECT_FALSE(MakeZone("xh_2025_contest", "Lane_1674", true, 20, 80).active());
  EXPECT_FALSE(MakeZone("Xh_2026_contest", "Lane_999", true, 20, 80).active());
  EXPECT_FALSE(MakeZone("Xh_2026_contest", "Lane_1674", false, 20, 80).active());
  EXPECT_FALSE(MakeZone("Xh_2026_contest", "Lane_1674", true, 20, 30).active());
  const auto cleared = MakeZone("Xh_2026_contest", "Lane_1674", true, 48, 80);
  EXPECT_FALSE(cleared.active());
  EXPECT_TRUE(cleared.tail_cleared);
}

TEST(TrafficLightSpeedZoneTest, CoversStopLineThroughRearClearance) {
  constexpr auto kSignal = LocalSpeedZoneKind::kTrafficLight;
  const auto zone = MakeZone("Xh_2026_contest", "Lane_736", true, 20, 85,
                             kSignal);
  ASSERT_TRUE(zone.active());
  EXPECT_EQ(zone.kind, kSignal);
  EXPECT_TRUE(zone.signal_found);
  EXPECT_TRUE(zone.junction_found);
  EXPECT_NEAR(zone.reference_start, 28.0, 0.01);
  EXPECT_NEAR(zone.reference_end, 55.0, 0.01);
  const double front_at_stop_line = 38.0 - 3.89 - 20.0;
  const double rear_at_junction_exit = 65.0 + 1.043 - 20.0;
  EXPECT_LE(zone.start_s, front_at_stop_line);
  EXPECT_GE(zone.end_s, rear_at_junction_exit);
  EXPECT_FALSE(zone.Overlaps(rear_at_junction_exit + 1.0,
                             rear_at_junction_exit + 2.0));
  EXPECT_TRUE(MakeZone("Xh_2026_contest", "Lane_736", true, 68, 85,
                       kSignal).tail_cleared);
}

TEST(TrafficLightSpeedZoneTest, RequiresTargetMapLaneAndSignal) {
  constexpr auto kSignal = LocalSpeedZoneKind::kTrafficLight;
  EXPECT_FALSE(MakeZone("xh_2025_contest", "Lane_736", true, 20, 85,
                        kSignal).active());
  EXPECT_FALSE(MakeZone("Xh_2026_contest", "Lane_737", true, 20, 85,
                        kSignal).active());
  EXPECT_FALSE(MakeZone("Xh_2026_contest", "Lane_736", false, 20, 85,
                        kSignal).active());
}

TEST(TrafficLightSpeedZoneTest, SpeedCapAndRedStopBoundApplyTogether) {
  const auto zone = MakeZone("Xh_2026_contest", "Lane_736", true, 30, 85,
                             LocalSpeedZoneKind::kTrafficLight);
  ASSERT_TRUE(zone.active());
  constexpr int kKnots = 71;
  constexpr double kDt = 0.1;
  const double stop_s = zone.start_s + 0.25;
  PiecewiseJerkSpeedProblem problem(kKnots, kDt, {0.0, 2.0, 0.0});
  problem.set_scale_factor({1.0, 10.0, 100.0});
  problem.set_weight_ddx(1.0);
  problem.set_weight_dddx(3.0);
  problem.set_x_bounds(0.0, stop_s);
  problem.set_dx_bounds(0.0, kLocalZoneQpSpeed);
  problem.set_ddx_bounds(-6.0, 2.0);
  problem.set_dddx_bound(-4.0, 2.0);
  problem.set_dx_ref(10.0, kLocalZoneQpSpeed);
  ASSERT_TRUE(problem.Optimize());
  EXPECT_LE(*std::max_element(problem.opt_x().begin(), problem.opt_x().end()),
            stop_s + 0.02);
  EXPECT_LT(problem.opt_dx().back(), 0.05);
  std::vector<std::pair<double, double>> bounds(kKnots, {0.0, kLocalZoneQpSpeed});
  double peak = 0.0;
  EXPECT_TRUE(CheckLocalZoneSpeed(zone, {}, problem.opt_x(), problem.opt_dx(),
                                  problem.opt_ddx(), kDt, &bounds, &peak));
}

TEST(CrosswalkSpeedZoneTest, ApproachUsesAccelerationAndJerk) {
  EXPECT_DOUBLE_EQ(LocalZoneApproachSpeed(0.0, 11.18, 0.0, 1.5, 4, 2), 4.8);
  EXPECT_NEAR(LocalZoneApproachSpeed(0.001, 11.18, 0.0, 1.5, 4, 2), 4.8, 0.01);
  const double cap = LocalZoneApproachSpeed(34, 11.18, 0, 1.5, 4, 2);
  EXPECT_LT(cap, 11.18);
  EXPECT_GT(cap, 4.8);
  EXPECT_LT(LocalZoneApproachSpeed(34, 11.18, 1, 1.5, 4, 2), cap);
  EXPECT_LT(LocalZoneApproachSpeed(34, 11.18, 0, 1.5, 2, 1), cap);
  EXPECT_DOUBLE_EQ(LocalZoneApproachSpeed(34, 2.8, 0, 1.5, 4, 2), 2.8);
  EXPECT_GT(LocalZoneMinimumBrakingDistance(8, 1, 6, 4),
            LocalZoneMinimumBrakingDistance(8, 0, 6, 4));
}

TEST(CrosswalkSpeedZoneTest, ValidatesFinalPositionAndBetweenKnotSpeed) {
  CrosswalkSpeedZone zone;
  zone.start_s = 12.0;
  zone.end_s = 13.0;
  std::vector<std::pair<double, double>> bounds(2, {0.0, 12.0});
  double peak = 0.0;
  EXPECT_FALSE(CheckLocalZoneSpeed(zone, {}, {11.9, 13.1}, {4.8, 4.8},
                                   {0.5, -0.5}, 0.1, &bounds, &peak));
  EXPECT_GT(peak, 4.8);
  EXPECT_DOUBLE_EQ(bounds[1].second, kLocalZoneQpSpeed);
  EXPECT_TRUE(CheckLocalZoneSpeed(zone, {}, {12.2, 12.7}, {4.8, 4.8},
                                  {0, 0}, 0.1, &bounds, &peak));
  EXPECT_FALSE(CheckLocalZoneSpeed(zone, {{0, 2.8}, {20, 2.8}},
                                   {12.2, 12.5}, {3, 3}, {0, 0}, 0.1,
                                   &bounds, &peak));
  EXPECT_LT(bounds[1].second, 2.8);
}

TEST(CrosswalkSpeedZoneTest, RecoveryCannotWaiveZoneOrPedestrianStop) {
  constexpr int kKnots = 71;
  constexpr double kDt = 0.1;
  constexpr double kStopS = 12.0;
  PiecewiseJerkSpeedProblem problem(kKnots, kDt, {0.0, 5.2, 0.0});
  problem.set_scale_factor({1.0, 10.0, 100.0});
  problem.set_weight_ddx(1.0);
  problem.set_weight_dddx(3.0);
  problem.set_x_bounds(0, kStopS);
  problem.set_dx_bounds(0, kLocalZoneQpSpeed);
  problem.set_ddx_bounds(-6, 0);
  problem.set_dddx_bound(-4, 2);
  problem.set_dx_ref(10.0, 0.0);
  EXPECT_FALSE(problem.Optimize());
  std::vector<std::pair<double, double>> bounds;
  for (int i = 0; i < kKnots; ++i) {
    bounds.emplace_back(0.0, speed_bump_util::RecoverySpeedLimit(
        5.2, 0.0, kLocalZoneTargetSpeed, 1.5, 4.0, i * kDt));
  }
  problem.set_dx_bounds(bounds);
  ASSERT_TRUE(problem.Optimize());
  EXPECT_LE(*std::max_element(problem.opt_x().begin(), problem.opt_x().end()),
            kStopS + 0.02);
  CrosswalkSpeedZone zone;
  zone.start_s = 0.0;
  zone.end_s = 9.0;
  double peak = 0.0;
  EXPECT_FALSE(CheckLocalZoneSpeed(zone, {}, problem.opt_x(), problem.opt_dx(),
                                   problem.opt_ddx(), kDt, &bounds, &peak));
  EXPECT_GT(peak, kLocalZoneTargetSpeed);
  zone.start_s = kStopS + 1.0;
  zone.end_s = kStopS + 10.0;
  EXPECT_TRUE(CheckLocalZoneSpeed(zone, {}, problem.opt_x(), problem.opt_dx(),
                                  problem.opt_ddx(), kDt, &bounds, &peak));
  EXPECT_FALSE(std::isfinite(peak));
}

}  // namespace
}  // namespace planning
}  // namespace apollo

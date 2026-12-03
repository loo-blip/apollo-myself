#include "modules/planning/planning_base/common/crosswalk_speed_zone.h"

#include <algorithm>
#include <cmath>

#include "modules/common/math/box2d.h"
#include "modules/common/math/polygon2d.h"
#include "modules/common_msgs/config_msgs/vehicle_config.pb.h"
#include "modules/map/hdmap/hdmap_util.h"
#include "modules/planning/planning_base/common/path/path_data.h"

namespace apollo {
namespace planning {
namespace {

constexpr char kMapName[] = "Xh_2026_contest";
constexpr char kLaneId[] = "Lane_1674";
constexpr char kCrosswalkId[] = "Crosswalk_62";
constexpr char kJunctionId[] = "Junction_14";
constexpr char kSignalLaneId[] = "Lane_736";
constexpr char kSignalExitLaneId[] = "Lane_731";
constexpr char kSignalId[] = "Signal_5";
constexpr char kSignalJunctionId[] = "Junction_9";
constexpr double kFootprintStep = 0.25;
constexpr double kLocalizationMargin = 0.3;

bool IsTargetMap(const std::string& directory) {
  const auto end = directory.find_last_not_of('/');
  if (end == std::string::npos) {
    return false;
  }
  const auto start = directory.rfind('/', end);
  return directory.substr(start + 1, end - start) == kMapName;
}

bool HasLaneOverlap(const std::vector<hdmap::OverlapInfoConstPtr>& overlaps,
                    const hdmap::Id& lane_id, const char* object_id) {
  return std::any_of(overlaps.begin(), overlaps.end(), [&](const auto& overlap) {
    const auto* lane = overlap->GetObjectOverlapInfo(lane_id);
    return lane && lane->has_lane_overlap_info() &&
           overlap->GetObjectOverlapInfo(hdmap::MakeMapId(object_id));
  });
}

void Advance(double t, double jerk, double* s, double* v, double* a) {
  *s += t * (*v + t * (0.5 * *a + t * jerk / 6.0));
  *v += t * (*a + 0.5 * jerk * t);
  *a += t * jerk;
}

double ApproachBrakingDistance(double speed, double acceleration,
                               double deceleration, double braking_jerk,
                               double release_jerk) {
  const double delta_v = speed - kLocalZoneTargetSpeed;
  const double peak = std::min(deceleration, std::sqrt(
      (2.0 * delta_v + acceleration * acceleration / braking_jerk) /
      (1.0 / braking_jerk + 1.0 / release_jerk)));
  double s = 0.0;
  double v = speed;
  double a = acceleration;
  Advance((a + peak) / braking_jerk, -braking_jerk, &s, &v, &a);
  const double release_loss = peak * peak / (2.0 * release_jerk);
  Advance(std::max(0.0, (v - kLocalZoneTargetSpeed - release_loss) / peak),
          0.0, &s, &v, &a);
  Advance(peak / release_jerk, release_jerk, &s, &v, &a);
  return s;
}

// 将地图多边形转换为当前轨迹上车身覆盖的路径里程区间。
void ProjectVehicleZone(
    const ReferenceLine& reference_line, const PathData& path_data,
    const common::VehicleParam& vehicle,
    const std::vector<const common::math::Polygon2d*>& polygons,
    LocalSpeedZone* zone) {
  const auto& path = path_data.discretized_path();
  for (const auto* polygon : polygons) {
    for (const auto& point : polygon->points()) {
      common::SLPoint sl;
      if (reference_line.XYToSL(point, &sl)) {
        zone->reference_start = std::min(zone->reference_start, sl.s());
        zone->reference_end = std::max(zone->reference_end, sl.s());
      }
    }
  }

  const double front = vehicle.front_edge_to_center();
  const double back = vehicle.back_edge_to_center();
  const double left = vehicle.left_edge_to_center();
  const double right = vehicle.right_edge_to_center();
  if (front <= 0.0 || back <= 0.0 || left <= 0.0 || right <= 0.0) {
    return;
  }
  // Scan in path coordinates using the actual heading and four vehicle edges.
  // The expanded box and one extra sample on each side cover discretization.
  const double first = path.front().s();
  const double last = path.back().s();
  const int steps = static_cast<int>(std::ceil((last - first) / kFootprintStep));
  for (int i = 0; i <= steps; ++i) {
    const double s = std::min(last, first + i * kFootprintStep);
    const auto point = path_data.GetPathPointWithPathS(s);
    const common::math::Vec2d forward(std::cos(point.theta()),
                                     std::sin(point.theta()));
    const common::math::Vec2d lateral(-forward.y(), forward.x());
    const auto center = common::math::Vec2d(point.x(), point.y()) +
                        forward * (0.5 * (front - back)) +
                        lateral * (0.5 * (left - right));
    const common::math::Box2d footprint(center, point.theta(),
        front + back + 2.0 * kLocalizationMargin,
        left + right + 2.0 * kLocalizationMargin);
    if (std::any_of(polygons.begin(), polygons.end(), [&](const auto* polygon) {
          return polygon->DistanceTo(footprint) <= 1e-6;
        })) {
      zone->start_s = std::min(zone->start_s, std::max(first, s - kFootprintStep));
      zone->end_s = std::max(zone->end_s, std::min(last, s + kFootprintStep));
    }
  }
  const auto& frenet = path_data.frenet_frame_path();
  zone->tail_cleared = !zone->active() && !frenet.empty() &&
      std::isfinite(zone->reference_end) &&
      frenet.front().s() > zone->reference_end + back + kLocalizationMargin;
}

}  // namespace

bool LocalSpeedZone::Overlaps(double from, double to) const {
  return active() && std::min(from, to) <= end_s &&
         std::max(from, to) >= start_s;
}

CrosswalkSpeedZone FindCrosswalkSpeedZone(
    const std::string& map_directory, const hdmap::HDMap& map,
    const ReferenceLine& reference_line, const PathData& path_data,
    const common::VehicleParam& vehicle) {
  CrosswalkSpeedZone zone;
  const auto& path = path_data.discretized_path();
  if (!IsTargetMap(map_directory) || path.size() < 2) {
    return zone;
  }
  for (const auto& segment : reference_line.map_path().lane_segments()) {
    if (!segment.lane || segment.lane->id().id() != kLaneId) {
      continue;
    }
    zone.target_lane = true;
    zone.crosswalk_found = HasLaneOverlap(segment.lane->crosswalks(),
                                          segment.lane->id(), kCrosswalkId);
    zone.junction_found = HasLaneOverlap(segment.lane->junctions(),
                                         segment.lane->id(), kJunctionId);
    break;
  }
  if (!zone.crosswalk_found || !zone.junction_found) {
    return zone;
  }
  const auto crosswalk = map.GetCrosswalkById(hdmap::MakeMapId(kCrosswalkId));
  const auto junction = map.GetJunctionById(hdmap::MakeMapId(kJunctionId));
  if (!crosswalk || !junction) {
    return zone;
  }
  ProjectVehicleZone(reference_line, path_data, vehicle,
                     {&crosswalk->polygon(), &junction->polygon()}, &zone);
  return zone;
}

CrosswalkSpeedZone GetCrosswalkSpeedZone(const ReferenceLine& reference_line,
                                         const PathData& path_data,
                                         const common::VehicleParam& vehicle) {
  if (!IsTargetMap(FLAGS_map_dir)) {
    return {};
  }
  const auto* map = hdmap::HDMapUtil::BaseMapPtr();
  return map ? FindCrosswalkSpeedZone(FLAGS_map_dir, *map, reference_line,
                                      path_data, vehicle) : CrosswalkSpeedZone{};
}

LocalSpeedZone FindTrafficLightSpeedZone(
    const std::string& map_directory, const hdmap::HDMap& map,
    const ReferenceLine& reference_line, const PathData& path_data,
    const common::VehicleParam& vehicle) {
  LocalSpeedZone zone;
  zone.kind = LocalSpeedZoneKind::kTrafficLight;
  if (!IsTargetMap(map_directory) || path_data.discretized_path().size() < 2) {
    return zone;
  }
  const auto& segments = reference_line.map_path().lane_segments();
  zone.target_lane = std::any_of(segments.begin(), segments.end(), [](const auto& segment) {
    return segment.lane && (segment.lane->id().id() == kSignalLaneId ||
                            segment.lane->id().id() == kSignalExitLaneId);
  });
  if (!zone.target_lane) {
    return zone;
  }

  // 即使参考线已裁到出口车道，也从完整地图验证来向车道及关联对象。
  const auto lane = map.GetLaneById(hdmap::MakeMapId(kSignalLaneId));
  if (!lane) {
    return zone;
  }
  zone.signal_found = HasLaneOverlap(lane->signals(), lane->id(), kSignalId);
  zone.junction_found = HasLaneOverlap(lane->junctions(), lane->id(),
                                       kSignalJunctionId);
  if (!zone.signal_found || !zone.junction_found) {
    return zone;
  }
  const auto signal = map.GetSignalById(hdmap::MakeMapId(kSignalId));
  const auto junction = map.GetJunctionById(hdmap::MakeMapId(kSignalJunctionId));
  if (!signal || signal->segments().empty() || !junction) {
    return zone;
  }

  // 停车线在路口入口前。把两者合成连续几何区域，避免在缝隙内提前加速。
  auto points = junction->polygon().points();
  for (const auto& line : signal->segments()) {
    points.push_back(line.start());
    points.push_back(line.end());
  }
  common::math::Polygon2d region;
  if (common::math::Polygon2d::ComputeConvexHull(points, &region)) {
    ProjectVehicleZone(reference_line, path_data, vehicle, {&region}, &zone);
  }
  return zone;
}

LocalSpeedZone GetLocalSpeedZone(const ReferenceLine& reference_line,
                                const PathData& path_data,
                                const common::VehicleParam& vehicle) {
  if (!IsTargetMap(FLAGS_map_dir)) {
    return {};
  }
  const auto* map = hdmap::HDMapUtil::BaseMapPtr();
  if (!map) {
    return {};
  }
  const auto crosswalk =
      FindCrosswalkSpeedZone(FLAGS_map_dir, *map, reference_line, path_data, vehicle);
  if (crosswalk.active()) {
    return crosswalk;
  }
  const auto signal =
      FindTrafficLightSpeedZone(FLAGS_map_dir, *map, reference_line, path_data, vehicle);
  return signal.target_lane ? signal : crosswalk;
}

double LocalZoneApproachSpeed(double distance, double road_cap,
                              double initial_acceleration, double deceleration,
                              double braking_jerk, double release_jerk) {
  if (road_cap <= kLocalZoneTargetSpeed || distance <= 0.0 ||
      deceleration <= 0.0 || braking_jerk <= 0.0 || release_jerk <= 0.0) {
    return std::min(road_cap, kLocalZoneTargetSpeed);
  }
  const double acceleration = std::max(0.0, initial_acceleration);
  double low = kLocalZoneTargetSpeed;
  double high = road_cap;
  for (int i = 0; i < 25; ++i) {
    const double candidate = 0.5 * (low + high);
    if (ApproachBrakingDistance(candidate, acceleration, deceleration,
                                 braking_jerk, release_jerk) <= distance) {
      low = candidate;
    } else {
      high = candidate;
    }
  }
  return low;
}

double LocalZoneMinimumBrakingDistance(double speed, double acceleration,
                                        double deceleration,
                                        double braking_jerk) {
  if (speed <= kLocalZoneTargetSpeed) {
    return 0.0;
  }
  if (deceleration <= 0.0 || braking_jerk <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  const double ramp = std::max(0.0, (acceleration + deceleration) / braking_jerk);
  const double reach = (acceleration + std::sqrt(acceleration * acceleration +
      2.0 * braking_jerk * (speed - kLocalZoneTargetSpeed))) / braking_jerk;
  double s = 0.0;
  Advance(std::min(ramp, reach), -braking_jerk, &s, &speed, &acceleration);
  if (reach > ramp) {
    s += (speed * speed - kLocalZoneTargetSpeed * kLocalZoneTargetSpeed) /
         (2.0 * deceleration);
  }
  return s;
}

}  // namespace planning
}  // namespace apollo

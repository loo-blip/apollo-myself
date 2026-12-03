#pragma once

#include <limits>
#include <string>

namespace apollo {
namespace common {
class VehicleParam;
}  // namespace common
namespace hdmap {
class HDMap;
}  // namespace hdmap
namespace planning {

class PathData;
class ReferenceLine;

constexpr double kLocalZoneTargetSpeed = 4.8;
constexpr double kLocalZoneRaceSpeed = 5.0;
constexpr char kCrosswalkSpeedInfeasible[] =
    "Crosswalk speed constraint infeasible";
constexpr char kTrafficLightSpeedInfeasible[] =
    "Traffic light zone speed constraint infeasible";

enum class LocalSpeedZoneKind { kCrosswalk, kTrafficLight };

struct LocalSpeedZone {
  LocalSpeedZoneKind kind = LocalSpeedZoneKind::kCrosswalk;
  bool target_lane = false;
  bool crosswalk_found = false;
  bool signal_found = false;
  bool junction_found = false;
  bool tail_cleared = false;
  double reference_start = std::numeric_limits<double>::infinity();
  double reference_end = -std::numeric_limits<double>::infinity();
  // Rear-axle path s, including the full vehicle footprint and margins.
  double start_s = std::numeric_limits<double>::infinity();
  double end_s = -std::numeric_limits<double>::infinity();

  bool active() const { return start_s <= end_s; }
  bool Overlaps(double from, double to) const;
};

using CrosswalkSpeedZone = LocalSpeedZone;

CrosswalkSpeedZone FindCrosswalkSpeedZone(
    const std::string& map_directory, const hdmap::HDMap& map,
    const ReferenceLine& reference_line, const PathData& path_data,
    const common::VehicleParam& vehicle);
CrosswalkSpeedZone GetCrosswalkSpeedZone(const ReferenceLine& reference_line,
                                         const PathData& path_data,
                                         const common::VehicleParam& vehicle);
LocalSpeedZone FindTrafficLightSpeedZone(
    const std::string& map_directory, const hdmap::HDMap& map,
    const ReferenceLine& reference_line, const PathData& path_data,
    const common::VehicleParam& vehicle);
LocalSpeedZone GetLocalSpeedZone(const ReferenceLine& reference_line,
                                const PathData& path_data,
                                const common::VehicleParam& vehicle);

// Comfortable braking profile with bounded jerk and zero final acceleration.
// Negative initial acceleration is treated as zero for the upstream envelope.
double LocalZoneApproachSpeed(double distance, double road_cap,
                              double initial_acceleration, double deceleration,
                              double braking_jerk, double release_jerk);

// Earliest distance to the target speed under the actual braking limits.
double LocalZoneMinimumBrakingDistance(double speed, double acceleration,
                                        double deceleration,
                                        double braking_jerk);

}  // namespace planning
}  // namespace apollo

#include "modules/planning/planning_base/common/speed_bump_zone.h"

#include "modules/map/hdmap/hdmap_common.h"

namespace apollo {
namespace planning {

SpeedBumpZone GetLaneSpeedBumpZone(const hdmap::LaneInfo& lane) {
  SpeedBumpZone zone;
  for (const auto& overlap : lane.speed_bumps()) {
    const auto* object = overlap->GetObjectOverlapInfo(lane.id());
    if (object != nullptr && object->has_lane_overlap_info()) {
      const auto& info = object->lane_overlap_info();
      zone.Extend(info.start_s(), info.end_s());
    }
  }
  return zone;
}

}  // namespace planning
}  // namespace apollo

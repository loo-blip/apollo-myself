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
 * @file context.h
 */
#pragma once

#include "modules/planning/scenarios/construction/proto/construction.pb.h"
#include "modules/planning/planning_interface_base/scenario_base/scenario.h"

namespace apollo {
namespace planning {

// Stage context shared by all construction stages.
struct ConstructionContext : public ScenarioContext {
  ScenarioConstructionConfig scenario_config;
  // Decided once at scenario entry; never re-judged while the scenario runs.
  bool reverse_needed = false;
};

}  // namespace planning
}  // namespace apollo

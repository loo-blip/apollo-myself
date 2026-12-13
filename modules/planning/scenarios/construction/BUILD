load("//tools:cpplint.bzl", "cpplint")
load("//tools:apollo_package.bzl", "apollo_cc_test", "apollo_package", "apollo_plugin")

package(default_visibility = ["//visibility:public"])

PLANNING_COPTS = ["-DMODULE_NAME=\\\"planning\\\""]

filegroup(
    name = "runtime_files",
    srcs = glob([
        "conf/**",
    ]),
)

apollo_plugin(
    name = "libconstruction_scenario.so",
    srcs = [
        "construction_after_reverse_bypass_stage.cc",
        "construction_bypass_stage.cc",
        "construction_reverse_stage.cc",
        "construction_scenario.cc",
    ],
    hdrs = [
        "construction_after_reverse_bypass_stage.h",
        "construction_bypass_stage.h",
        "construction_reverse_stage.h",
        "construction_scenario.h",
        "context.h",
    ],
    copts = ["-DMODULE_NAME=\\\"planning\\\""],
    description = ":plugins.xml",
    deps = [
        "//cyber",
        "//modules/common/status",
        "//modules/common/util:common_util",
        "//modules/common/util:util_tool",
        "//modules/common/vehicle_state:vehicle_state_provider",
        "//modules/common_msgs/basic_msgs:pnc_point_cc_proto",
        "//modules/common_msgs/planning_msgs:planning_cc_proto",
        "//modules/common_msgs/perception_msgs:perception_obstacle_cc_proto",
        "//modules/map:apollo_map",
        "//modules/planning/planning_interface_base:apollo_planning_planning_interface_base",
        "//modules/planning/scenarios/construction/proto:construction_cc_proto",
        "//modules/planning/scenarios/lane_follow:lane_follow_scenario_lib",
        "@com_github_gflags_gflags//:gflags",
        "@eigen",
    ],
)

apollo_package()

cpplint()

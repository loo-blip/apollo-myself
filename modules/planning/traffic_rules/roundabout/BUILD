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
    name = "libroundabout.so",
    srcs = ["roundabout.cc"],
    hdrs = ["roundabout.h"],
    description = ":plugins.xml",
    copts = PLANNING_COPTS,
    deps = [
        "//modules/planning/planning_interface_base:apollo_planning_planning_interface_base",
        "//modules/planning/planning_base/proto:planning_config_cc_proto",
        "//modules/planning/traffic_rules/roundabout/proto:roundabout_cc_proto",
    ],
)

apollo_package()

cpplint()

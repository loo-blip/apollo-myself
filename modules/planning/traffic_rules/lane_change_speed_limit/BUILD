load("//tools:cpplint.bzl", "cpplint")
load("//tools:apollo_package.bzl", "apollo_package", "apollo_plugin")
load("//tools/proto:proto.bzl", "proto_library")

package(default_visibility = ["//visibility:public"])

PLANNING_COPTS = ["-DMODULE_NAME=\\\"planning\\\""]

filegroup(
    name = "runtime_files",
    srcs = glob([
        "conf/**",
    ]),
)

proto_library(
    name = "lane_change_speed_limit_proto",
    srcs = ["lane_change_speed_limit.proto"],
)

# 跨包依赖用 alias 转成本包目标。
# 原因：新建包不在 apollo_package.bzl 的 SOURCE 注册表里，
# _auto_padding_deps 会走 source_pkg == None 分支，对每条非 ":" 开头的
# 依赖执行 split("//:")[1]，未编码的 //modules/... 依赖会越界报错。
# alias 是 bazel 原生规则，不经过 apollo 宏，且 ":" 开头的 deps 会被跳过。
alias(
    name = "planning_config_cc_proto_alias",
    actual = "//modules/planning/planning_base/proto:planning_config_cc_proto",
)

alias(
    name = "planning_interface_base_alias",
    actual = "//modules/planning/planning_interface_base:apollo_planning_planning_interface_base",
)

apollo_plugin(
    name = "liblane_change_speed_limit.so",
    srcs = ["lane_change_speed_limit.cc"],
    hdrs = ["lane_change_speed_limit.h"],
    description = ":plugins.xml",
    copts = PLANNING_COPTS,
    deps = [
        ":lane_change_speed_limit_cc_proto",
        ":planning_config_cc_proto_alias",
        ":planning_interface_base_alias",
    ],
)

apollo_package()

cpplint()

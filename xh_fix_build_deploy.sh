#!/bin/bash
# xh_2026 修正版构建 + 部署
# 原因：原 xh_diag_build_deploy.sh 只 build 主库和限速插件，
#       但全部插桩都在 6 个独立 apollo_plugin 里，必须逐个编译并部署。
set -u
cd /apollo_workspace || { echo "请先 cd /apollo_workspace"; exit 1; }

echo "========== 0. 源码插桩计数（应全部 >0） =========="
SRC_FILES=(
  modules/planning/scenarios/lane_follow/lane_follow_stage.cc
  modules/planning/tasks/speed_decider/speed_decider.cc
  modules/planning/tasks/lane_change_path/lane_change_path.cc
  modules/planning/tasks/fallback_path/fallback_path.cc
  modules/planning/tasks/lane_follow_path/lane_follow_path.cc
  modules/planning/traffic_rules/lane_change_speed_limit/lane_change_speed_limit.cc
)
for f in "${SRC_FILES[@]}"; do
  printf "  %-72s %s\n" "$f" "$(grep -c XHDBG "$f" || true)"
done

echo ""
echo "========== 1. 收集 -L 路径 =========="
LINK=""; HLINK=""
for d in /opt/apollo/neo/lib /opt/apollo/neo/lib/3rd-* /usr/local/lib /usr/local/lib64; do
  [ -d "$d" ] || continue
  LINK="$LINK --linkopt=-L$d"
  HLINK="$HLINK --host_linkopt=-L$d"
done
echo "  链接路径数：$(echo $LINK | wc -w)"

echo ""
echo "========== 2. 编译 6 个插桩插件 =========="
TARGETS=(
  "//modules/planning/scenarios/lane_follow:liblane_follow_scenario.so"
  "//modules/planning/tasks/speed_decider:libspeed_decider.so"
  "//modules/planning/tasks/lane_change_path:liblane_change_path.so"
  "//modules/planning/tasks/fallback_path:libfallback_path.so"
  "//modules/planning/tasks/lane_follow_path:liblane_follow_path.so"
  "//modules/planning/traffic_rules/lane_change_speed_limit:liblane_change_speed_limit.so"
)
bazel build --action_env=LIBRARY_PATH=/usr/local/lib:/opt/apollo/neo/lib \
  $LINK $HLINK --verbose_failures "${TARGETS[@]}" 2>&1 | tee /tmp/xh_build2.log | tail -30
BUILD_RC=${PIPESTATUS[0]}
if [ "$BUILD_RC" != "0" ]; then
  echo ""
  echo "!! bazel 失败 (rc=$BUILD_RC)，报错行："
  grep -E "ERROR:|error:" /tmp/xh_build2.log | head -20
  exit 1
fi

echo ""
echo "========== 3. 产物自检（时间戳必须是本次 + XHDBG>0） =========="
OUTS=(
  bazel-bin/modules/planning/scenarios/lane_follow/liblane_follow_scenario.so
  bazel-bin/modules/planning/tasks/speed_decider/libspeed_decider.so
  bazel-bin/modules/planning/tasks/lane_change_path/liblane_change_path.so
  bazel-bin/modules/planning/tasks/fallback_path/libfallback_path.so
  bazel-bin/modules/planning/tasks/lane_follow_path/liblane_follow_path.so
  bazel-bin/modules/planning/traffic_rules/lane_change_speed_limit/liblane_change_speed_limit.so
)
FAIL=0
for so in "${OUTS[@]}"; do
  if [ ! -f "$so" ]; then
    echo "  缺失 $so"
    FAIL=1
    continue
  fi
  n=$(strings "$so" | grep -c XHDBG || true)
  printf "  XHDBG=%-3s %s  %s\n" "$n" "$(stat -c %y "$so" | cut -d. -f1)" "$so"
  [ "$n" -ge 1 ] || FAIL=1
done
[ "$FAIL" = "0" ] || { echo "!! 产物自检失败，停止部署"; exit 1; }

SUDO=""
if [ "$(id -u)" != "0" ]; then SUDO="sudo"; fi

echo ""
echo "========== 4. 备份 + 部署 =========="
for so in "${OUTS[@]}"; do
  rel=${so#bazel-bin/}
  dst=/opt/apollo/neo/lib/$rel
  dstdir=$(dirname "$dst")
  if [ -f "$dst" ] && [ ! -f "$dst.bak_xh2" ]; then
    $SUDO cp -a "$dst" "$dst.bak_xh2" || echo "  备份失败 $dst"
  fi
  $SUDO install -D -m 644 "$so" "$dst" && echo "  .so OK  $dst"
  if [ -f "$(dirname "$so")/plugins.xml" ]; then
    $SUDO install -D -m 644 "$(dirname "$so")/plugins.xml" "$dstdir/plugins.xml" \
      && echo "  xml OK  $dstdir/plugins.xml"
  fi
done

echo ""
echo "========== 4b. 部署本次改动的配置 =========="
$SUDO install -D -m 644 modules/planning/tasks/lane_change_path/conf/default_conf.pb.txt \
  /opt/apollo/neo/lib/modules/planning/tasks/lane_change_path/conf/default_conf.pb.txt \
  && echo "  lane_change_path conf OK"
$SUDO install -D -m 644 modules/planning/traffic_rules/lane_change_speed_limit/conf/default_conf.pb.txt \
  /opt/apollo/neo/lib/modules/planning/traffic_rules/lane_change_speed_limit/conf/default_conf.pb.txt \
  && echo "  lane_change_speed_limit conf OK"
$SUDO grep -n "change_lane_fail_freeze_time" \
  /opt/apollo/neo/lib/modules/planning/tasks/lane_change_path/conf/default_conf.pb.txt

echo ""
echo "========== 完成 =========="
echo "整包重启后跑仿真，日志应出现 XHDBG / FAR_IGNORE / FAR_RAMP / XH_ABORT。"
echo "回滚：把各 *.bak_xh2 覆盖回原 *.so，整包重启。"

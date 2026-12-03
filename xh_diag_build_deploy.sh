#!/bin/bash
# xh_2026 诊断轮：编译 + 部署 + 自检
# 用法：容器内 `cd /apollo_workspace && bash xh_diag_build_deploy.sh`
# 说明：源码插桩已由外部改好（11 处 [XHDBG]），本脚本只做编译/安装/自检。
set -u
cd /apollo_workspace || { echo "请先进入容器并 cd /apollo_workspace"; exit 1; }

echo "========== 0. 确认插桩在位（每个文件应 >0） =========="
grep -c "XHDBG" \
  modules/planning/scenarios/lane_follow/lane_follow_stage.cc \
  modules/planning/tasks/lane_change_path/lane_change_path.cc \
  modules/planning/tasks/fallback_path/fallback_path.cc \
  modules/planning/tasks/lane_follow_path/lane_follow_path.cc \
  modules/planning/traffic_rules/lane_change_speed_limit/lane_change_speed_limit.cc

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
echo "========== 2. 编译 =========="
bazel build --action_env=LIBRARY_PATH=/usr/local/lib:/opt/apollo/neo/lib \
  $LINK $HLINK --verbose_failures \
  //modules/planning/planning_component:libplanning_component.so \
  //modules/planning/traffic_rules/lane_change_speed_limit:liblane_change_speed_limit.so \
  2>&1 | tee /tmp/xh_build.log | tail -25
BUILD_RC=${PIPESTATUS[0]}
if [ "$BUILD_RC" != "0" ]; then
  echo ""
  echo "!! bazel 失败 (rc=$BUILD_RC)，不要部署。报错行："
  grep -E "ERROR:|error:" /tmp/xh_build.log | head -20
  exit 1
fi

SO_MAIN=bazel-bin/modules/planning/planning_component/libplanning_component.so
SO_LIM=bazel-bin/modules/planning/traffic_rules/lane_change_speed_limit/liblane_change_speed_limit.so
if [ ! -f "$SO_MAIN" ] || [ ! -f "$SO_LIM" ]; then
  echo ""
  echo "!! 产物缺失，停止部署。缺失项："
  [ -f "$SO_MAIN" ] || echo "   $SO_MAIN"
  [ -f "$SO_LIM" ]  || echo "   $SO_LIM"
  exit 1
fi
echo ""
echo "========== 3. 产物自检（关键：必须是这次编的） =========="
ls -l --time-style=full-iso "$SO_MAIN" "$SO_LIM"
N_DBG=$(strings "$SO_MAIN" | grep -c "XHDBG" || true)
N_LIM=$(strings "$SO_LIM"  | grep -c "LCSL applied" || true)
echo "主库插桩字符串数  : $N_DBG (期望 >= 11)"
echo "插件插桩字符串数  : $N_LIM (期望 >= 1)"
if [ "${N_DBG:-0}" -lt 5 ]; then
  echo "!! 新产物里没有插桩字符串 —— 说明 bazel 没真正重编（命中旧缓存或目标未变）。"
  echo "   停止部署。先手工执行：bazel clean --expunge_async 或 touch 源文件后重编。"
  exit 1
fi
if [ "${N_LIM:-0}" -lt 1 ]; then
  echo "!! 插件产物里没有 LCSL 字符串，停止部署。"
  exit 1
fi

SUDO=""
if [ "$(id -u)" != "0" ]; then SUDO="sudo"; fi

echo ""
echo "========== 4. 备份主库 =========="
D_MAIN=/opt/apollo/neo/lib/modules/planning/planning_component
if [ ! -f "$D_MAIN/libplanning_component.so.bak_diag" ]; then
  $SUDO cp -a "$D_MAIN/libplanning_component.so" "$D_MAIN/libplanning_component.so.bak_diag" \
    && echo "   已备份 -> libplanning_component.so.bak_diag"
else
  echo "   备份已存在，跳过（不覆盖初次备份）"
fi

echo ""
echo "========== 5. 部署 =========="
$SUDO install -D -m 644 "$SO_MAIN" "$D_MAIN/libplanning_component.so" && echo "   主库 OK"
D_LIM=/opt/apollo/neo/lib/modules/planning/traffic_rules/lane_change_speed_limit
$SUDO install -D -m 755 "$SO_LIM" "$D_LIM/liblane_change_speed_limit.so" && echo "   插件 .so OK"
$SUDO install -D -m 644 modules/planning/traffic_rules/lane_change_speed_limit/conf/default_conf.pb.txt \
  "$D_LIM/conf/default_conf.pb.txt" && echo "   插件 conf OK"

echo ""
echo "========== 6. 落地自检 =========="
$SUDO ls -l "$D_LIM/"
$SUDO ls -l "$D_LIM/conf/"
$SUDO ls -l "$D_MAIN/libplanning_component.so"*

echo ""
echo "========== 完成。下一步：整包重启，跑 20 秒 =========="
echo "启动后先跑 xh_diag_collect.sh 的 1~2 条确认插件注册成功，再开始录制。"

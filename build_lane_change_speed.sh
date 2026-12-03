#!/bin/bash
# 变道场景：只编两个独立插件
#   - librerouting.so              ← 主刀：换道期禁止重规划，保住 routing 的换道意图（§14.3）
#   - liblane_change_speed_limit.so ← 变道区限速 30km/h
#
# 为什么不编 libplanning_component.so：本环境撞 proto shadow 错误，见文档 §15。
#   lane_change_path.cc 的两处改动（跳过 3s 冻结）暂时进不去，属于加速项。
#
# 用法：cd /apollo_workspace && bash build_lane_change_speed.sh

cd /apollo_workspace || exit 1

echo "========== 1. 关键库自检 =========="
ls -l /usr/local/lib/libbvar.so 2>&1
ls -d /opt/apollo/neo/lib/3rd-* 2>&1 | head -5

echo ""
echo "========== 2. 收集 -L 路径 =========="
LINK=""; HLINK=""
for d in /opt/apollo/neo/lib /opt/apollo/neo/lib/3rd-* /usr/local/lib /usr/local/lib64; do
  [ -d "$d" ] || continue
  LINK="$LINK --linkopt=-L$d"
  HLINK="$HLINK --host_linkopt=-L$d"
  echo "  + $d"
done

echo ""
echo "========== 3. 编译（两个插件） =========="
bazel build \
  --action_env=LIBRARY_PATH=/usr/local/lib:/opt/apollo/neo/lib \
  $LINK $HLINK --verbose_failures \
  //modules/planning/traffic_rules/rerouting:librerouting.so \
  //modules/planning/traffic_rules/lane_change_speed_limit:liblane_change_speed_limit.so \
  2>&1 | tail -40

echo ""
echo "========== 4. 结果 =========="
OK=0
for f in \
  bazel-bin/modules/planning/traffic_rules/rerouting/librerouting.so \
  bazel-bin/modules/planning/traffic_rules/lane_change_speed_limit/liblane_change_speed_limit.so ; do
  if ls -l "$f" 2>/dev/null; then OK=$((OK+1)); else echo "缺失: $f"; fi
done
echo ""
if [ "$OK" -eq 2 ]; then
  echo "两个插件都已生成（注意：生成 ≠ 已生效，运行时是否加载见文档 §15.7）"
else
  echo "有产物缺失，编译未完全成功"
fi

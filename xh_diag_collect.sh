#!/bin/bash
# xh_2026 诊断轮：取证据（跑完 20 秒仿真后执行）
# 用法：容器内 `cd /apollo_workspace && bash xh_diag_collect.sh`
set -u
cd /apollo_workspace/data/log 2>/dev/null || { echo "找不到 /apollo_workspace/data/log"; exit 1; }

f=$(ls -t planning.log.INFO.2026* 2>/dev/null | head -1)
[ -z "${f:-}" ] && f=$(readlink -f planning.INFO)
echo "LOG = $f"
echo ""

echo "1) 插件注册（应 >=1）"
echo "   registerclass  : $(grep -c 'registerclass:apollo::planning::LaneChangeSpeedLimit' "$f")"
echo "   plugin conf    : $(grep -c 'lane_change_speed_limit/conf/default_conf.pb.txt' "$f")"
echo ""

echo "2) 是否真的产生了 [XHDBG] 日志（应 >0）"
echo "   总数           : $(grep -c 'XHDBG' "$f")"
echo ""

echo "3) 帧数与 fallback 占比"
FR=$(grep -c 'Planning start frame sequence id' "$f")
FB=$(grep -c 'Path fallback due to algorithm failure' "$f")
echo "   帧数           : $FR"
echo "   fallback       : $FB"
[ "$FR" -gt 0 ] && echo "   占比           : $(awk -v a=$FB -v b=$FR 'BEGIN{printf "%.1f%%", a*100/b}')"
echo ""

echo "4) 空路径按 任务/rli 分布（回答：哪条 rli 空）"
grep -o 'EMPTY_AFTER task=[A-Z_]* rli=[A-Z]*' "$f" | sort | uniq -c | sort -rn
echo ""

echo "5) 各 rli 进入时的身份分布"
grep -o 'ENTER rli=[A-Z]* reusable=[01] path_empty_in=[01]' "$f" | sort | uniq -c | sort -rn
echo ""

echo "6) LANE_CHANGE_PATH 入口分支分布（回答：走了哪个分支）"
grep -o 'LCP seq=.* CL=[01] reusable=[01] status=[0-9]*' "$f" \
  | grep -o 'CL=[01] reusable=[01] status=[0-9]*' | sort | uniq -c | sort -rn
echo ""

echo "7) LaneFollowPath 跳过原因"
grep -o 'LFP_SKIP CL=[01] reusable=[01] path_empty=[01]' "$f" | sort | uniq -c | sort -rn
echo ""

echo "8) FallbackPath 自身行为"
grep -o 'FBP_CLS path_empty=[01] CL=[01] -> [a-z]*' "$f" | sort | uniq -c | sort -rn
echo "   FBP_BOUND 样本（看 ego_l 与边界是否自相矛盾）:"
grep 'FBP_BOUND' "$f" | tail -3
echo ""

echo "9) CheckLastFrameSucceed 判定"
echo "   CLS_FAIL       : $(grep -c 'CLS_FAIL' "$f")"
echo "   CLS_OK         : $(grep -c 'CLS_OK' "$f")"
echo "   STATUS_FAILED  : $(grep -c 'STATUS_FAILED' "$f")"
echo ""

echo "10) 变道相关指标"
echo "   NotSatisfy     : $(grep -c 'Not satisfy lane change  conditions' "$f")"
echo "   CL_FAILED      : $(grep -c 'status: CHANGE_LANE_FAILED' "$f")"
echo "   CL_FINISHED    : $(grep -c 'status: CHANGE_LANE_FINISHED' "$f")"
echo "   again_after_ok : $(grep -c 'change lane again after success' "$f")"
echo ""

echo "11) 限速插件是否真在应用"
echo "   LCSL applied   : $(grep -c 'LCSL applied' "$f")"
grep 'LCSL applied' "$f" | tail -2
echo ""

echo "12) 路径优化失败按标签分布（关键：fallback/self 还是 regular/lane_change）"
grep -o 'path_optimizer_util.cc:186\] [a-z_/]*' "$f" | awk '{print $NF}' | sort | uniq -c | sort -rn
echo ""

echo "13) 自车位姿样本（l 是否在下降）"
grep -o 'ENTER rli=CL .* l=[-0-9.]*' "$f" | grep -o 'l=[-0-9.]*' | head -20 | tr '\n' ' '
echo ""

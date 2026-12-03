#!/bin/bash
# xh_2026: 把当前仓库全部改动提交并推送到 GitHub 同名分支
set -e
cd /apollo_workspace || { echo "请先确认 /apollo_workspace 存在"; exit 1; }

if ! git remote get-url github >/dev/null 2>&1; then
  git remote add github https://github.com/loo-blip/apollo-myself.git
  echo "已添加远程 github"
else
  echo "远程 github 已存在：$(git remote get-url github)"
fi

git add -A
if git diff --cached --quiet; then
  echo "没有可提交的改动"
else
  git commit -m "提交 Apollo 2026 变道场景及赛题相关改动"
fi

git push -u github feature/xh2026-lane-change-speed
echo "完成：推送到 https://github.com/loo-blip/apollo-myself 的 feature/xh2026-lane-change-speed 分支"

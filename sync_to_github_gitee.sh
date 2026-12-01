#!/bin/bash
# 本地一键推送机器人代码到 GitHub + Gitee
# 用法: bash sync_to_github_gitee.sh "改动说明"
set -e
cd "$(dirname "$0")"

# ========== 改成你的 Gitee 仓库 HTTPS 地址 ==========
GITEE_REPO="https://gitee.com/slflvlf/bingda_ros1_noetic_of_mine.git"

if [[ "$GITEE_REPO" == *YOUR_USERNAME* ]]; then
  echo "请先编辑本脚本，把 GITEE_REPO 改成你的 Gitee 仓库地址。"
  exit 1
fi

if git remote get-url gitee &>/dev/null; then
  git remote set-url gitee "$GITEE_REPO"
else
  git remote add gitee "$GITEE_REPO"
fi

BRANCH=$(git branch --show-current)
MSG="${1:-更新机器人代码}"

git add -A
git commit -m "$MSG" || echo "（没有新改动需要提交）"
git push origin "$BRANCH"
git push gitee "$BRANCH"

echo "完成：分支 $BRANCH 已同步到 GitHub 和 Gitee。"

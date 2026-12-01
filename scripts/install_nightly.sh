#!/usr/bin/env bash
# 夜間の回帰試験（scripts/nightly.sh）を、このユーザーの cron に登録する・外す。
#
#   ./scripts/install_nightly.sh            # 毎晩 0:30 に回す
#   ./scripts/install_nightly.sh "0 2 * * *"  # 時刻を変える（cron の書き方）
#   ./scripts/install_nightly.sh --remove   # 外す
#   crontab -l                              # 登録を確かめる

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TAG="# trc2027-nightly"
LOG="$HOME/trc2027/logs/nightly/cron.log"

current="$(crontab -l 2>/dev/null | grep -v "$TAG")"
if [ "${1:-}" = "--remove" ]; then
  printf '%s\n' "$current" | sed '/^$/d' | crontab -
  echo "夜間の回帰試験を外しました"
  exit 0
fi

WHEN="${1:-30 0 * * *}"
mkdir -p "$(dirname "$LOG")"
{ printf '%s\n' "$current" | sed '/^$/d'
  echo "$WHEN $REPO_DIR/scripts/nightly.sh >> $LOG 2>&1 $TAG"; } | crontab -
echo "登録しました（$WHEN）:"
crontab -l | grep "$TAG"

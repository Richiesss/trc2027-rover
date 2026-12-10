#!/usr/bin/env bash
# Claude Code の hook（.claude/settings.json の PostToolUse）から呼ぶ。
# Claude が rover/<パッケージ>/ の .py を書き換えたら、そのパッケージの単体テストだけを回す。
# 失敗したら終了コード 2 で結果を stderr に出す（Claude に伝わり、直すきっかけになる）。
#
# 手で試す：echo '{"tool_input":{"file_path":"'$PWD'/rover/trc_mcu_bridge/trc_mcu_bridge/drive_math.py"}}' | scripts/claude_hook_pytest.sh

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
f="$(jq -r '.tool_input.file_path // .tool_response.filePath // empty')"

case "$f" in
  "$REPO_DIR"/rover/*.py) ;;
  *) exit 0 ;;   # rover/ の Python 以外は何もしない
esac
pkg="$(echo "${f#"$REPO_DIR"/rover/}" | cut -d/ -f1)"
[ -d "$REPO_DIR/rover/$pkg/test" ] || exit 0

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash >/dev/null 2>&1
# shellcheck disable=SC1091
[ -f "$REPO_DIR/install/setup.bash" ] && source "$REPO_DIR/install/setup.bash" >/dev/null 2>&1

out="$(cd "$REPO_DIR" && timeout 120 python3 -m pytest -q -x "rover/$pkg/test" 2>&1)"
if [ $? -ne 0 ]; then
  {
    echo "単体テストが失敗しました（rover/$pkg/test。$f を編集した後）："
    echo "$out" | tail -40
  } >&2
  exit 2
fi
exit 0

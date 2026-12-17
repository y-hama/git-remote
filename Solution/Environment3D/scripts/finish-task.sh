#!/usr/bin/env bash
# タスク完了の記録とコミット・push をまとめて行う
# 使い方: scripts/finish-task.sh S01-T02 "記録 (ボード用)" "進捗の説明" ["コミットの件名"]
# 実機確認が必要なタスクは STATUS=確認待ち scripts/finish-task.sh ... とする
set -euo pipefail
cd "$(dirname "$0")/.."
tid="$1"; note="$2"; desc="$3"; subject="${4:-$3}"
status="${STATUS:-完了}"
python3 scripts/board.py "$tid" "$status" "$note"
python3 - "$tid" "$desc" "$status" <<'PY'
import sys, datetime
p = "doc/progress.md"; s = open(p).read()
line = f"| {datetime.date.today().isoformat()} | {sys.argv[1]} {sys.argv[3]}: {sys.argv[2]} |\n"
i = s.index("\n\n## 現在のフェーズ")
open(p, "w").write(s[:i] + "\n" + line.rstrip("\n") + s[i:])
PY
git add -A .
git commit -q -F - <<MSG
[$tid] $subject

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
Claude-Session: https://claude.ai/code/session_01EFb3MMWe12WerApREkwbbk
MSG
for i in 1 2 3 4; do git push -q -u origin HEAD 2>/dev/null && break; sleep $((2**i)); done
git log --oneline -1

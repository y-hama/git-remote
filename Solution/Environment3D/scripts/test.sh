#!/usr/bin/env bash
# テストを実行する (Linux)。引数 all で長時間の検証テストも含める
set -euo pipefail
cd "$(dirname "$0")/.."
filter="Cost!=Long"; [ "${1:-}" = "all" ] && filter=""
python3 scripts/gen-double.py --check
dotnet test src/backend/Environment3D.sln -c Release -nologo ${filter:+--filter "$filter"}
# 画面の通し試験 (Playwright)。ホストは設定ファイルが起動する
if [ -d /opt/pw-browsers ] && ls src/ui/e2e/tests/*.spec.ts >/dev/null 2>&1; then
  (cd src/ui/e2e && PW_CHROMIUM_PATH="${PW_CHROMIUM_PATH:-/opt/pw-browsers/chromium}" npx playwright test --trace off)
fi

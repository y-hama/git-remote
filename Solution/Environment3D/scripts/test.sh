#!/usr/bin/env bash
# テストを実行する (Linux)。引数 all で長時間の検証テストも含める
set -euo pipefail
cd "$(dirname "$0")/.."
filter="Cost!=Long"; [ "${1:-}" = "all" ] && filter=""
python3 scripts/gen-double.py --check
dotnet test src/backend/Environment3D.sln -c Release -nologo ${filter:+--filter "$filter"}
scripts/gen-protocol.sh --check
(cd src/frontend && npx tsc -b && npx vitest run)
if [ -d /opt/pw-browsers ] && ls src/frontend/tests/e2e/*.spec.ts >/dev/null 2>&1; then
  (cd src/frontend && PW_CHROMIUM_PATH="${PW_CHROMIUM_PATH:-/opt/pw-browsers/chromium}" npx playwright test)
fi

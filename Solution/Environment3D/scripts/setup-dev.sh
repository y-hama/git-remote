#!/usr/bin/env bash
# 開発環境 (Linux, Ubuntu 24.04) の準備: .NET 10 SDK と画面試験 (Playwright) の依存関係
set -euo pipefail
cd "$(dirname "$0")/.."
if ! command -v dotnet >/dev/null || ! dotnet --list-sdks | grep -q '^10\.'; then
  sudo_cmd=""; [ "$(id -u)" -ne 0 ] && sudo_cmd="sudo"
  $sudo_cmd apt-get update -qq && $sudo_cmd env DEBIAN_FRONTEND=noninteractive apt-get install -y -qq dotnet-sdk-10.0
fi
(cd src/ui/e2e && npm ci --silent)
echo "setup done"

#!/usr/bin/env bash
# 全体をビルドする（Release）。起動はしない（scripts/run.sh で行う）。
set -euo pipefail
cd "$(dirname "$0")/.."
if ! command -v dotnet >/dev/null || ! dotnet --list-sdks | grep -q '^10\.'; then
  echo "エラー: .NET 10 SDK が必要です（https://dotnet.microsoft.com/download）" >&2
  exit 1
fi
dotnet build MulDimen.slnx -c Release --nologo
echo "ビルドが終わりました。起動は scripts/run.sh で行います。"

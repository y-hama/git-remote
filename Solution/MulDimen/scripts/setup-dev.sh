#!/usr/bin/env bash
# クラウド環境（Ubuntu 24.04）に開発に必要なものを導入する。
set -euo pipefail
if ! command -v dotnet >/dev/null || ! dotnet --list-sdks | grep -q '^10\.'; then
  sudo=""; [ "$(id -u)" -eq 0 ] || sudo=sudo
  $sudo apt-get update -q
  $sudo apt-get install -y -q dotnet-sdk-10.0
fi
cd "$(dirname "$0")/.."
dotnet restore MulDimen.slnx

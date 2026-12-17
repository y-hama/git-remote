#!/usr/bin/env bash
# ビルドする (Linux)。画面 (Blazor) もソリューションに含まれる
set -euo pipefail
cd "$(dirname "$0")/.."
dotnet build src/backend/Environment3D.sln -c Release -v q -nologo

#!/usr/bin/env bash
# バックエンドとフロントをビルドする (Linux)
set -euo pipefail
cd "$(dirname "$0")/.."
dotnet build src/backend/Environment3D.sln -c Release -v q -nologo
(cd src/frontend && npm run --silent build)

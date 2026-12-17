#!/usr/bin/env bash
# 配布物を dist/ に作る (自己完結型 .NET + フロントのビルド済みファイル)。Linux からも Windows 用を作れる
set -euo pipefail
cd "$(dirname "$0")/.."
rm -rf dist
dotnet publish src/backend/Env3D.App.Windows -c Release -r win-x64 --self-contained true -v q -nologo -o dist
(cd src/frontend && npm run --silent build)
cp -r src/frontend/dist dist/wwwroot
mkdir -p dist/scenes && cp -r scenes/samples dist/scenes/samples && rm -f dist/scenes/samples/assets/*.e3mesh
echo "配布物: $(pwd)/dist (Environment3D.exe)"

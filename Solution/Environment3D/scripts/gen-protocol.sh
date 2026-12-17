#!/usr/bin/env bash
# C# の通信メッセージ定義から TypeScript の型 (src/frontend/src/net/protocol.gen.ts) を生成する
set -euo pipefail
cd "$(dirname "$0")/.."
dotnet run --project src/backend/Env3D.Protocol.TsGen -c Release -v q -- src/frontend/src/net/protocol.gen.ts "$@"

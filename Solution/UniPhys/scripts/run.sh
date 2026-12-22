#!/usr/bin/env bash
# UniPhys を起動してブラウザで開く。使い方: scripts/run.sh [シーンファイル]
#   UNIPHYS_NO_BROWSER=1 でブラウザを開かず、UNIPHYS_CPU=1 で GPU を使わない。
set -euo pipefail
scene=""
[ $# -eq 0 ] || scene="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"
cd "$(dirname "$0")/.."

if ! command -v dotnet >/dev/null || ! dotnet --list-sdks | grep -q '^10\.'; then
  echo "エラー: .NET 10 SDK が必要です（https://dotnet.microsoft.com/download）" >&2
  exit 1
fi
command -v ffmpeg >/dev/null || echo "注意: FFmpeg が見つかりません。録画（M2 以降）で必要です。" >&2

free_port() {
  local port=$1
  while (exec 3<>"/dev/tcp/127.0.0.1/$port") 2>/dev/null; do port=$((port + 1)); done
  echo "$port"
}

wait_port() {
  for _ in $(seq 150); do
    if (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null; then return 0; fi
    kill -0 "$2" 2>/dev/null || return 1
    sleep 0.2
  done
  return 1
}

echo "ビルドしています…"
for project in Backend Frontend; do
  dotnet build "src/UniPhys.$project" -c Release -v quiet --nologo
done

backend_port=$(free_port 5210)
frontend_port=$(free_port 5200)
pids=()
trap 'kill "${pids[@]}" 2>/dev/null || true; wait 2>/dev/null || true' EXIT
trap 'exit 130' INT TERM

dotnet src/UniPhys.Backend/bin/Release/net10.0/UniPhys.Backend.dll \
  --port "$backend_port" --contentRoot "$PWD/src/UniPhys.Backend" --folder "$PWD/scenes" --cpu "$([ "${UNIPHYS_CPU:-0}" = 1 ] && echo true || echo false)" --scene "$scene" &
pids+=($!)
wait_port "$backend_port" "${pids[0]}" || { echo "エラー: 計算プロセスを起動できません" >&2; exit 1; }
dotnet src/UniPhys.Frontend/bin/Release/net10.0/UniPhys.Frontend.dll \
  --port "$frontend_port" --backend "http://127.0.0.1:$backend_port" --contentRoot "$PWD/src/UniPhys.Frontend" &
pids+=($!)
wait_port "$frontend_port" "${pids[1]}" || { echo "エラー: 画面プロセスを起動できません" >&2; exit 1; }

url="http://localhost:$frontend_port"
echo "UniPhys: $url （終了するには Ctrl+C）"
if [ "${UNIPHYS_NO_BROWSER:-0}" != 1 ] && command -v xdg-open >/dev/null; then
  xdg-open "$url" >/dev/null 2>&1 || true
fi
# どちらかが終わったら、もう一方も終える。
wait -n || true

#!/usr/bin/env bash
# ビルド済みの UniPhys を起動し、専用の画面で開く。ビルドはしない（scripts/build.sh で行う）。画面を閉じると、すべて終わる。使い方: scripts/run.sh [シーンファイル]
#   UNIPHYS_BROWSER で使うブラウザ（Chrome 系）を指定する。UNIPHYS_NO_BROWSER=1 でブラウザを開かず、UNIPHYS_CPU=1 で GPU を使わない。
# 画面を開かずに、デモの速さを測る: scripts/run.sh --speed [シーンの名前の一部]
# 同じデモをたくさん並べた時の速さを測る: scripts/run.sh --many [シーンの名前の一部]
# 速さと、GPU と CPU の結果の一致をまとめて測り、前回と比べる報告を作る: scripts/run.sh --measure [all | シーンの名前の一部]（省くと代表のシーンだけを短く測る）
set -euo pipefail
scene=""
speed=""
if [ "${1:-}" = "--speed" ] || [ "${1:-}" = "--many" ] || [ "${1:-}" = "--measure" ]; then
  speed="${1#--}"
  only="${2:-}"
  set --
fi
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

# ビルドが済むと、プロジェクトごとに印のファイルの時刻が新しくなる。
for project in Backend Frontend; do
  stamp="src/UniPhys.$project/bin/Release/net10.0/built.stamp"
  if [ ! -e "$stamp" ]; then
    echo "エラー: まだビルドされていません。先に scripts/build.sh を実行してください。" >&2
    exit 1
  fi
  if [ -n "$(find src config \( -name bin -o -name obj \) -prune -o -type f ! -name "*.user" -newer "$stamp" -print -quit)" ]; then
    echo "注意: 前回のビルドの後に、ソースが変わっています。新しい内容を使うには、Ctrl+C で止めて scripts/build.sh を実行してください。" >&2
    if [ -t 0 ]; then read -r -p "前回ビルドしたまま起動するには、Enter を押してください: " _; fi
    break
  fi
done

if [ "$speed" = measure ]; then
  exec dotnet src/UniPhys.Backend/bin/Release/net10.0/UniPhys.Backend.dll \
    --contentRoot="$PWD/src/UniPhys.Backend" --folder="$PWD/scenes" --cpu="$([ "${UNIPHYS_CPU:-}" = 1 ] && echo true || echo false)" "--measure=$only"
fi
if [ -n "$speed" ]; then
  exec dotnet src/UniPhys.Backend/bin/Release/net10.0/UniPhys.Backend.dll \
    --contentRoot="$PWD/src/UniPhys.Backend" --folder="$PWD/scenes" --cpu="$([ "${UNIPHYS_CPU:-}" = 1 ] && echo true || echo false)" "--$speed=$only"
fi

backend_port=$(free_port 5210)
frontend_port=$(free_port 5200)
pids=()
trap 'kill "${pids[@]}" 2>/dev/null || true; wait "${pids[@]}" 2>/dev/null || true' EXIT
trap 'exit 130' INT TERM

dotnet src/UniPhys.Backend/bin/Release/net10.0/UniPhys.Backend.dll \
  --port "$backend_port" --contentRoot "$PWD/src/UniPhys.Backend" --folder "$PWD/scenes" --cpu "$([ "${UNIPHYS_CPU:-0}" = 1 ] && echo true || echo false)" --scene "$scene" &
pids+=($!)
wait_port "$backend_port" "${pids[0]}" || { echo "エラー: 計算プロセスを起動できません" >&2; exit 1; }
browser=""
if [ "${UNIPHYS_NO_BROWSER:-0}" != 1 ]; then
  for name in "${UNIPHYS_BROWSER:-}" microsoft-edge google-chrome chromium chromium-browser; do
    if [ -n "$name" ] && command -v "$name" >/dev/null; then browser=$name; break; fi
  done
fi
dotnet src/UniPhys.Frontend/bin/Release/net10.0/UniPhys.Frontend.dll \
  --port "$frontend_port" --exit-with-window "$([ -n "$browser" ] && echo true || echo false)" --backend "http://127.0.0.1:$backend_port" --contentRoot "$PWD/src/UniPhys.Frontend" &
pids+=($!)
wait_port "$frontend_port" "${pids[1]}" || { echo "エラー: 画面プロセスを起動できません" >&2; exit 1; }

url="http://localhost:$frontend_port"
# 閉じた通知が届かないままブラウザが終わった時の備え。すぐ終わった場合は、開いている別のブラウザに任せただけなので数えない。
open_window() {
  local start=$SECONDS
  if "$browser" "--app=$url" "--user-data-dir=${XDG_DATA_HOME:-$HOME/.local/share}/UniPhys/browser" \
      --no-first-run --no-default-browser-check --disable-background-mode >/dev/null 2>&1 && [ $((SECONDS - start)) -gt 10 ]; then
    { exec 3<>"/dev/tcp/127.0.0.1/$frontend_port" && printf 'POST /closing HTTP/1.1\r\nHost: localhost:%s\r\nOrigin: %s\r\nContent-Length: 0\r\nConnection: close\r\n\r\n' "$frontend_port" "$url" >&3 && cat <&3; } >/dev/null 2>&1 || true
  fi
}
if [ -n "$browser" ]; then
  echo "UniPhys を開きました。画面を閉じると、すべて終わります。（$url）"
  open_window &
else
  echo "UniPhys: $url （終了するには Ctrl+C）"
  if [ "${UNIPHYS_NO_BROWSER:-0}" != 1 ] && command -v xdg-open >/dev/null; then
    xdg-open "$url" >/dev/null 2>&1 || true
  fi
fi
# どちらかが終わったら、もう一方も終える。
wait -n "${pids[@]}" || { echo "エラー: 計算または画面のプロセスが異常終了しました" >&2; exit 1; }

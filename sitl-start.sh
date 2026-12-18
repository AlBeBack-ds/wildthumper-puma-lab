#!/usr/bin/env bash
set -euo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
ardupilot="${ARDUPILOT_DIR:-$repo/3rdparty/ardupilot}"
rover="$ardupilot/build/sitl/bin/ardurover"
if [[ ! -x "$rover" ]]; then
    echo "Соберите Rover SITL в $ardupilot или задайте ARDUPILOT_DIR." >&2
    exit 1
fi
if [[ -x "$repo/.venv/bin/python" ]]; then
    export PATH="$repo/.venv/bin:$PATH"
fi
mkdir -p "$repo/sitl"
cd "$repo/sitl"

defaults="$ardupilot/Tools/autotest/default_params/rover.parm,$repo/wildthumper.parm"
sitl=("$rover" -S -w --model JSON --speedup 1 --sim-address=127.0.0.1
      --defaults "$defaults" --home=-35.363261,149.165230,584,0)

if [[ "${1:-}" == '--no-mavproxy' ]]; then
    exec "${sitl[@]}"
fi

if ! command -v mavproxy.py >/dev/null; then
    echo 'Установите MAVProxy в .venv или добавьте mavproxy.py в PATH.' >&2
    exit 1
fi
"${sitl[@]}" > rover.log 2>&1 &
rover_pid=$!
trap 'kill "$rover_pid" 2>/dev/null || true; wait "$rover_pid" 2>/dev/null || true' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
mavproxy.py --master=tcp:127.0.0.1:5760 --sitl=127.0.0.1:5501 "$@"

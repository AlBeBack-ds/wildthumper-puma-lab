#!/usr/bin/env bash
set -euo pipefail
repo="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$repo"
if [[ ! -r 3rdparty/ardupilot/modules/waf/waflib/Context.py ||
      ! -r 3rdparty/ardupilot_gazebo/CMakeLists.txt ]]; then
    git submodule update --init --recursive
fi
jobs="${JOBS:-4}"
GZ_VERSION=harmonic cmake -S 3rdparty/ardupilot_gazebo \
    -B 3rdparty/ardupilot_gazebo/build -DCMAKE_BUILD_TYPE=Release
cmake --build 3rdparty/ardupilot_gazebo/build --target ArduPilotPlugin --parallel "$jobs"
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install -r demo/requirements.txt
cd 3rdparty/ardupilot
./waf configure --board sitl
./waf rover -j "$jobs"

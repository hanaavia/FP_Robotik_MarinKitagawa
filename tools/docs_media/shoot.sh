#!/usr/bin/env bash
# Ambil 4 screenshot dokumentasi (docs/*.png) dari run headless.
# usage: tools/docs_media/shoot.sh [left|right] [out_dir]
#   WS=<colcon workspace> (default: ~/fp_ws_jazzy)
ARROW=${1:-left}
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
OUT=${2:-$REPO/docs}
WS=${WS:-$HOME/fp_ws_jazzy}
TMP=$(mktemp -d)

source /opt/ros/jazzy/setup.bash
mkdir -p "$WS/src"
rsync -a --delete --exclude __pycache__ "$REPO/src/traffic_reactive/" "$WS/src/traffic_reactive/"
(cd "$WS" && colcon build --symlink-install 2>&1 | tail -1)
source "$WS/install/setup.bash"

pkill -f "gz sim"; pkill -f parameter_bridge; sleep 1
ros2 launch traffic_reactive traffic_world.launch.py gui:=false arrow:="$ARROW" > "$TMP/launch.log" 2>&1 &
LP=$!
timeout 480 python3 "$HERE/capture.py" "$TMP/shots"
kill -INT $LP; sleep 3; pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f traffic_reactive

mkdir -p "$OUT" && cp "$TMP"/shots/*.png "$OUT/" && ls -la "$OUT"/*.png

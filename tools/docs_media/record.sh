#!/usr/bin/env bash
# Rekam frame video demo untuk skenario left lalu right (headless, ~3 menit sim per skenario).
# Hasil: <rec_dir>/left/ dan <rec_dir>/right/ (f_XXXXX.jpg + frames.txt), lalu jalankan encode.py.
# usage: tools/docs_media/record.sh [rec_dir]
#   WS=<colcon workspace> (default: ~/fp_ws_jazzy)
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
REC=${1:-$HOME/fp_rec}
WS=${WS:-$HOME/fp_ws_jazzy}

source /opt/ros/jazzy/setup.bash
mkdir -p "$WS/src"
rsync -a --delete --exclude __pycache__ "$REPO/src/traffic_reactive/" "$WS/src/traffic_reactive/"
(cd "$WS" && colcon build --symlink-install 2>&1 | tail -1)
source "$WS/install/setup.bash"

for ARROW in left right; do
  pkill -f "gz sim"; pkill -f parameter_bridge; sleep 1
  ros2 launch traffic_reactive traffic_world.launch.py gui:=false arrow:=$ARROW > "/tmp/launch_rec_$ARROW.log" 2>&1 &
  LP=$!
  rm -rf "$REC/$ARROW"
  timeout 600 python3 "$HERE/record.py" "$REC/$ARROW" $ARROW 2>&1 | grep -E "spawn|DONE|state"
  kill -INT $LP; sleep 3; pkill -f "gz sim"; pkill -f parameter_bridge; pkill -f traffic_reactive
  echo "$ARROW: $(ls "$REC/$ARROW" | wc -l) file"
done

echo "Selanjutnya: python encode.py $REC docs/demo.mp4  (butuh opencv-python + imageio-ffmpeg)"

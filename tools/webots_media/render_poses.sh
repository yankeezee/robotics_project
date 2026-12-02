#!/usr/bin/env bash
set -euo pipefail

workspace=$(mktemp -d)
mkdir -p "$workspace/worlds" "$workspace/controllers/render_poses"
cp -r /project/protos "$workspace/protos"
python3 - "$workspace/protos/YandexSensorRover.proto" <<'PY'
import re
import sys
from pathlib import Path

path = Path(sys.argv[1])
render_only, count = re.subn(r"\n Camera \{.*?\n \}", "", path.read_text(), count=1, flags=re.DOTALL)
if count != 1:
    raise SystemExit("Render-only copy does not have the expected camera node")
path.write_text(render_only)
PY
cp /tools/render_poses.py "$workspace/controllers/render_poses/render_poses.py"
sed -e 's/experiment_controller/render_poses/' \
    -e 's/position 0 -8 9/position -0.5 -4.7 5.2/' \
    "${STUDY_WORLD:-/study/study.wbt}" > "$workspace/worlds/replay.wbt"

capture() {
    local case_path="$1" prefix="$2"
    test "$(tr -d '\r\n' < "$case_path/exit_code.txt")" = 0
    CAPTURE_CASE="$case_path" CAPTURE_PREFIX="/photos/$prefix" timeout 60 \
        xvfb-run -a -s '-screen 0 1600x980x24' "$WEBOTS_HOME/webots" \
        --batch --mode=realtime --stdout --stderr "$workspace/worlds/replay.wbt"
}
folder="$1"
if [ "${2:-}" = passing ]; then
    shift 2
    for slug in "$@"; do capture "/study/$folder/$slug" "$slug"; done
    exit 0
fi
family="$2"
for visibility in early late; do
    capture "/study/$folder/$family-03-$visibility-f1s0" "$family-$visibility"
done

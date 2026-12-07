#!/usr/bin/env bash
# Host side of the defence demo: fresh stack -> Gazebo viewer -> off-camera preparation -> recorded take.
#
#   caffeinate -i docs/thesis/presentation/demo/record_take.sh take3 [demo_driver.py options]
#
# Raw material lands in ros2_ws/logs/demo/<take>/ (git-ignored): frames/, cam/, events.jsonl.
# The stack is left running; stop it with `make down`.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
export DOCKER_DEFAULT_PLATFORM=linux/arm64
TAKE=${1:-take1}
D=docs/thesis/presentation/demo
mkdir -p ros2_ws/logs/demo
cp "$D/capture.py" "$D/demo_driver.py" ros2_ws/logs/demo/
rm -rf "ros2_ws/logs/demo/$TAKE" "ros2_ws/logs/demo/prep-$TAKE"
if [ -z "${KEEP:-}" ]; then          # KEEP=1: the stack and the viewer are already up (camera checked by hand)
  make down
  make up
  docker compose exec -T sim bash -s < "$D/gui_record.sh"
  docker compose exec -T sim bash -s < "$D/gui_view.sh"
fi
echo "== preparation (off camera) =="
docker compose exec -T sim /entrypoint.sh python3 /ws/logs/demo/demo_driver.py "/ws/logs/demo/prep-$TAKE" --steps prepare
echo "== take =="
docker compose exec -d sim python3 /ws/logs/demo/capture.py "/ws/logs/demo/$TAKE" --fps 10 --max 600
docker compose exec -T sim /entrypoint.sh python3 /ws/logs/demo/demo_driver.py "/ws/logs/demo/$TAKE" "${@:2}"

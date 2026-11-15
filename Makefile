comma := ,

.PHONY: image ws up sim down shell status slam nav teleop teleop-classic \
        map-save topics say place-person person-clear locations test smoke \
        gui gui-stop screenshot feedback tts-model monitor-smoke recovery-smoke \
        trials replay analyze scenario-smoke eval-commands vision-assets \
        trials-series object-trials object-series fault-trials fault-series

# The image must match the host CPU: Gazebo under x86 emulation on Apple
# Silicon is unusably slow, and a workspace built for one architecture does not
# link in the other. A DOCKER_DEFAULT_PLATFORM exported for other projects
# would otherwise silently decide this.
export DOCKER_DEFAULT_PLATFORM := linux/$(shell uname -m | sed -e 's/x86_64/amd64/' -e 's/aarch64/arm64/')

# --- build ------------------------------------------------------------------

# Build the Docker image (ROS 2 Jazzy + Gazebo Harmonic + Nav2 + slam_toolbox
# + YASMIN + rapidfuzz + openai)
image:
	docker compose build sim

# Compile the ROS 2 workspace inside the container
ws:
	docker compose run --rm sim colcon build --symlink-install

# --- run --------------------------------------------------------------------

# ONE COMMAND for the whole simulated robot: world, X3 sensor model, ground
# truth, SLAM, Nav2, location memory and the audio mock. Starts detached and
# blocks until Nav2 reports active, so it only returns when the stack is
# genuinely usable. Foxglove: ws://localhost:8765
# Readiness is read from the launch log, not by calling a ROS service: a fresh
# `docker compose exec` starts its own DDS participant and can take tens of
# seconds to discover the graph, during which `ros2 service call` blocks
# instead of failing - which hangs the poll rather than retrying it.
# Only lines logged since the container's current start count: a restarted
# container keeps its previous log, which would otherwise pass the check early.
up:
	docker compose up -d sim
	@printf 'waiting for the stack'
	@since=$$(docker inspect -f '{{.State.StartedAt}}' $$(docker compose ps -q sim)); \
	for i in $$(seq 1 60); do \
	  if docker compose logs --since "$$since" sim 2>/dev/null | grep -q 'Managed nodes are active'; then \
	    printf ' ready\n\n'; $(MAKE) --no-print-directory status; exit 0; \
	  fi; \
	  if docker compose logs --since "$$since" sim 2>/dev/null | grep -q 'process has died'; then \
	    printf '\na node died at startup:\n'; \
	    docker compose logs --since "$$since" sim 2>/dev/null | grep -A2 'process has died' | tail -20; \
	    exit 1; \
	  fi; \
	  printf '.'; sleep 3; \
	done; \
	printf '\nstack did not come up; see: docker compose logs sim\n'; exit 1

# Same stack, foreground, with all node output on the terminal.
sim:
	docker compose up sim

down:
	docker compose down --remove-orphans

# A fresh `docker compose exec` brings up its own DDS participant and only sees
# part of the graph until discovery settles, so start the ROS daemon and give it
# a moment before listing. The daemon persists, so later calls are instant.
status:
	@echo "nodes:"
	@docker compose exec -T sim /entrypoint.sh bash -lc \
	  'ros2 daemon start >/dev/null 2>&1; sleep 4; ros2 node list 2>/dev/null' \
	  | grep -vE 'transform_listener|launch_ros|_rclcpp_node' | sort | sed 's/^/  /'
	@echo
	@echo "Foxglove: ws://localhost:8765   (docs/foxglove-layout.json)"
	@echo "Gazebo:   make gui  ->  http://localhost:6080/vnc.html"
	@echo "Feedback: http://localhost:8080 (enable sound in the panel)"
	@echo "next:  make teleop | make smoke | make say TEXT='...' | make place-person X=1 Y=-0.5"

# NB: `docker compose exec` bypasses the image ENTRYPOINT, so every exec goes
# through /entrypoint.sh to get the ROS environment sourced.
shell:
	docker compose exec sim /entrypoint.sh bash || docker compose run --rm sim bash

# --- individual pieces (only when NOT using `make up`) ----------------------

slam:
	docker compose exec sim /entrypoint.sh ros2 launch medbot_bringup slam.launch.py

nav:
	docker compose exec sim /entrypoint.sh ros2 launch medbot_bringup nav.launch.py

teleop:
	docker compose exec -it sim /entrypoint.sh ros2 run medbot_bringup arrow_teleop.py

teleop-classic:
	@echo "Use make teleop: it acquires the manual motion lease and releases it on stop."

# --- driving the running stack ----------------------------------------------

# make say TEXT="Роботе, до мене!"
say:
	docker compose exec sim /entrypoint.sh ros2 service call /mock/say \
	  robot_msgs/srv/MockSay "{text: '$(TEXT)', duration: 1.2}"

# make place-person X=1.0 Y=-0.5 [YAW=0.0] [NAME=person]
place-person:
	docker compose exec sim /entrypoint.sh ros2 service call /mock/place_person \
	  robot_msgs/srv/PlacePerson \
	  "{name: $(or $(NAME),person), x: $(X), y: $(Y), yaw: $(or $(YAW),0.0)}"

# Park the person far off the arena between trials.
person-clear:
	docker compose exec sim /entrypoint.sh ros2 service call /mock/place_person \
	  robot_msgs/srv/PlacePerson "{name: person, x: 50.0, y: 50.0, yaw: 0.0}"

locations:
	docker compose exec sim /entrypoint.sh ros2 service call /locations/list \
	  robot_msgs/srv/ListLocations "{}"

map-save:
	docker compose exec sim /entrypoint.sh ros2 run nav2_map_server map_saver_cli -f /maps/apartment

topics:
	docker compose exec sim /entrypoint.sh ros2 topic list

# --- seeing the simulation ---------------------------------------------------

GUI_URL = http://localhost:6080/vnc.html?autoconnect=1&resize=scale

# Gazebo's own GUI, attached to the running headless server and streamed to the
# browser (Xvfb + x11vnc + noVNC inside the container; macOS has no X server).
# The stack does not depend on it: close the tab or `make gui-stop` any time.
gui:
	docker compose exec -d sim /gui.sh
	@echo "Gazebo GUI: $(GUI_URL)"
	@command -v open >/dev/null && sleep 6 && open "$(GUI_URL)" || true

gui-stop:
	docker compose exec sim bash -c 'pkill -f "gz sim -g"; pkill -f "ruby.*gz.*-g"; true'

# make screenshot [NAME=slam-first-map]  ->  docs/screenshots/<NAME>.png
# Captures the virtual X screen (i.e. the Gazebo window) with scrot.
screenshot:
	@mkdir -p docs/screenshots
	@name=$(or $(NAME),sim-$$(date +%Y%m%d-%H%M%S)); \
	docker compose exec -T sim bash -c 'DISPLAY=:1 scrot -o /tmp/shot.png' && \
	docker compose cp sim:/tmp/shot.png "docs/screenshots/$$name.png" && \
	echo "saved docs/screenshots/$$name.png"

# --- tests ------------------------------------------------------------------

feedback:
	@echo "Task monitor: http://localhost:8080"
	@command -v open >/dev/null && open http://localhost:8080 || true

tts-model:
	docker compose run --rm sim ros2 run robot_feedback prepare_voice.py --warm-cache

# One-time: YOLOX detector weights (GitHub release) and the Gazebo Fuel furniture
# (ros2_ws/models/{detector,fuel}), each checked against a pinned sha256. Runs
# from the source tree, so it does not need `make ws` first.
vision-assets:
	docker compose run --rm sim python3 /ws/src/robot_vision/scripts/prepare_vision_assets.py

# Isolated domain: real task manager/gate with a deterministic Nav2 test double.
monitor-smoke:
	docker compose run --rm -e ROS_DOMAIN_ID=87 sim \
	  python3 /ws/src/medbot_bringup/test/integration/task_runtime.py

# Courier by voice: teach a place, leave it, get sent back (`make up` first).
scenario-smoke:
	docker compose exec -T sim /entrypoint.sh \
	  python3 /ws/src/medbot_bringup/test/integration/voice_location_scenario.py

# Requires a fresh simulated scene; creates and removes controlled obstacles.
recovery-smoke:
	docker compose exec -T sim /entrypoint.sh \
	  python3 /ws/src/medbot_bringup/test/integration/gazebo_recovery.py

test:
	docker compose run --rm --entrypoint bash sim -lc \
	  'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash 2>/dev/null; \
	   cd /ws && python3 -m pytest src/*/test -q'

# --- baseline vs improved comparison (docs/baseline-comparison-plan.md) -------

# A1: frozen grammar vs LLM on robot_eval/data/commands_uk.yaml. No stack needed.
# The LLM arm needs OPENAI_API_KEY (.env); ARGS='--audio' adds Piper -> WhisperX
# transcripts and WER and needs REPLICATE_API_TOKEN.
eval-commands:
	docker compose run --rm --entrypoint bash sim -lc \
	  'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash; \
	   python3 /ws/src/robot_eval/scripts/eval_commands.py $(ARGS)'

# Paired "come here" episodes B0 / S* / oracle against the running stack
# (`make up` first). Results: ros2_ws/logs/experiments/<run_id>/.
#   make trials ARGS='--distances 1,2,3 --per-distance 4 --repeats 2'
#   make trials ARGS='--capture-only --sigmas 5,10,20 --repeats 5'
trials:
	docker compose exec -T sim /entrypoint.sh ros2 run robot_eval come_here_trials.py $(ARGS)

# The whole T1 series (scripts/t1_series.sh): a fresh stack every 24 episodes,
# the first session's scenarios kept for the run, a failed block re-run whole.
# HOME_POSE (map frame x,y,yaw_deg): the robot stands in the kitchen doorway
# facing the living room - the pose with the most valid placements at 1/2/3 m
# in this 6 x 5 m flat (dry-run plans, docs/test-cases.md). TOUR: mapping drive
# through the living room at the start of every session, then home.
#   make trials-series RUN=t1_full1 REPEATS=3 PER_DISTANCE=7 DISTANCES=1,2,3
trials-series:
	RUN=$(RUN) REPEATS=$(or $(REPEATS),3) PER_DISTANCE=$(or $(PER_DISTANCE),7) \
	  DISTANCES=$(or $(DISTANCES),1$(comma)2$(comma)3) \
	  T1_HOME=$(or $(HOME_POSE),1.75$(comma)0.05$(comma)180) \
	  T1_TOUR=$(or $(TOUR),0$(comma)-0.2$(comma)0:-0.75$(comma)-0.2$(comma)0:0$(comma)0.8$(comma)0) \
	  scripts/t1_series.sh

# T3 / A3: "find the object" with V0 memory, V1 RGB+lidar, V2 RGB-D and the
# oracle on fixed scenes (robot_eval/objects.py). Teaches the places once per
# run; `make analyze RUN=<run_id>` writes the tables.
object-trials:
	docker compose exec -T sim /entrypoint.sh ros2 run robot_eval object_trials.py $(ARGS)

# A4: monitoring under faults - the stock Nav2 tree with a plain client (M0)
# against our task manager and monitor (M1), barrier / glass in the kitchen
# door (robot_eval/faults.py). `make analyze RUN=<run_id>` writes table D.
fault-trials:
	docker compose exec -T sim /entrypoint.sh ros2 run robot_eval fault_trials.py $(ARGS)

# The whole A4 series: door faults in chunks, every glass episode on a fresh
# stack (scripts/a4_series.sh). Hours of full load - one heavy job at a time.
#   make fault-series RUN=a4_full1 REPEATS=3 STARTS=north,west
fault-series:
	RUN=$(RUN) REPEATS=$(or $(REPEATS),3) STARTS=$(or $(STARTS),north$(comma)west) \
	  scripts/a4_series.sh

# Further T3 repeats as a series: a fresh stack every 24 episodes (6 blocks), a
# block with a harness failure re-run whole (scripts/t3_series.sh). FIRST_REPEAT numbers the
# repeats on from an earlier run, so both runs can be analysed together:
#   make object-series RUN=t3_full2 REPEATS=2 FIRST_REPEAT=1 SEED=20261116
#   make analyze RUN=t3_full2   (or analyze_trials.py on both run directories)
object-series:
	RUN=$(RUN) REPEATS=$(or $(REPEATS),2) FIRST_REPEAT=$(or $(FIRST_REPEAT),0) \
	  SEED=$(or $(SEED),20261114) scripts/t3_series.sh

# Offline ladder A2.0-A2.3 on the recorded inputs of a run; plain host python.
#   make replay RUN=<run_id>
replay:
	python3 ros2_ws/src/robot_eval/scripts/replay_ladder.py ros2_ws/logs/experiments/$(RUN)

# Tables (Wilson, McNemar, Wilcoxon) and plots for a trial run; plain host python.
#   make analyze RUN=<run_id>
analyze:
	python3 ros2_ws/src/robot_eval/scripts/analyze_trials.py ros2_ws/logs/experiments/$(RUN)

# System smoke test against the running stack (`make up` first): graph, clock,
# X3 scan, SLAM map, drive/stop, person + leg returns, mock DoA + transcript,
# location memory, one Nav2 goal. Prints a PASS/FAIL table; non-zero on failure.
smoke:
	docker compose exec -T sim /entrypoint.sh \
	  python3 /ws/src/medbot_bringup/scripts/sim_smoke.py

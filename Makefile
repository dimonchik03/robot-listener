.PHONY: image ws sim down shell slam nav teleop map-save topics

# Build the Docker image (ROS 2 Jazzy + Gazebo Harmonic + Nav2 + slam_toolbox)
image:
	docker compose build sim

# Compile the ROS 2 workspace inside the container
ws:
	docker compose run --rm sim colcon build --symlink-install

# Start the headless simulation (gz server + bridge + robot + foxglove on ws://localhost:8765)
sim:
	docker compose up sim

down:
	docker compose down --remove-orphans

# NB: `docker compose exec` bypasses the image ENTRYPOINT, so every exec goes
# through /entrypoint.sh to get the ROS environment sourced.
shell:
	docker compose exec sim /entrypoint.sh bash || docker compose run --rm sim bash

# Run inside a second terminal while `make sim` is up:
slam:
	docker compose exec sim /entrypoint.sh ros2 launch medbot_bringup slam.launch.py

nav:
	docker compose exec sim /entrypoint.sh ros2 launch medbot_bringup nav.launch.py

teleop:
	docker compose exec -it sim /entrypoint.sh ros2 run medbot_bringup arrow_teleop.py

teleop-classic:
	docker compose exec -it sim /entrypoint.sh ros2 run teleop_twist_keyboard teleop_twist_keyboard

map-save:
	docker compose exec sim /entrypoint.sh ros2 run nav2_map_server map_saver_cli -f /maps/apartment

topics:
	docker compose exec sim /entrypoint.sh ros2 topic list

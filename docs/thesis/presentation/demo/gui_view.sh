#!/usr/bin/env bash
# Viewer-only tweaks for the recording (runs INSIDE the sim container, after gui_record.sh):
# the two inner walls become see-through in the GUI client (the service toggles, so run this once), and the
# fault prop of the A4 series, parked outside the flat, is moved out of the picture. The robot's sensors are rendered by the
# server and do not see any of this.
source /opt/ros/jazzy/setup.bash
for _ in $(seq 1 60); do
  gz service -l 2>/dev/null | grep -q '^/gui/view/transparent$' && break
  sleep 1
done
sleep 6
for wall in ${WALLS:-wall_kitchen wall_bedroom}; do
  echo "$wall: $(gz service -s /gui/view/transparent --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean \
    --timeout 3000 --req "data: \"$wall\"" 2>&1 | tr '\n' ' ')"
done
gz service -s /world/apartment/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 3000 \
  --req 'name: "barrier_1", position: {x: 40, y: 40, z: 0.3}' >/dev/null
echo "viewer ready"

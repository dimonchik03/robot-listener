#!/usr/bin/env bash
# Gazebo GUI for a Docker host without an X server (macOS).
#
# The simulation server keeps running headless exactly as before; this script
# only ATTACHES the Qt client to it. Rendering goes to a virtual X screen (Xvfb,
# llvmpipe), x11vnc exports that screen and noVNC serves it to the host browser
# on http://localhost:6080. Closing the browser tab never touches the stack.
#
# Idempotent: every helper is started only if it is not already running, so
# `make gui` can be repeated after closing the Gazebo window.
set -e
source /opt/ros/jazzy/setup.bash
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash

export DISPLAY=:1
W=${GUI_W:-1400}
H=${GUI_H:-900}

# Test for a LIVE server, not for the socket file: a container that was killed
# leaves /tmp/.X11-unix/X1 behind, and an existence check then skips starting
# Xvfb and lets Qt abort with "could not connect to display :1".
if ! pgrep -x Xvfb >/dev/null; then
  rm -f /tmp/.X11-unix/X1
  Xvfb :1 -screen 0 "${W}x${H}x24" -nolisten tcp >/tmp/xvfb.log 2>&1 &
  for _ in $(seq 1 100); do pgrep -x Xvfb >/dev/null && [ -e /tmp/.X11-unix/X1 ] && break; sleep 0.1; done
  sleep 0.5
fi
pgrep -x x11vnc >/dev/null || \
  x11vnc -display :1 -forever -shared -nopw -quiet -localhost -rfbport 5900 \
    >/tmp/x11vnc.log 2>&1 &
pgrep -f 'websockify.*6080' >/dev/null || \
  websockify --web /usr/share/novnc 0.0.0.0:6080 localhost:5900 \
    >/tmp/novnc.log 2>&1 &

# GUI config: the stock Gazebo plugin set, camera parked just south of the room
# looking north across the whole 6x5 m apartment. Framed tight enough that the
# 0.35 x 0.13 m robot is actually recognisable - from further back it is a few
# pixels and reads as 'the robot is missing'. Regenerated on every start so screenshots are
# reproducible; orbit freely, the next `make gui` resets the view.
CFG_DIR="$HOME/.gz/sim/8"
DEFAULT_CFG=$(find /opt/ros/jazzy /usr/share -path '*gz-sim8*' -name gui.config 2>/dev/null | head -1)
if [ -n "$DEFAULT_CFG" ]; then
  mkdir -p "$CFG_DIR"
  # Drop the two right-hand docks (component inspector, entity tree): they eat
  # 40 % of the frame and a progress screenshot wants the arena, not the tree.
  python3 - "$DEFAULT_CFG" "$CFG_DIR/gui.config" <<'PY'
import re, sys
src, dst = sys.argv[1:3]
cfg = open(src).read()
for name in ('ComponentInspector', 'EntityTree'):
    cfg = re.sub(r'\s*<plugin filename="%s".*?</plugin>' % name, '', cfg, flags=re.S)
cfg = re.sub(r'<camera_pose>[^<]*</camera_pose>',
             '<camera_pose>0 -3.4 2.5 0 0.62 1.5708</camera_pose>', cfg)
open(dst, 'w').write(cfg)
PY
fi

export QT_QPA_PLATFORM=xcb
export QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE=1

if pgrep -f 'gz sim -g' >/dev/null || pgrep -f 'ruby.*gz.*-g' >/dev/null; then
  echo "gazebo gui already running"
  exit 0
fi
exec gz sim -g >/tmp/gz-gui.log 2>&1

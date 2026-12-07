#!/usr/bin/env bash
# Gazebo GUI for recording the defence demo (runs INSIDE the sim container).
#
#   docker compose exec -T sim bash -s < docs/thesis/presentation/demo/gui_record.sh
#
# Same idea as docker/gui.sh (Qt client on a virtual X screen, llvmpipe), but the
# window fills the whole screen and every tool panel is dropped, so a frame grab
# is the 3D scene and nothing else. The top bar of the window (TOP px) is cropped
# later by make_video.py. Stops a GUI that is already running.
set -e
source /opt/ros/jazzy/setup.bash
[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash

export DISPLAY=:1
# 1000 x 900 picture under a 48 px window bar. The camera hangs high above the flat and looks almost straight
# down through a narrow lens (36 deg): no wall hides the floor and the walls do not fan out over the rooms.
W=${GUI_W:-1000}
H=${GUI_H:-948}
CAM=${CAM:-0 -2.83 10.57 0 1.2915 1.5708}
FOV=${FOV:-36}

pkill -f 'gz sim -g' 2>/dev/null || true
pkill -f 'ruby.*gz.*-g' 2>/dev/null || true
pkill -x Xvfb 2>/dev/null || true
sleep 1
rm -f /tmp/.X11-unix/X1 /tmp/.X1-lock
Xvfb :1 -screen 0 "${W}x${H}x24" -nolisten tcp >/tmp/xvfb.log 2>&1 &
for _ in $(seq 1 100); do [ -e /tmp/.X11-unix/X1 ] && break; sleep 0.1; done
sleep 0.5

mkdir -p /tmp/demo
DEFAULT_CFG=$(find /opt/ros/jazzy /usr/share -path '*gz-sim8*' -name gui.config 2>/dev/null | head -1)
python3 - "$DEFAULT_CFG" /tmp/demo/gui.config "$W" "$H" "$CAM" "$FOV" <<'PY'
import re, sys
src, dst, w, h, cam, fov = sys.argv[1:7]
cfg = open(src).read()
for name in ('ComponentInspector', 'EntityTree', 'WorldControl', 'WorldStats', 'Shapes', 'Lights',
             'TransformControl', 'Screenshot', 'CopyPaste'):
    cfg = re.sub(r'\s*<plugin filename="%s".*?</plugin>' % name, '', cfg, flags=re.S)
cfg = re.sub(r'<camera_pose>[^<]*</camera_pose>',
             '<camera_pose>%s</camera_pose>\n  <horizontal_fov>%s</horizontal_fov>' % (cam, fov), cfg)
cfg = re.sub(r'<width>\d+</width>', '<width>%s</width>' % w, cfg, count=1)
cfg = re.sub(r'<height>\d+</height>', '<height>%s</height>' % h, cfg, count=1)
open(dst, 'w').write(cfg)
PY

export QT_QPA_PLATFORM=xcb
export QT_X11_NO_MITSHM=1
export LIBGL_ALWAYS_SOFTWARE=1
export LP_NUM_THREADS=${LP_NUM_THREADS:-3}
nohup gz sim -g --gui-config /tmp/demo/gui.config >/tmp/gz-gui.log 2>&1 &
echo "gazebo gui started on :1 (${W}x${H}), camera ${CAM}, fov ${FOV}"

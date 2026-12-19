#!/bin/bash
# novnc: starts a desktop in the container and says where the host's browser finds it. Run it again at any time.
set -euo pipefail
display=:99
logs=/tmp/novnc
mkdir -p $logs

running() { pgrep -f "^$1" > /dev/null; }
start() { setsid nohup "$@" > "$logs/$(basename "$1").log" 2>&1 < /dev/null & }

if ! running "Xvfb $display"; then
  sudo install -d -m 1777 /tmp/.X11-unix
  sudo rm -f /tmp/.X99-lock /tmp/.X11-unix/X99  # left by a container that was stopped
  start Xvfb $display -screen 0 "${NOVNC_SCREEN:-1920x1080x24}" -nolisten tcp
fi
for _ in {1..40}; do xdpyinfo -display $display > /dev/null 2>&1 && break; sleep 0.25; done
xdpyinfo -display $display > /dev/null || { cat $logs/Xvfb.log >&2; exit 1; }

running openbox || DISPLAY=$display start openbox
running x11vnc || start x11vnc -display $display -localhost -forever -shared -nopw -quiet
running "/usr/bin/python3 /usr/bin/websockify" || start websockify --web /usr/share/novnc "${NOVNC_LISTEN:-0.0.0.0}:6080" localhost:5900
echo "http://localhost:${NOVNC_PORT:-6080}/vnc.html?autoconnect=1&resize=scale"

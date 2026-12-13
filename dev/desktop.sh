#!/usr/bin/env bash
set -euo pipefail

Xvfb "$DISPLAY" -screen 0 1440x900x24 -nolisten tcp &
for attempt in {1..50}; do
    if xdpyinfo >/dev/null 2>&1; then break; fi
    sleep 0.1
done
openbox >/tmp/openbox.log 2>&1 &
xterm -title 'ROS2 Jazzy' -geometry 100x28+10+10 &
x11vnc -display "$DISPLAY" -localhost -forever -shared -nopw     -rfbport 5900 >/tmp/x11vnc.log 2>&1 &
exec websockify --web /usr/share/novnc 6080 localhost:5900

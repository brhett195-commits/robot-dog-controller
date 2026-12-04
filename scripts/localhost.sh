#!/bin/sh
# Keep http://localhost:8081 pointed at the robot phone. Wireless adb reconnects every so often and each time it drops
# the port forward, so localhost stops loading; this puts it back within 2 s, for as long as it runs. Ctrl-C stops it.
#   sh scripts/localhost.sh
ADB=${ADB:-$HOME/Library/Android/sdk/platform-tools/adb}
PORT=8081
was=""
while true; do
  if ! "$ADB" forward --list 2>/dev/null | grep -q "tcp:$PORT tcp:$PORT"; then
    if "$ADB" get-state >/dev/null 2>&1; then
      "$ADB" forward tcp:$PORT tcp:$PORT >/dev/null 2>&1 && now="ok" || now="forward failed"
    else
      now="no phone on adb (same Wi-Fi? wireless debugging on?)"
    fi
  else
    now="ok"
  fi
  if [ "$now" != "$was" ]; then
    if [ "$now" = "ok" ]; then echo "$(date +%H:%M:%S) http://localhost:$PORT is up"; else echo "$(date +%H:%M:%S) $now"; fi
    was=$now
  fi
  sleep 2
done

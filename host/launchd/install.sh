#!/bin/sh
# Install the daemon as a per-user LaunchAgent (starts at login, restarts on exit).
# Usage: host/launchd/install.sh [extra daemon args, e.g. --trmnl http://192.168.20.10:4567]
set -eu
HOST_DIR="$(cd "$(dirname "$0")/.." && pwd)"
LABEL=com.reterminal-usb.daemon
PLIST="$HOME/Library/LaunchAgents/$LABEL.plist"
LOG_DIR="$HOME/Library/Logs/reterminal-usb"
mkdir -p "$LOG_DIR" "$HOME/Library/LaunchAgents"

ARGS=""
for a in "$@"; do
  a=$(printf '%s' "$a" | sed 's/&/\&amp;/g; s/</\&lt;/g; s/>/\&gt;/g')
  ARGS="$ARGS    <string>$a</string>
"
done

cat > "$PLIST" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>Label</key><string>$LABEL</string>
  <key>ProgramArguments</key>
  <array>
    <string>$HOST_DIR/.venv/bin/python</string>
    <string>$HOST_DIR/daemon.py</string>
$ARGS  </array>
  <key>WorkingDirectory</key><string>$HOST_DIR</string>
  <key>RunAtLoad</key><true/>
  <key>KeepAlive</key><true/>
  <key>ThrottleInterval</key><integer>10</integer>
  <key>StandardOutPath</key><string>$LOG_DIR/daemon.log</string>
  <key>StandardErrorPath</key><string>$LOG_DIR/daemon.log</string>
</dict>
</plist>
PLIST

DOMAIN="gui/$(id -u)"
launchctl bootout "$DOMAIN/$LABEL" 2>/dev/null || true
# bootout returns before launchd has removed the job; bootstrapping the same
# label too early fails with "Input/output error".
i=0
while launchctl print "$DOMAIN/$LABEL" >/dev/null 2>&1 && [ $i -lt 50 ]; do sleep 0.1; i=$((i + 1)); done
i=0
until launchctl bootstrap "$DOMAIN" "$PLIST"; do
  i=$((i + 1))
  [ $i -ge 5 ] && { echo "launchctl bootstrap failed" >&2; exit 1; }
  sleep 1
done
echo "installed $PLIST; logs in $LOG_DIR/daemon.log; API on http://127.0.0.1:8787"

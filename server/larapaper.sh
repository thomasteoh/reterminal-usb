#!/bin/sh
# LaraPaper (TRMNL BYOS server) in Apple's `container` runtime.
#
#   server/larapaper.sh up       create (first run) or start the container
#   server/larapaper.sh down     stop it (data is kept in named volumes)
#   server/larapaper.sh status   container state and HTTP check
#   server/larapaper.sh logs     follow container logs
#   server/larapaper.sh update   pull the latest image and recreate (data kept)
#   server/larapaper.sh login-on|login-off  start (or stop starting) it at login
#
# Config: ~/.config/reterminal-usb/larapaper.env (created on first run, mode 600).
# Override with LARAPAPER_PORT and LARAPAPER_URL on first run.
set -eu

NAME=larapaper
IMAGE=ghcr.io/usetrmnl/larapaper:latest
CONF_DIR="${XDG_CONFIG_HOME:-$HOME/.config}/reterminal-usb"
ENV_FILE="$CONF_DIR/larapaper.env"
PORT="${LARAPAPER_PORT:-4567}"

ensure_env() {
  [ -f "$ENV_FILE" ] && return
  mkdir -p "$CONF_DIR"
  umask 077
  url="${LARAPAPER_URL:-http://$(scutil --get LocalHostName 2>/dev/null || hostname -s).local:$PORT}"
  cat > "$ENV_FILE" <<EOF
APP_KEY=base64:$(openssl rand -base64 32)
APP_URL=$url
PHP_OPCACHE_ENABLE=1
TRMNL_PROXY_REFRESH_MINUTES=15
DB_DATABASE=database/storage/database.sqlite
EOF
  echo "wrote $ENV_FILE (APP_URL=$url)"
}

exists() { container inspect "$NAME" >/dev/null 2>&1; }

create() {
  ensure_env
  container system status >/dev/null 2>&1 || container system start --enable-kernel-install
  for v in larapaper-db larapaper-images; do
    container volume inspect "$v" >/dev/null 2>&1 || container volume create "$v" >/dev/null
  done
  # Apple's runtime creates volumes owned by root (Docker would copy the
  # image's ownership); LaraPaper runs as www-data (82), so hand them over.
  container run --rm --user 0 --entrypoint chown \
    -v larapaper-db:/v/db -v larapaper-images:/v/images \
    "$IMAGE" 82:82 /v/db /v/images
  container run -d --name "$NAME" \
    --arch arm64 \
    -p "0.0.0.0:$PORT:8080" \
    --env-file "$ENV_FILE" \
    -v larapaper-db:/var/www/html/database/storage \
    -v larapaper-images:/var/www/html/storage/app/public/images/generated \
    "$IMAGE"
}

wait_http() {
  i=0
  while [ $i -lt 60 ]; do
    code=$(curl -s -o /dev/null -w '%{http_code}' -m 3 "http://127.0.0.1:$PORT/" || true)
    case "$code" in 2??|3??) echo "LaraPaper is up: $(grep '^APP_URL=' "$ENV_FILE" | cut -d= -f2-)"; return 0;; esac
    i=$((i + 1)); sleep 2
  done
  echo "LaraPaper did not answer on port $PORT; see: $0 logs" >&2
  return 1
}

case "${1:-}" in
  up)
    container system status >/dev/null 2>&1 || container system start --enable-kernel-install
    if exists; then container start "$NAME" >/dev/null 2>&1 || true; else create; fi
    wait_http ;;
  down)   container stop "$NAME" ;;
  status) container list --all | (head -1; grep "$NAME" || true)
          curl -s -o /dev/null -w "HTTP %{http_code} from http://127.0.0.1:$PORT/\n" -m 3 "http://127.0.0.1:$PORT/" || true ;;
  logs)   container logs -f "$NAME" ;;
  update)
    container image pull "$IMAGE"
    exists && { container stop "$NAME" >/dev/null 2>&1 || true; container delete "$NAME"; }
    create && wait_http ;;
  login-on)
    # Apple's runtime has no restart policy: a LaunchAgent runs `up` at login.
    LABEL=com.reterminal-usb.larapaper
    PLIST="$HOME/Library/LaunchAgents/$LABEL.plist"
    LOG_DIR="$HOME/Library/Logs/reterminal-usb"
    SELF="$(cd "$(dirname "$0")" && pwd)/$(basename "$0")"
    mkdir -p "$LOG_DIR" "$HOME/Library/LaunchAgents"
    cat > "$PLIST" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>Label</key><string>$LABEL</string>
  <key>ProgramArguments</key>
  <array><string>/bin/sh</string><string>$SELF</string><string>up</string></array>
  <key>EnvironmentVariables</key>
  <dict><key>PATH</key><string>/opt/homebrew/bin:/usr/local/bin:/usr/bin:/bin:/usr/sbin:/sbin</string></dict>
  <key>RunAtLoad</key><true/>
  <key>StandardOutPath</key><string>$LOG_DIR/larapaper.log</string>
  <key>StandardErrorPath</key><string>$LOG_DIR/larapaper.log</string>
</dict>
</plist>
PLIST
    launchctl bootout "gui/$(id -u)/$LABEL" 2>/dev/null || true
    i=0; while launchctl print "gui/$(id -u)/$LABEL" >/dev/null 2>&1 && [ $i -lt 50 ]; do sleep 0.1; i=$((i + 1)); done
    launchctl bootstrap "gui/$(id -u)" "$PLIST"
    echo "installed $PLIST; log in $LOG_DIR/larapaper.log" ;;
  login-off)
    LABEL=com.reterminal-usb.larapaper
    launchctl bootout "gui/$(id -u)/$LABEL" 2>/dev/null || true
    rm -f "$HOME/Library/LaunchAgents/$LABEL.plist"; echo "removed $LABEL" ;;
  *) sed -n '2,13p' "$0"; exit 2 ;;
esac

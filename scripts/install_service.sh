#!/usr/bin/env bash
# Run flight_console at boot as a systemd user service (restarts on failure).
#   scripts/install_service.sh            # install and start
#   scripts/install_service.sh --remove   # stop and remove
# Needs "loginctl enable-linger $USER" once (sudo), so the service runs without anyone logged in.
set -euo pipefail
cd "$(dirname "$0")/.."
UNIT="$HOME/.config/systemd/user/flight-console.service"

if [[ "${1:-}" == "--remove" ]]; then
  systemctl --user disable --now flight-console.service 2>/dev/null || true
  rm -f "$UNIT"; systemctl --user daemon-reload
  echo "removed"; exit 0
fi

[[ -x .venv/bin/flight-console ]] || { echo "run scripts/setup.sh first"; exit 1; }
mkdir -p "$(dirname "$UNIT")"
cat > "$UNIT" <<EOF
[Unit]
Description=AeroMosaix flight console (web UI on :8080; reads TELEM2 read-only)
After=network-online.target

[Service]
WorkingDirectory=$(pwd)
ExecStart=$(pwd)/.venv/bin/flight-console --config $(pwd)/config/console.yaml
# SIGINT: the console stops its recorders cleanly (they finalise their files)
KillSignal=SIGINT
TimeoutStopSec=90
Restart=on-failure
RestartSec=3

[Install]
WantedBy=default.target
EOF
systemctl --user daemon-reload
systemctl --user enable --now flight-console.service
loginctl show-user "$USER" -p Linger | grep -q yes || echo "note: run 'sudo loginctl enable-linger $USER' so it starts at boot without a login"
echo "running: http://$(hostname):8080  (logs: journalctl --user -u flight-console -f)"

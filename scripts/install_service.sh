#!/usr/bin/env bash
# Run flight_console all the time, on port 80: http://<drone>/ (LAN and Tailscale).
#   scripts/install_service.sh            # install (or update) and start; uses sudo
#   scripts/install_service.sh --remove   # stop and remove
#
# systemd owns port 80 (flight-console.socket) and hands the open socket to the console, which runs
# as this user with no added privilege (no root, no capabilities). Starts at boot without a login,
# restarts when it stops. Logs: journalctl -u flight-console -f
set -euo pipefail
cd "$(dirname "$0")/.."
DIR=$(pwd)
RUN_USER=${SUDO_USER:-$USER}
PORT=${FLIGHT_CONSOLE_PORT:-80}
SD=/etc/systemd/system

if [[ "${1:-}" == "--remove" ]]; then
  sudo systemctl disable --now flight-console.service flight-console.socket 2>/dev/null || true
  sudo rm -f $SD/flight-console.service $SD/flight-console.socket
  sudo systemctl daemon-reload
  echo "removed"; exit 0
fi

[[ -x .venv/bin/flight-console ]] || { echo "run scripts/setup.sh first"; exit 1; }
# an older per-user unit (earlier version of this script) would read TELEM2 too
systemctl --user disable --now flight-console.service 2>/dev/null || true
rm -f "$HOME/.config/systemd/user/flight-console.service"

sudo tee $SD/flight-console.socket >/dev/null <<EOF
[Unit]
Description=AeroMosaix flight console: web port $PORT

[Socket]
ListenStream=$PORT
BindIPv6Only=both
NoDelay=true

[Install]
WantedBy=sockets.target
EOF

sudo tee $SD/flight-console.service >/dev/null <<EOF
[Unit]
Description=AeroMosaix flight console (web UI; reads TELEM2 read-only, sends nothing to PX4)
Requires=flight-console.socket
After=flight-console.socket network-online.target
Wants=network-online.target

[Service]
User=$RUN_USER
Group=$RUN_USER
WorkingDirectory=$DIR
ExecStart=$DIR/.venv/bin/flight-console --config $DIR/config/console.yaml
# SIGINT to the console only: it stops its recorders cleanly (they finalise their files), then exits
KillMode=mixed
KillSignal=SIGINT
TimeoutStopSec=90
Restart=always
RestartSec=3
# hardening that leaves the console its job (serial port, USB camera, ROS 2, files under \$HOME)
NoNewPrivileges=yes
ProtectSystem=full
ProtectControlGroups=yes
ProtectKernelModules=yes
RestrictSUIDSGID=yes
LockPersonality=yes

[Install]
WantedBy=multi-user.target
EOF

# Reset map and Pause / Resume (console live map panel): this user may restart, stop and start
# live-map.service, and nothing else (not enable/disable, no other unit).
# polkit, not sudo: the service runs with NoNewPrivileges.
sudo tee /etc/polkit-1/rules.d/50-flight-console-live-map.rules >/dev/null <<POLKIT
// flight_console: Reset map restarts the live map (flight_console scripts/install_service.sh)
polkit.addRule(function (action, subject) {
  if (action.id == "org.freedesktop.systemd1.manage-units" && subject.user == "$USER" &&
      action.lookup("unit") == "live-map.service" &&
      ["restart", "stop", "start"].indexOf(action.lookup("verb")) >= 0) {
    return polkit.Result.YES;
  }
});
POLKIT
# Restart / Power off (console header): this user may reboot and power off the computer through
# logind, and nothing more (not with inhibitors overridden, no other action).
sudo tee /etc/polkit-1/rules.d/50-flight-console-power.rules >/dev/null <<POLKIT
// flight_console: Restart / Power off the drone computer (flight_console scripts/install_service.sh)
polkit.addRule(function (action, subject) {
  if (subject.user == "$USER" &&
      ["org.freedesktop.login1.reboot", "org.freedesktop.login1.reboot-multiple-sessions",
       "org.freedesktop.login1.power-off", "org.freedesktop.login1.power-off-multiple-sessions"
      ].indexOf(action.id) >= 0) {
    return polkit.Result.YES;
  }
});
POLKIT
sudo systemctl daemon-reload
sudo systemctl enable flight-console.socket flight-console.service
sudo systemctl restart flight-console.socket flight-console.service
sleep 4
systemctl --no-pager --lines=0 status flight-console.service | head -4
echo "running: http://$(hostname)/  ·  logs: journalctl -u flight-console -f"
echo "manual runs (development): sudo systemctl stop flight-console first; only one program may read TELEM2"

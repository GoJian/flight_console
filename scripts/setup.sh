#!/usr/bin/env bash
# Create or refresh this repo's environment. Safe to re-run.
#   scripts/setup.sh            # .venv (Python from .python-version, via uv)
#
# The .venv is isolated from ROS 2: /opt/ros/<distro> puts its Python packages on
# PYTHONPATH, which can break the venv's tools (seen with Foxy's 3.8 packages and pytest plugins). A .pth hook in
# the venv drops every /opt/ros path at interpreter start-up, so the venv works
# whether or not ROS is sourced in the shell.
set -euo pipefail
cd "$(dirname "$0")/.."

command -v uv >/dev/null || { echo "uv not found: curl -LsSf https://astral.sh/uv/install.sh | sh"; exit 1; }


env -u PYTHONPATH uv sync --extra dev "$@"

site="$(env -u PYTHONPATH .venv/bin/python -c 'import sysconfig; print(sysconfig.get_paths()["purelib"])')"
cat > "$site/_aeromosaix_ros_isolation.pth" <<'PTH'
import sys; sys.path[:] = [p for p in sys.path if not p.startswith('/opt/ros/')]
PTH
echo "ready: $(pwd)/.venv ($(.venv/bin/python --version)); ROS paths isolated"

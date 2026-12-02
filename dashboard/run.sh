#!/usr/bin/env bash
# Start the live dashboard on http://localhost:8501 (settings and passwords: ../.env, see readme.md)
# Extra arguments go to Streamlit, e.g.:  ./run.sh --server.port 8600
set -eo pipefail

here="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
venv="${DASHBOARD_VENV:-$(cd "$here/../../.." && pwd)/.venv-dashboard}"

ros_setup="/opt/ros/${ROS_DISTRO:-lyrical}/setup.bash"
if ! python3 -c 'import rclpy' 2>/dev/null && [ -f "$ros_setup" ]; then
    source "$ros_setup"             # without ROS only the Cloud views are available
fi

if [ ! -x "$venv/bin/python" ] || ! "$venv/bin/python" -c 'import streamlit, paho.mqtt' 2>/dev/null; then
    echo "Setting up $venv (first run only)..."
    # --system-site-packages: rclpy and numpy come from the system / ROS install
    [ -x "$venv/bin/python" ] || python3 -m venv --system-site-packages "$venv"
    "$venv/bin/pip" install -r "$here/requirements.txt"
fi

cd "$here"
exec "$venv/bin/python" -m streamlit run app.py \
    --server.address localhost \
    --server.headless true \
    --browser.gatherUsageStats false \
    "$@"

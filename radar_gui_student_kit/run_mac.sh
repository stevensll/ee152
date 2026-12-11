#!/usr/bin/env bash
# Launch the Radar Readout GUI on macOS / Linux.
# Creates and populates the .venv/ on first run.

set -e
cd "$(dirname "$0")"

if [ ! -d ".venv" ]; then
    echo "First run: creating virtual environment in .venv/ ..."
    python3 -m venv .venv
    # shellcheck disable=SC1091
    source .venv/bin/activate
    pip install --upgrade pip
    pip install -r requirements.txt
else
    # shellcheck disable=SC1091
    source .venv/bin/activate
fi

python radar_gui.py

#!/bin/bash
# Scenario editor (Ben 23 Nov): server (if not running) + a browser window.
#   bash tools/start_scenario_editor.sh
REPO_DIR="$HOME/UAV-Triage"
PORT="${UAV_EDITOR_PORT:-8771}"
URL="http://127.0.0.1:$PORT/"
mkdir -p "$REPO_DIR/logs"
if ! curl -s -o /dev/null "$URL"; then
    nohup python3 "$REPO_DIR/tools/scenario_editor.py" --port "$PORT" > "$REPO_DIR/logs/scenario_editor.log" 2>&1 &
    for _ in $(seq 1 40); do curl -s -o /dev/null "$URL" && break; sleep 0.25; done
fi
curl -s -o /dev/null "$URL" || { echo "editor did not start - see logs/scenario_editor.log"; exit 1; }
echo "scenario editor: $URL"
for b in chromium chromium-browser google-chrome google-chrome-stable; do
    command -v "$b" > /dev/null && { nohup "$b" --user-data-dir="$HOME/.cache/uav_editor_profile" --app="$URL" --no-first-run > /dev/null 2>&1 & exit 0; }
done
command -v firefox > /dev/null && { nohup firefox --new-window "$URL" > /dev/null 2>&1 & exit 0; }
echo "No browser found: open $URL by hand."

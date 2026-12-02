#!/bin/bash
# Scenario editor (Ben 23 Nov): server (if not running) + a browser window.
#   bash tools/start_scenario_editor.sh
# Ben 24 Nov: full screen without an address bar (kiosk) on the manager screen, like the
# other study windows; close it with the editor's "Close editor" button (or Alt+F4).
REPO_DIR="$HOME/UAV-Triage"
PORT="${UAV_EDITOR_PORT:-8771}"
URL="http://127.0.0.1:$PORT/"
PROF=uav_editor_profile
mkdir -p "$REPO_DIR/logs"
if ! curl -s -o /dev/null "$URL"; then
    nohup python3 "$REPO_DIR/tools/scenario_editor.py" --port "$PORT" > "$REPO_DIR/logs/scenario_editor.log" 2>&1 &
    for _ in $(seq 1 40); do curl -s -o /dev/null "$URL" && break; sleep 0.25; done
fi
curl -s -o /dev/null "$URL" || { echo "editor did not start - see logs/scenario_editor.log"; exit 1; }
echo "scenario editor: $URL"
if pgrep -f "$PROF" > /dev/null; then
    echo "editor window already open"
    command -v wmctrl > /dev/null && wmctrl -a "EGLe Scenario Editor"
    exit 0
fi
POS=""
read -r X Y W H < <(python3 "$REPO_DIR/tools/displays.py" geom manager) && POS="$X,$Y"
for b in chromium chromium-browser google-chrome google-chrome-stable; do
    if command -v "$b" > /dev/null; then
        mkdir -p "$HOME/.cache/$PROF"
        ARGS=(--user-data-dir="$HOME/.cache/$PROF" --kiosk "$URL" --no-first-run --disable-session-crashed-bubble --noerrdialogs)
        [ -n "$POS" ] && ARGS+=(--window-position="$POS" --window-size="$W,$H")
        nohup "$b" "${ARGS[@]}" > /dev/null 2>&1 &
        [ -f "$REPO_DIR/tools/place_window.sh" ] && bash "$REPO_DIR/tools/place_window.sh" "EGLe Scenario Editor" manager > /dev/null 2>&1 &
        exit 0
    fi
done
if command -v firefox > /dev/null; then
    if [ -d "$HOME/snap/firefox" ]; then P="$HOME/snap/firefox/common/$PROF"; else P="$HOME/.cache/${PROF}_ff"; fi
    mkdir -p "$P"
    nohup firefox -no-remote -profile "$P" --kiosk "$URL" > /dev/null 2>&1 &
    [ -f "$REPO_DIR/tools/place_window.sh" ] && bash "$REPO_DIR/tools/place_window.sh" "EGLe Scenario Editor" manager > /dev/null 2>&1 &
    exit 0
fi
echo "No browser found: open $URL by hand."

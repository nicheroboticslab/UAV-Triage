#!/bin/bash
# Study-manager portal (N12): start the server if it is not running, then open it
# full-screen on the "manager" monitor (study.json displays.manager; check with
# python3 tools/displays.py). Own browser profile, so stop_session.sh never closes it.
#   bash tools/start_manager.sh
#   bash tools/start_manager.sh --no-window     # server only
REPO_DIR="$HOME/UAV-Triage"
PORT="${UAV_MANAGER_PORT:-8770}"
URL="http://127.0.0.1:$PORT/"
mkdir -p "$REPO_DIR/logs"

if ! curl -s -o /dev/null "$URL"; then
    nohup python3 "$REPO_DIR/tools/study_manager.py" --port "$PORT" > "$REPO_DIR/logs/study_manager.log" 2>&1 &
    for _ in $(seq 1 40); do curl -s -o /dev/null "$URL" && break; sleep 0.25; done
fi
curl -s -o /dev/null "$URL" || { echo "manager did not start - see logs/study_manager.log"; exit 1; }
echo "study manager: $URL"
[ "$1" = "--no-window" ] && exit 0

POS=""
read -r X Y W H < <(python3 "$REPO_DIR/tools/displays.py" geom manager) && POS="$X,$Y"
for b in chromium chromium-browser google-chrome google-chrome-stable; do
    if command -v "$b" > /dev/null; then
        PROFILE="$HOME/.cache/uav_manager_profile"; mkdir -p "$PROFILE"
        ARGS=(--user-data-dir="$PROFILE" --app="$URL" --no-first-run --disable-session-crashed-bubble --noerrdialogs)
        [ -n "$POS" ] && ARGS+=(--window-position="$POS" --window-size="$W,$H")
        nohup "$b" "${ARGS[@]}" > /dev/null 2>&1 &
        bash "$REPO_DIR/tools/place_window.sh" "EGLe Study Manager" manager > /dev/null 2>&1 &
        exit 0
    fi
done
if command -v firefox > /dev/null; then
    if [ -d "$HOME/snap/firefox" ]; then PROFILE="$HOME/snap/firefox/common/uav_manager_profile"
    else PROFILE="$HOME/.cache/uav_manager_profile_ff"; fi
    mkdir -p "$PROFILE"
    nohup firefox -no-remote -profile "$PROFILE" --new-window "$URL" > /dev/null 2>&1 &
    bash "$REPO_DIR/tools/place_window.sh" "EGLe Study Manager" manager > /dev/null 2>&1 &
    exit 0
fi
echo "No browser found: open $URL by hand."

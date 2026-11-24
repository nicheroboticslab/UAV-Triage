#!/bin/bash
# UAV-Triage: START HERE (Ben 23 Nov). Opens the study manager, from which every block is
# set up, launched (tools/launch_stack.sh), started and stopped.
#   ./run.sh
#
# Study-manager portal (N12): start the server if it is not running, then open it
# full-screen on the "manager" monitor (study.json displays.manager; check with
# python3 tools/displays.py). Own browser profile, so stop_session.sh never closes it.
#   ./run.sh
#   ./run.sh --no-window     # server only
# Closes everything from earlier runs first (see below).
REPO_DIR="$HOME/UAV-Triage"
PORT="${UAV_MANAGER_PORT:-8770}"
URL="http://127.0.0.1:$PORT/"
mkdir -p "$REPO_DIR/logs"

# Ben 23 Nov: a fresh start every time. A pilot still running is stopped cleanly first
# (stop_session.sh: logs closed, run archived and graded); then everything left over from
# earlier runs is closed - simulator stack, start gate, scenario editor, the old manager
# and its window - and the start signal is cleared.
SIM="px4|MicroXRCEAgent|QGroundControl|autonomous_uav|gz sim|camera_view|flow_animator|report_portal|uav_portal_profile|start_gate.py"
MGR="study_manager.py|uav_manager_profile|scenario_editor.py|uav_editor_profile"
if pgrep -f "python3 .*autonomous_uav_stage5.py" > /dev/null; then
    echo "A run is still active: stopping it cleanly (stop_session.sh) ..."
    bash "$REPO_DIR/tools/stop_session.sh" || true
    sleep 2
fi
if pgrep -f "$SIM|$MGR" > /dev/null; then
    echo "Closing leftover processes:"
    pgrep -af "$SIM|$MGR" | grep -v -E "pgrep|run\.sh" | cut -c1-110
    pkill -f "$SIM|$MGR"
    sleep 2
    pkill -9 -f "$SIM|$MGR" 2> /dev/null
    sleep 1
fi
rm -f /tmp/uav_start_signal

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
        ARGS=(--user-data-dir="$PROFILE" --kiosk "$URL" --no-first-run --disable-session-crashed-bubble --noerrdialogs)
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
    # Ben 23 Nov: kiosk = true full screen, no toolbar sliding down at the top (close: Alt+F4)
    nohup firefox -no-remote -profile "$PROFILE" --kiosk "$URL" > /dev/null 2>&1 &
    bash "$REPO_DIR/tools/place_window.sh" "EGLe Study Manager" manager > /dev/null 2>&1 &
    exit 0
fi
echo "No browser found: open $URL by hand."

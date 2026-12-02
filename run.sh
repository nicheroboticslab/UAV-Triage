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
# Closes everything from earlier runs first, then opens all three screens (see below).
REPO_DIR="$HOME/UAV-Triage"
PORT="${UAV_MANAGER_PORT:-8770}"
URL="http://127.0.0.1:$PORT/"
mkdir -p "$REPO_DIR/logs"

# Ben 23 Nov: a fresh start every time. A pilot still running is stopped cleanly first
# (stop_session.sh: logs closed, run archived and graded); then everything left over from
# earlier runs is closed - simulator stack, start gate, scenario editor, the old manager
# and its window - and the start signal is cleared.
SIM="px4|MicroXRCEAgent|QGroundControl|autonomous_uav|gz sim|camera_view|flow_animator|report_portal|uav_portal_profile|start_gate.py"
MGR="study_manager.py|uav_manager_profile|uav_participant_profile|uav_standby_profile|scenario_editor.py|uav_editor_profile"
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

# Ben 24 Nov: all three screens open once and stay open across blocks.
#   manager (screen "manager")      -> the study manager
#   portal  (participant monitor)   -> participant screen: questionnaire / waiting page; the report
#                                      portal opens on top of it during a run
#   camera  (projector)             -> "OFFLINE" standby; the live camera opens on top during a run
open_kiosk() {   # open_kiosk <url> <role> <window title> <profile name>
    local url="$1" role="$2" title="$3" prof="$4" X Y W H POS=""
    read -r X Y W H < <(python3 "$REPO_DIR/tools/displays.py" geom "$role") && POS="$X,$Y"
    for b in chromium chromium-browser google-chrome google-chrome-stable; do
        if command -v "$b" > /dev/null; then
            mkdir -p "$HOME/.cache/$prof"
            local ARGS=(--user-data-dir="$HOME/.cache/$prof" --kiosk "$url" --no-first-run --disable-session-crashed-bubble --noerrdialogs)
            [ -n "$POS" ] && ARGS+=(--window-position="$POS" --window-size="$W,$H")
            nohup "$b" "${ARGS[@]}" > /dev/null 2>&1 &
            bash "$REPO_DIR/tools/place_window.sh" "$title" "$role" > /dev/null 2>&1 &
            return 0
        fi
    done
    if command -v firefox > /dev/null; then
        local P
        if [ -d "$HOME/snap/firefox" ]; then P="$HOME/snap/firefox/common/$prof"; else P="$HOME/.cache/${prof}_ff"; fi
        mkdir -p "$P"
        # kiosk = true full screen, no toolbar sliding down at the top (close: Alt+F4)
        nohup firefox -no-remote -profile "$P" --kiosk "$url" > /dev/null 2>&1 &
        bash "$REPO_DIR/tools/place_window.sh" "$title" "$role" > /dev/null 2>&1 &
        return 0
    fi
    echo "No browser found: open $url by hand."
}
open_kiosk "$URL" manager "EGLe Study Manager" uav_manager_profile
sleep 2
open_kiosk "${URL}participant" portal "EGLe Participant Screen" uav_participant_profile
sleep 2
open_kiosk "${URL}standby" camera "EGLe Projector Standby" uav_standby_profile

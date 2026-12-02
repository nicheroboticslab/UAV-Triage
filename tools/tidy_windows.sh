#!/bin/bash
# Ben 24 Nov: minimize the launcher's helper windows (terminals, Gazebo GUI, QGroundControl)
# so only the participant views stay up. Windows that existed before the launch (study
# manager, participant screen, your own terminals) are never touched.
#   bash tools/tidy_windows.sh snapshot FILE        # before launching: remember existing windows
#   bash tools/tidy_windows.sh minimize FILE [SEC]  # minimize new windows for SEC s (default 60)
# Kept: the operator portal and the camera view (titles below).
KEEP="EGLe Operator Station|EGLe Camera"
ALSO="Launcher \(study manager\)"        # the Launch terminal itself (opened before the snapshot)
MODE="$1"; FILE="$2"; SEC="${3:-60}"
command -v wmctrl > /dev/null || { echo "[tidy] wmctrl not installed: windows left as they are"; exit 0; }
if [ "$MODE" = "snapshot" ]; then
    wmctrl -l | awk '{print $1}' > "$FILE"; exit 0
fi
minimize() {
    if command -v xdotool > /dev/null; then xdotool windowminimize "$(printf '%d' "$1")" 2> /dev/null
    else wmctrl -i -r "$1" -b add,hidden; fi
}
declare -A done_ids
end=$((SECONDS + SEC))
while [ $SECONDS -lt $end ]; do
    while read -r id _ _ title; do
        [ -n "${done_ids[$id]}" ] && continue
        echo "$title" | grep -qE "$KEEP" && { done_ids[$id]=1; continue; }
        if ! grep -qx "$id" "$FILE" 2> /dev/null || echo "$title" | grep -qE "$ALSO"; then
            minimize "$id"; done_ids[$id]=1; echo "[tidy] minimized: $title"
        fi
    done < <(wmctrl -l)
    sleep 2
done

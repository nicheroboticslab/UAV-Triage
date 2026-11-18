#!/usr/bin/env bash
# Record every monitor to its own video file (Ben, 18 Nov demo).
#   bash tools/record_monitors.sh            # start; press Enter (or Ctrl+C) to stop all
#   bash tools/record_monitors.sh --no-audio
# Files: ~/demo_<time>/monitor<N>_<output>.mp4 (+ system audio in the first file).
# Uses `xrandr --listmonitors` geometry (X11). ultrafast preset keeps CPU load low.
set -u
OUT="$HOME/demo_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OUT"
AUDIO=1; [ "${1:-}" = "--no-audio" ] && AUDIO=0
PIDS=()
i=0
while read -r name geom; do
    w=${geom%%/*}; rest=${geom#*x}; h=${rest%%/*}
    x=$(echo "$geom" | cut -d+ -f2); y=$(echo "$geom" | cut -d+ -f3)
    i=$((i + 1))
    f="$OUT/monitor${i}_${name}.mp4"
    a=()
    if [ $AUDIO = 1 ] && [ $i = 1 ]; then a=(-f pulse -i default -c:a aac); fi
    ffmpeg -hide_banner -loglevel error -f x11grab -framerate 30 -video_size "${w}x${h}" -i "${DISPLAY}+${x},${y}" \
        "${a[@]}" -c:v libx264 -preset ultrafast -crf 23 -pix_fmt yuv420p "$f" < /dev/null &
    PIDS+=($!)
    echo "recording monitor $i ($name, ${w}x${h}+${x}+${y}) -> $f"
done < <(xrandr --listmonitors | awk 'NR>1 {print $4, $3}')

stop() {
    echo "stopping..."
    for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
    wait
    echo "saved in $OUT:"; ls -lh "$OUT"
    exit 0
}
trap stop INT TERM
echo "Press Enter to stop all recordings."
read -r _
stop

#!/usr/bin/env python3
"""
Launch progress shared with the study manager (Ben 24 Nov).

    from launch_status import phase, done
    phase("Rebuilding world F", notify=True)   # also a desktop notification
    done()

    python3 tools/launch_status.py "Starting Gazebo"   # from a shell script
    python3 tools/launch_status.py --done

Writes /tmp/uav_launch_status.json {"phase", "started", "updated", "done"}; the study
manager's "Next Launch" panel shows the phase while a launch is in progress.
"""
import json
import os
import subprocess
import sys
import time

PATH = "/tmp/uav_launch_status.json"


def _read():
    try:
        return json.load(open(PATH))
    except Exception:
        return {}


def phase(text, notify=False):
    st = _read()
    now = time.time()
    if st.get("done", True):
        st = {"started": now}
    st.update({"phase": text, "updated": now, "phase_started": now, "done": False})
    try:
        json.dump(st, open(PATH, "w"))
    except Exception:
        pass
    print(f"[launch] {text}", flush=True)
    if notify:
        try:
            subprocess.Popen(["notify-send", "-a", "UAV study", "UAV study launch", text],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        except FileNotFoundError:
            pass


def done(text="Launch finished"):
    st = _read()
    st.update({"phase": text, "updated": time.time(), "done": True})
    try:
        json.dump(st, open(PATH, "w"))
    except Exception:
        pass


def current(max_age_s=1800):
    st = _read()
    if not st or st.get("done") or time.time() - st.get("updated", 0) > max_age_s:
        return None
    return st


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--done":
        done(" ".join(sys.argv[2:]) or "Launch finished")
    elif len(sys.argv) > 1:
        phase(" ".join(a for a in sys.argv[1:] if a != "--notify"), notify="--notify" in sys.argv)

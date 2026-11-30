#!/usr/bin/env python3
"""
Rebuild a call set's Gazebo world only if it is missing or out of date (Ben 24 Nov).

    python3 tools/ensure_world.py BASELINE          # rebuild if needed (used by launch_stack.sh)
    python3 tools/ensure_world.py BASELINE --check  # report only

Out of date = any input is newer than worlds/egle_<SET>.sdf: the call set file,
calls/scenes.json, calls/world_features.json, or the world generator itself.
A rebuild runs tools/make_world.py <SET>, then tools/make_tasks.py (all sets, deterministic), exactly
as the scenario editor's "Build world" button does.
"""
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
try:
    import launch_status
except Exception:
    launch_status = None
REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))


def inputs(sid):
    return [os.path.join(REPO, "calls", "sets", f"{sid}.json"),
            os.path.join(REPO, "calls", "scenes.json"),
            os.path.join(REPO, "calls", "world_features.json"),
            os.path.join(REPO, "calls", "nofly", f"{sid}.json"),       # Ben 24 Nov: red zones
            os.path.join(REPO, "tools", "make_world.py"),
            os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control", "scenes.py")]


def world_path(sid):
    return os.path.join(REPO, "worlds", f"egle_{sid}.sdf")


def stale(sid):
    """Returns (needs_build, reason)."""
    wp = world_path(sid)
    if not os.path.exists(wp):
        return True, "world not built yet"
    t = os.path.getmtime(wp)
    newer = [os.path.basename(f) for f in inputs(sid) if os.path.exists(f) and os.path.getmtime(f) > t]
    return (True, "changed since the last build: " + ", ".join(newer)) if newer else (False, "up to date")


def _status(text, notify=False):
    if launch_status:
        launch_status.phase(text, notify=notify)
    else:
        print(text, flush=True)


def build(sid, why=""):
    t0 = time.time()
    _status(f"Rebuilding world {sid} ({why}) - usually 1-3 min", notify=True)
    for argv in (["python3", "-u", "tools/make_world.py", sid], ["python3", "-u", "tools/make_tasks.py"]):
        r = subprocess.run(argv, cwd=REPO)
        if r.returncode != 0:
            print(f"FAILED: {' '.join(argv)} (exit {r.returncode})", flush=True)
            _status(f"World {sid} build FAILED - see the Launcher window", notify=True)
            return False
    _status(f"World {sid} rebuilt in {time.time() - t0:.0f} s - continuing the launch", notify=True)
    return True


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    sid = sys.argv[1]
    if not os.path.exists(os.path.join(REPO, "calls", "sets", f"{sid}.json")):
        print(f"No call set file for {sid}: world left as it is.")
        return 0
    need, why = stale(sid)
    print(f"World {sid}: {why}", flush=True)
    if not need or "--check" in sys.argv:
        return 0
    return 0 if build(sid, why) else 1


if __name__ == "__main__":
    sys.exit(main())

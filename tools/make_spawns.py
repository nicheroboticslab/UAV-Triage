#!/usr/bin/env python3
"""
Calls arrive over time (Ben, 18 Nov): each set starts with N_START (3) of its 5 calls;
the rest are dispatched at random times 2-5 min after the flight starts. Which calls
and the times vary by set (seeded, reproducible). Settings: study.json "spawns".

    python3 tools/make_spawns.py            # writes spawn_s into calls/sets/<SET>.json
    python3 tools/make_spawns.py --check    # print only

Then regenerate the tasks (python3 tools/make_tasks.py) so no request names a call
before it is dispatched. TRAINING keeps all calls from the start.
"""
import json
import os
import random
import sys

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
SETS = ["BASELINE", "A", "B", "C", "D", "E"]
N_START = 3                        # Ben 18 Nov: fixed number at the start in every set (matched sets)
SPAWN_WINDOW_S = (120.0, 300.0)    # the rest arrive at random times 2-5 min in
sys.path.insert(0, os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control"))
try:                               # central study.json, section "spawns"
    import study_config
    _s = study_config.section("spawns")
    N_START = int(_s.get("n_start", N_START))
    SPAWN_WINDOW_S = tuple(float(v) for v in _s.get("window_s", SPAWN_WINDOW_S))
except Exception:
    pass


def main():
    for s in SETS:
        p = os.path.join(REPO, "calls", "sets", f"{s}.json")
        cs = json.load(open(p))
        ids = [c["call_id"] for c in cs["calls"]]
        rnd = random.Random("egle-spawn-" + s)
        n_start = N_START
        late = rnd.sample(ids, len(ids) - n_start)
        times = dict(zip(late, sorted(round(rnd.uniform(*SPAWN_WINDOW_S)) for _ in late)))
        for c in cs["calls"]:
            c["spawn_s"] = times.get(c["call_id"], 0.0)
        cs["spawn_note"] = (f"Ben 18 Nov: {n_start} calls at the start; " +
                            ", ".join(f"{c} at {t:.0f} s" for c, t in times.items()) + " (tools/make_spawns.py).")
        print(f"{s:9s} start: {', '.join(i for i in ids if i not in times)}   late: "
              + ", ".join(f"{c}@{t:.0f}s" for c, t in times.items()))
        if "--check" not in sys.argv:
            json.dump(cs, open(p, "w"), indent=1)


if __name__ == "__main__":
    main()

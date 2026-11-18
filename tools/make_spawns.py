#!/usr/bin/env python3
"""
Calls arrive over time (Ben, 9 and 18 Nov).

Each set: N_START (3) of its 5 calls are already open when the block starts; they
came in RECEIVED_BEFORE_S (2-10 min) before the start. The other calls are
dispatched at random times inside SPAWN_WINDOW_S (2-5 min after the start).
Labels are chronological (Ben 18 Nov): C1, C2, C3 = the calls already open, oldest
first; C4, C5 = the late calls in the order they arrive. The dispatcher's urgency
rank stays in 'priority' and no longer matches the label.

    python3 tools/make_spawns.py            # rewrites calls/sets/<SET>.json (+ key_overrides ids)
    python3 tools/make_spawns.py --check    # print only

Writes per call: call_id (relabelled), spawn_s (0 for open calls), received_s
(negative = before the start). Which calls arrive late and the times are drawn
from the dispatcher priorities with a per-set seed, so re-running gives the same
result. Then: regenerate the worlds (python3 tools/make_world.py <SET>; scene pins
carry the labels) and the tasks (python3 tools/make_tasks.py).
Settings: study.json "spawns" (n_start, window_s, received_before_s).
"""
import json
import os
import random
import sys

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
SETS = ["BASELINE", "A", "B", "C", "D", "E"]
N_START = 3
SPAWN_WINDOW_S = (120.0, 300.0)
RECEIVED_BEFORE_S = (120.0, 600.0)
sys.path.insert(0, os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control"))
try:
    import study_config
    _s = study_config.section("spawns")
    N_START = int(_s.get("n_start", N_START))
    SPAWN_WINDOW_S = tuple(float(v) for v in _s.get("window_s", SPAWN_WINDOW_S))
    RECEIVED_BEFORE_S = tuple(float(v) for v in _s.get("received_before_s", RECEIVED_BEFORE_S))
except Exception:
    pass


def main():
    kpath = os.path.join(REPO, "calls", "key_overrides.json")
    keys = json.load(open(kpath)) if os.path.exists(kpath) else {}
    for s in SETS:
        p = os.path.join(REPO, "calls", "sets", f"{s}.json")
        cs = json.load(open(p))
        calls = sorted(cs["calls"], key=lambda c: c["priority"])
        rnd = random.Random("egle-spawn-" + s)
        prios = [c["priority"] for c in calls]
        late = set(rnd.sample(prios, len(prios) - N_START))
        start = [c for c in calls if c["priority"] not in late]
        latec = [c for c in calls if c["priority"] in late]
        before = sorted((rnd.uniform(*RECEIVED_BEFORE_S) for _ in start), reverse=True)  # oldest first
        rnd.shuffle(start)                                   # which open call is oldest: random
        arrive = sorted(round(rnd.uniform(*SPAWN_WINDOW_S)) for _ in latec)
        rnd.shuffle(latec)
        ordered = []
        for c, b in zip(start, before):
            c["spawn_s"], c["received_s"] = 0.0, -round(b)
            ordered.append(c)
        for c, t in zip(latec, arrive):
            c["spawn_s"], c["received_s"] = float(t), float(t)
            ordered.append(c)
        old_ids = {}
        for i, c in enumerate(ordered):
            new = f"C{i + 1}"
            old_ids[c["call_id"]] = new
            c["call_id"] = new
        cs["calls"] = ordered
        cs["spawn_note"] = (f"Ben 18 Nov: labels chronological. Open at start: " +
                            ", ".join(f"{c['call_id']} (received {-c['received_s'] / 60:.0f} min before, "
                                      f"dispatch priority {c['priority']})" for c in ordered[:len(start)]) +
                            "; late: " + ", ".join(f"{c['call_id']} at {c['spawn_s']:.0f} s (priority {c['priority']})"
                                                   for c in ordered[len(start):]) + " (tools/make_spawns.py).")
        if s in keys and isinstance(keys[s], dict):           # answer-key corrections follow the relabel
            keys[s] = {old_ids.get(k, k): v for k, v in keys[s].items()}
        print(f"{s:9s} " + "  ".join(f"{c['call_id']}=prio{c['priority']}"
                                     + (f"@{int(c['spawn_s'])}s" if c['spawn_s'] else f" {int(c['received_s'])}s")
                                     for c in ordered))
        if "--check" not in sys.argv:
            json.dump(cs, open(p, "w"), indent=1)
    if "--check" not in sys.argv and keys:
        json.dump(keys, open(kpath, "w"), indent=1)


if __name__ == "__main__":
    main()

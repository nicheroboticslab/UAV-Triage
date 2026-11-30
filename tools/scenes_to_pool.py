#!/usr/bin/env python3
"""
One-off (Ben 24 Nov): one scene per call location (the call pool).

    python3 tools/scenes_to_pool.py

Before: calls/scenes.json was a library (SC01..), and each scenario call chose a scene,
direction and distance. After: calls/scenes.json holds one scene per pool location (id =
location id), with its placement and a default 911 text; every scenario call uses its
location's scene. Where a location had different scenes in different scenarios, the study
scenarios win in this order: BASELINE, A, B, C, D, E, TRAINING, then the test sets (the
conflicts are listed). Locations no scenario uses get an empty scene (nobody, no water).
Backups in logs/scenario_backups/.
"""
import glob
import json
import os
import shutil
import sys
from datetime import datetime

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
sys.path.insert(0, os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control"))
import scenes as SC  # noqa: E402

SETS = os.path.join(REPO, "calls", "sets")
LIB = os.path.join(REPO, "calls", "scenes.json")
POOL = os.path.join(REPO, "calls", "pool.json")
BACK = os.path.join(REPO, "logs", "scenario_backups")
ORDER = ["BASELINE", "A", "B", "C", "D", "E", "TRAINING"]


def main():
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs(BACK, exist_ok=True)
    pool = json.load(open(POOL))["locations"]
    old = json.load(open(LIB)).get("scenes", [])
    lib = {s["id"]: s for s in old}
    if old and all(s["id"] in {l["id"] for l in pool} for s in old):
        print("calls/scenes.json is already one scene per location - nothing to do")
        return
    paths = sorted(glob.glob(os.path.join(SETS, "*.json")))
    rank = {s: i for i, s in enumerate(ORDER)}
    paths.sort(key=lambda p: (rank.get(os.path.basename(p)[:-5], 99), p))
    chosen, conflicts = {}, []
    for p in paths:
        sid = os.path.basename(p)[:-5]
        for c in json.load(open(p)).get("calls", []):
            loc = c.get("location")
            src = lib.get(c.get("scene")) or c.get("scene_spec")
            if not loc or not src:
                continue
            cand = (src.get("id"), c.get("direction") or "", float(c.get("distance_m") or 0))
            if loc not in chosen:
                chosen[loc] = (cand, src, c.get("details", ""), f"{sid} {c.get('call_id')}")
            elif chosen[loc][0] != cand:
                conflicts.append(f"{loc}: {sid} {c.get('call_id')} used {cand[0]} {cand[1] or 'pin'} {cand[2]:.0f} m; "
                                 f"kept {chosen[loc][3]} ({chosen[loc][0][0]})")
    scenes = []
    for l in pool:
        if l["id"] in chosen:
            (sc_id, d, r), src, text, frm = chosen[l["id"]]
            s = SC.clean(dict(src))
            s.update({"direction": d, "distance_m": r, "text": text,
                      "notes": (s.get("notes", "") + f"; pool scene from {frm} ({sc_id})").strip("; ")})
        else:
            s = SC.clean({"setting": "ground", "depth": "none"})
            s["notes"] = "not used by any scenario yet"
        s["id"], s["name"] = l["id"], l.get("label", l["id"])
        scenes.append(SC.clean(s))
    shutil.copy2(LIB, os.path.join(BACK, f"scenes_library_{stamp}.json"))
    json.dump({"_help": "Scenes = the call pool: one scene per call location (calls/pool.json pins). "
                        "Edit on the scenario editor's Scenes page; scenarios (calls/sets) pick scenes.",
               "scenes": scenes}, open(LIB, "w"), indent=1)
    by = {s["id"]: s for s in scenes}
    for p in paths:
        d = json.load(open(p))
        shutil.copy2(p, os.path.join(BACK, f"{os.path.basename(p)[:-5]}_{stamp}_prepool.json"))
        for c in d.get("calls", []):
            s = by.get(c.get("location"))
            if s:
                c.update({"scene": s["id"], "scenario_code": s["id"], "call_type": s["setting"],
                          "direction": s["direction"], "distance_m": s["distance_m"], "scene_spec": dict(s)})
        json.dump(d, open(p, "w"), indent=1)
    print(f"{len(scenes)} scenes (one per location), {len(chosen)} taken from scenarios")
    for x in conflicts:
        print("CONFLICT", x)


if __name__ == "__main__":
    main()

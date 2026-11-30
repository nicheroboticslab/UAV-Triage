#!/usr/bin/env python3
"""
One-off conversion (Ben 24 Nov): old scenario codes (S1a..S6c) -> standard scenes.

    python3 tools/convert_scenes.py          # writes calls/scenes.json and rewrites calls/sets/*.json

Best-effort mapping; check and adjust every scene in the scenario editor afterwards.
  setting   S1*/S5* car (S1e no vehicle -> ground, nobody), S2b roof, S4* bridge, else ground
  people    unresponsive -> 1 immobile + rest mobile; immobile_responsive -> half limited
            (at least 1) + rest mobile; mobile -> all mobile. Car: all are occupants.
  depth     ankle/waist/neck -> low/medium/high; roof -> low (water around the building, below
            the door top); bridge S4a/S4c -> low (under the deck), S4b (awash) -> medium
  position  the recorded scene offset (calls/scene_offsets.json) as the nearest of 8 compass
            directions + whole metres (S1d adds its 35 m east shift)
Originals are kept in logs/scenario_backups/ (one copy per file, timestamped).
"""
import glob
import json
import math
import os
import shutil
import sys
from datetime import datetime

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
sys.path.insert(0, os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control"))
import scenes as S  # noqa: E402

SETS = os.path.join(REPO, "calls", "sets")
LIB = os.path.join(REPO, "calls", "scenes.json")
OFFS = os.path.join(REPO, "calls", "scene_offsets.json")
KEYS = os.path.join(REPO, "calls", "key_overrides.json")
BACK = os.path.join(REPO, "logs", "scenario_backups")
DEPTH = {"none": "none", "ankle": "low", "waist": "medium", "neck": "high", None: "none"}
DIRS = ["E", "NE", "N", "NW", "W", "SW", "S", "SE"]


def rj(p, d=None):
    try:
        return json.load(open(p))
    except FileNotFoundError:
        return d


def setting_of(code):
    if not code:
        return None
    if code == "S1e":
        return "ground"
    if code[:2] in ("S1", "S5"):
        return "car"
    if code == "S2b":
        return "roof"
    if code[:2] == "S4":
        return "bridge"
    return "ground"


def compass(de, dn):
    r = math.hypot(de, dn)
    if r < 1.0:
        return "", 0
    a = math.degrees(math.atan2(dn, de)) % 360
    return DIRS[int((a + 22.5) // 45) % 8], int(round(r))


def convert():
    offs = rj(OFFS, {}) or {}
    keys = rj(KEYS, {}) or {}
    lib, specs = [], {}
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs(BACK, exist_ok=True)
    report = []
    for p in sorted(glob.glob(os.path.join(SETS, "*.json"))):
        sid = os.path.basename(p)[:-5]
        d = rj(p, {})
        calls = d.get("calls", [])
        if not any(c.get("scenario_code") for c in calls) or all(c.get("scene") for c in calls):
            report.append(f"{sid}: skipped (no old scenario codes)")
            continue
        shutil.copy2(p, os.path.join(BACK, f"{sid}_{stamp}_preconvert.json"))
        ov = keys.get(sid) or {}
        for c in calls:
            code = c.get("scenario_code")
            setting = setting_of(code)
            if setting is None:
                continue
            t = dict(c.get("truth") or {})
            worst = (c.get("condition") or {}).get("worst", "none")
            fix = ov.get(c["call_id"]) or {}
            worst = fix.get("worst", worst)
            n = int(t.get("people") or 0)
            if code in ("S1c", "S1e", "S2e", "S3c", "S4c", "S5c", "S6c"):
                n = 0
            sp = S.blank()
            sp.update({"setting": setting, "mobile": 0, "limited": 0, "immobile": 0, "occupants": 0})
            if setting == "car":
                sp["occupants"] = n
                sp["cars"] = 6 if code[:2] == "S5" else 1
            elif worst == "unresponsive" and n:
                sp["immobile"], sp["mobile"] = 1, n - 1
            elif worst == "immobile_responsive" and n:
                k = max(1, n // 2)
                sp["limited"], sp["mobile"] = k, n - k
            else:
                sp["mobile"] = n
            dep = DEPTH.get(t.get("depth"), "none")
            if setting == "roof":
                dep = "low" if dep != "none" else "none"
            elif setting == "bridge":
                dep = "medium" if code == "S4b" else "low"
            sp["depth"] = dep
            sp["motion"] = "flowing" if t.get("water") == "flowing" else "standing"
            sp["priority"] = fix.get("priority", t.get("priority") or "P3")
            sp = S.clean(sp)
            sig = json.dumps({k: v for k, v in sp.items() if k not in ("id", "name", "notes")}, sort_keys=True)
            if sig not in specs:
                sp["id"] = f"SC{len(lib) + 1:02d}"
                n_p = S.people(sp)
                who = (f"{sp['occupants']} in {sp['cars']} car(s)" if setting == "car" else
                       ", ".join(f"{sp[k]} {k}" for k in ("mobile", "limited", "immobile") if sp[k]) or "nobody")
                sp["name"] = f"{setting}: {who if n_p else 'nobody'}, {sp['depth']}" + \
                             (f" {sp['motion']}" if sp["depth"] != "none" else "")
                sp["notes"] = f"converted from {sid} {c['call_id']} ({code}) {datetime.now():%Y-%m-%d}"
                lib.append(sp)
                specs[sig] = sp
            sp = specs[sig]
            o = offs.get(f"{c['location']}/{code}") or {}
            de, dn = float(o.get("east_m", 0.0)), float(o.get("north_m", 0.0))
            if code == "S1d":
                de += 35.0
            dr, dist = compass(de, dn)
            for k in ("truth", "condition", "urgency"):
                c.pop(k, None)
            c.update({"scene": sp["id"], "scenario_code": sp["id"], "call_type": setting,
                      "direction": dr, "distance_m": dist, "scene_spec": dict(sp)})
            report.append(f"{sid} {c['call_id']} {c['location']} {code} -> {sp['id']} {dr or 'at pin'} {dist} m")
        d["edited"] = f"convert_scenes {datetime.now():%Y-%m-%d %H:%M}"
        json.dump(d, open(p, "w"), indent=1)
    if os.path.exists(LIB):
        shutil.copy2(LIB, os.path.join(BACK, f"scenes_{stamp}.json"))
    json.dump({"_help": "Standard call scenes (Ben 24 Nov); see ros_ws/src/uav_control/uav_control/scenes.py. "
                        "Edit in the scenario editor (Scenes).", "scenes": lib}, open(LIB, "w"), indent=1)
    print("\n".join(report))
    print(f"{len(lib)} scenes written to calls/scenes.json")


if __name__ == "__main__":
    convert()

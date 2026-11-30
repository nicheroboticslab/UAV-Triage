#!/usr/bin/env python3
"""
Scenario editor (Ben 23 Nov): build every call scene by hand, one call set at a time.

    python3 tools/scenario_editor.py          # http://127.0.0.1:8771/
    bash tools/start_scenario_editor.sh       # server + browser window

Separate from the study manager. Scenes and scenarios (Ben 24 Nov): one fixed map; a scene is
one call (pin + what is there), a scenario (call set) picks scenes and sets their order,
arrival times and 911 text. Earlier wording:
  Scenes    - calls/scenes.json, edited on the Scenes page: setting (roof, bridge,
              ground, car), people per condition (mobile / limited / immobile;
              car: occupants and number of cars), water depth none/low/medium/high,
              standing/flowing, priority. The answer key follows from the scene
              (ros_ws/.../scenes.py). Saving the library refreshes the scene copy in
              every call set that uses it.
  Call sets - calls/sets/<SET>.json: per call a scene, its location (pool pin),
              compass direction + distance of the scene from the pin, the 911
              text, dispatcher rank, open at the start or arriving at a time.
Labels C1..Cn are re-assigned chronologically on save (as tools/make_spawns.py
does). Set-level answer-key overrides in calls/key_overrides.json for a saved
set are removed (the editor is then the source); by_scenario overrides are shown.
Every save keeps a backup in logs/scenario_backups/.

"Build world" runs tools/make_world.py <SET> then tools/make_tasks.py.
Binds to 127.0.0.1 only. Python standard library only.
"""
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
SETS = os.path.join(REPO, "calls", "sets")
POOL = os.path.join(REPO, "calls", "pool.json")
KEYS = os.path.join(REPO, "calls", "key_overrides.json")
OFFS = os.path.join(REPO, "calls", "scene_offsets.json")
SCEN = os.path.join(REPO, "scenario.json")
LOGS = os.path.join(REPO, "logs")
BACK = os.path.join(LOGS, "scenario_backups")
PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scenario_editor.html")
PORT = int(sys.argv[sys.argv.index("--port") + 1]) if "--port" in sys.argv else 8771

# Scene templates in tools/make_world.py. people: "n" = uses the people count, 0 = always empty.
TEMPLATES = {
    "S1a": ("Vehicle", "People inside the car", "n"),
    "S1b": ("Vehicle", "People on the car roof", "n"),
    "S1c": ("Vehicle", "Car found, empty", 0),
    "S1d": ("Vehicle", "Car ~35 m east of the reported spot, people inside", "n"),
    "S1e": ("Vehicle", "No vehicle (false alarm)", 0),
    "S2a": ("Building", "People at the entrance, standing in the water", "n"),
    "S2b": ("Building", "People on the roof (roof at 8 m)", "n"),
    "S2c": ("Building", "People outside the building, in the water", "n"),
    "S2d": ("Building", "People at the entrance, one lying still", "n"),
    "S2e": ("Building", "Nobody found", 0),
    "S3a": ("River", "People at the water's edge (on the bank)", "n"),
    "S3b": ("River", "Person in the water holding an object", "n"),
    "S3c": ("River", "Nobody (false alarm)", 0),
    "S4a": ("Bridge", "People on the bridge, deck above the water", "n"),
    "S4b": ("Bridge", "Bridge awash, people at the railing", "n"),
    "S4c": ("Bridge", "Bridge clear", 0),
    "S5a": ("Parking lot", "One occupied car among empty ones", "n"),
    "S5b": ("Parking lot", "Several occupied cars, occupants beside them", "n"),
    "S5c": ("Parking lot", "All cars empty", 0),
    "S6a": ("Open area", "People standing", "n"),
    "S6b": ("Open area", "People, some injured", "n"),
    "S6c": ("Open area", "Nobody (false alarm)", 0),
}
DEPTHS = ["none", "ankle", "waist", "neck"]                       # make_world WATER_LEVEL_M
DEPTH_ANSWER = {"none": "None", "ankle": "Below knee", "waist": "Knee to waist", "neck": "Chest or deeper"}
WORST = ["none", "mobile", "immobile_responsive", "unresponsive"]
PRIO = ["P1", "P2", "P3", "P4"]

_jobs = {}
_lock = threading.Lock()
sys.path.insert(0, os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control"))
import scenes as SC  # noqa: E402
LIB = os.path.join(REPO, "calls", "scenes.json")
try:
    import study_config
except Exception:
    study_config = None
TIMING = {"tasks": ["start_s", "spacing_s", "expire_s"], "spawns": ["n_start", "window_s", "received_before_s"]}


def timing_get():
    cfg = study_config.load() if study_config else {}
    return {k: {f: (cfg.get(k) or {}).get(f) for f in fs} for k, fs in TIMING.items()}


def timing_set(body):
    """Ben 24 Nov: secondary-task and call-arrival timing live in the scenario editor
    (study.json sections tasks / spawns), not in the study manager's settings."""
    if not study_config:
        return {"ok": False, "out": "study_config not found"}
    cfg = study_config.load()
    for k, fs in TIMING.items():
        for f in fs:
            v = (body.get(k) or {}).get(f)
            old = (cfg.get(k) or {}).get(f)
            if v is None:
                continue
            if isinstance(old, list):
                if not (isinstance(v, list) and len(v) == len(old) and all(isinstance(x, (int, float)) for x in v)):
                    return {"ok": False, "out": f"{k}.{f}: two numbers"}
            elif not isinstance(v, (int, float)):
                return {"ok": False, "out": f"{k}.{f}: a number"}
            cfg.setdefault(k, {})[f] = v
    backup(study_config.PATH)
    study_config.save(cfg)
    return {"ok": True, "out": "Saved. Secondary tasks: press Build world for each set (it re-runs make_tasks.py). "
                               "Call arrivals are set per call in each set; spawns settings only feed make_spawns.py."}


def rj(p, d=None):
    try:
        with open(p) as f:
            return json.load(f)
    except Exception:
        return d


def wj(p, obj, indent=1):
    tmp = p + ".tmp"
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=indent)
        f.write("\n")
    os.replace(tmp, p)


def backup(p):
    if os.path.exists(p):
        os.makedirs(BACK, exist_ok=True)
        shutil.copy2(p, os.path.join(BACK, f"{datetime.now():%Y%m%d_%H%M%S}_{os.path.basename(p)}"))


def category(depth, motion):
    """make_world water category from depth level + motion."""
    if depth == "none":
        return "none"
    if motion == "Flowing":
        return "flowing"
    return "standing_shallow" if depth == "ankle" else "standing_deep"


def suggested_priority(c):
    """Priority is set by hand on the scene (Ben 24 Nov)."""
    sp = SC.spec_for(c)
    return sp["priority"] if sp else ""


def check(c, lib=None):
    """Warnings that make a call unanswerable or inconsistent."""
    w = []
    lib = SC.load_library() if lib is None else lib
    sp = lib.get(c.get("location"))
    if not sp:
        w.append(f"location {c.get('location')} has no scene in the pool")
    else:
        w += SC.warnings(sp)
    if not str(c.get("details", "")).strip():
        w.append("no 911 text")
    return w


def list_sets():
    out = []
    lib = SC.load_library()
    for p in sorted(glob.glob(os.path.join(SETS, "*.json"))):
        d = rj(p, {}) or {}
        calls = d.get("calls", [])
        out.append({"id": os.path.basename(p)[:-5], "n": len(calls),
                    "warnings": sum(len(check(c, lib)) for c in calls)})
    return out


def get_set(sid):
    p = os.path.join(SETS, f"{sid}.json")
    d = rj(p)
    if d is None:
        raise ValueError(f"no set {sid}")
    lib = SC.load_library()
    for c in d.get("calls", []):
        c["_warnings"] = check(c, lib)
    return d


def relabel(calls):
    """C1..Cn chronological: open calls (spawn 0) oldest received first, then late calls by arrival."""
    def k(c):
        s = float(c.get("spawn_s") or 0.0)
        return (0, float(c.get("received_s") or 0.0)) if s <= 0 else (1, s)
    calls.sort(key=k)
    for i, c in enumerate(calls):
        c["call_id"] = f"C{i + 1}"
    return calls


def clean_call(c, lib=None):
    lib = SC.load_library() if lib is None else lib
    for k in ("truth", "condition", "urgency"):
        c.pop(k, None)
    sp = lib.get(c.get("location"))           # Ben 24 Nov: the scene belongs to the location
    if sp:
        c.update({"scene": sp["id"], "scene_spec": dict(sp), "scenario_code": sp["id"], "call_type": sp["setting"],
                  "direction": sp["direction"], "distance_m": sp["distance_m"]})
    c["priority"] = int(c.get("priority") or 1)
    c["spawn_s"] = float(c.get("spawn_s") or 0.0)
    if c["spawn_s"] > 0:
        c["received_s"] = c["spawn_s"]
    else:
        c["received_s"] = -abs(float(c.get("received_s") or 0.0))
    for k in [k for k in c if k.startswith("_")]:
        c.pop(k)
    return c


def save_set(body):
    sid = body["set_id"]
    if not re.fullmatch(r"[A-Za-z0-9_]+", sid):
        return {"ok": False, "out": "set id: letters, digits, _ only"}
    p = os.path.join(SETS, f"{sid}.json")
    old = rj(p, {}) or {}
    d = dict(old)
    d["set_id"] = sid
    d.setdefault("_help", f"Study set {sid}. Edited with tools/scenario_editor.py.")
    lib = SC.load_library()
    calls = [clean_call(dict(c), lib) for c in body.get("calls", [])]
    for c in calls:
        c["_old_id"] = c.get("call_id")
    d["calls"] = relabel(calls)
    relab = [f"{c['_old_id']}->{c['call_id']}" for c in d["calls"] if c["_old_id"] and c["_old_id"] != c["call_id"]]
    for c in d["calls"]:
        c.pop("_old_id", None)
    d["route_order"] = [c["location"] for c in d["calls"]]
    d.setdefault("hazards", [])
    d.setdefault("prompts", [])
    env = body.get("environment")                       # Ben 24 Nov: weather / time of this set
    if isinstance(env, dict):
        d["environment"] = {k: env[k] for k in ("time_of_day", "brightness", "spotlight", "rain", "wind_ms",
                                                "wind_from_deg") if k in env}
    elif env is None and "environment" in body:
        d.pop("environment", None)
    d["edited"] = f"scenario_editor {datetime.now():%Y-%m-%d %H:%M}"
    backup(p)
    wj(p, d)
    keys = rj(KEYS, {}) or {}
    note = ""
    if sid in keys:
        backup(KEYS)
        keys.pop(sid)
        wj(KEYS, keys)
        note = f" Removed the {sid} answer-key overrides from key_overrides.json (the editor is now the source)."
    return {"ok": True, "out": f"Saved {sid} ({len(calls)} calls)." + note +
            (" Relabelled: " + ", ".join(relab) + "." if relab else "") +
            " Build the world before flying this set."}


def new_set(body):
    sid = str(body.get("set_id", "")).strip()
    src = body.get("copy_from")
    if not re.fullmatch(r"[A-Za-z0-9_]+", sid) or os.path.exists(os.path.join(SETS, f"{sid}.json")):
        return {"ok": False, "out": "new set id must be new and use letters, digits, _"}
    d = rj(os.path.join(SETS, f"{src}.json"), None) if src else None
    d = json.loads(json.dumps(d)) if d else {"calls": [], "hazards": [], "prompts": []}
    d["set_id"] = sid
    d["_help"] = f"Study set {sid}" + (f" (copied from {src})" if src else "") + ". Edited with tools/scenario_editor.py."
    wj(os.path.join(SETS, f"{sid}.json"), d)
    return {"ok": True, "out": f"Created set {sid}."}


def add_location(body):
    pool = rj(POOL, {}) or {}
    locs = pool.setdefault("locations", [])
    try:
        lat, lon = float(body["lat"]), float(body["lon"])
    except Exception:
        return {"ok": False, "out": "lat / lon must be numbers"}
    n = max([int(l["id"][1:]) for l in locs if re.fullmatch(r"L\d+", l["id"])] + [0]) + 1
    lid = f"L{n:02d}"
    label = str(body.get("label") or lid)
    locs.append({"id": lid, "landmark": label, "label": label, "call_type": None, "lat": lat, "lon": lon,
                 "alt_m": 10, "source": "scenario_editor"})
    backup(POOL)
    wj(POOL, pool, indent=2)
    return {"ok": True, "out": f"Added {lid} ({label}).", "id": lid}


def summary():
    rows = []
    lib = SC.load_library()
    for s_ in list_sets():
        d = rj(os.path.join(SETS, f"{s_['id']}.json"), {}) or {}
        cnt = {"depth": {}, "motion": {}, "worst": {}, "priority": {}, "type": {}}
        for c in d.get("calls", []):
            sp = SC.spec_for(c, lib)
            if not sp:
                continue
            key = SC.answer_key(sp)
            for k, v in (("depth", sp["depth"]), ("motion", sp["motion"] if sp["depth"] != "none" else "-"),
                         ("worst", key.get("worst", "-")), ("priority", sp["priority"]), ("type", key["scene_type"])):
                cnt[k][v] = cnt[k].get(v, 0) + 1
        rows.append({"id": s_["id"], "n": s_["n"], "warnings": s_["warnings"], **cnt})
    return rows


# ---------------------------------------------------------------- scene library (Ben 24 Nov)
def _en(lat, lon, home):
    import math
    return ((lon - home["lon"]) * 111320.0 * math.cos(math.radians(home["lat"])), (lat - home["lat"]) * 111320.0)


def scenes_get():
    import math
    lib = SC.load_library()
    pool = {l["id"]: l for l in (rj(POOL, {}) or {}).get("locations", [])}
    home = (rj(SCEN, {}) or {}).get("home") or {"lat": 42.32, "lon": -83.23}
    use = {}
    for p in sorted(glob.glob(os.path.join(SETS, "*.json"))):
        for c in (rj(p, {}) or {}).get("calls", []):
            use.setdefault(c.get("location"), []).append(f"{os.path.basename(p)[:-5]} {c.get('call_id')}")
    pos = {}
    for sid, s_ in lib.items():
        l = pool.get(sid)
        if l and l.get("lat") is not None:
            e, n = _en(l["lat"], l["lon"], home)
            pos[sid] = SC.scene_en(s_, e, n)
    out = []
    for sid, s_ in lib.items():
        w = SC.warnings(s_)
        if sid not in pool:
            w.append("no pin in calls/pool.json")
        for o, q in pos.items():
            if o != sid and sid in pos and lib[o]["setting"] and \
                    math.dist(pos[sid], q) < SC.footprint(s_) + SC.footprint(lib[o]):
                w.append(f"overlaps scene {o} ({math.dist(pos[sid], q):.0f} m apart)")
        l = pool.get(sid) or {}
        out.append(dict(s_, _warnings=w, _key=SC.answer_key(s_), _used=use.get(sid, []), _lat=l.get("lat"),
                        _lon=l.get("lon"), _label=l.get("label", ""), _r=SC.footprint(s_)))
    return {"scenes": out}


def scenes_set(body):
    sc = [SC.clean(s_) for s_ in body.get("scenes", [])]
    pool = rj(POOL, {}) or {}
    locs = {l["id"]: l for l in pool.get("locations", [])}
    bad = [s_["id"] for s_ in sc if s_["id"] not in locs]
    if bad:
        return {"ok": False, "out": "scenes without a pool location: " + ", ".join(bad)}
    lib = {s_["id"]: s_ for s_ in sc}
    backup(LIB)
    wj(LIB, {"_help": "Scenes = the call pool: one scene per call location (calls/pool.json pins). "
                      "Edit on the scenario editor's Scenes page; scenarios (calls/sets) pick scenes.", "scenes": sc})
    ch_pool = False
    for s_ in sc:                                  # the scene name is the pool label
        l = locs[s_["id"]]
        if s_["name"] and l.get("label") != s_["name"]:
            l["label"] = l["landmark"] = s_["name"]
            ch_pool = True
    if ch_pool:
        backup(POOL)
        wj(POOL, pool, indent=2)
    refreshed = []                       # keep the scene copy in every scenario current
    for p in sorted(glob.glob(os.path.join(SETS, "*.json"))):
        d = rj(p, {}) or {}
        ch = False
        for c in d.get("calls", []):
            sp = lib.get(c.get("location"))
            if sp and (c.get("scene_spec") != sp or c.get("direction") != sp["direction"]
                       or c.get("distance_m") != sp["distance_m"]):
                c.update({"scene": sp["id"], "scene_spec": dict(sp), "scenario_code": sp["id"], "call_type": sp["setting"],
                          "direction": sp["direction"], "distance_m": sp["distance_m"]})
                ch = True
        if ch:
            backup(p)
            wj(p, d)
            refreshed.append(os.path.basename(p)[:-5])
    return {"ok": True, "out": f"Saved {len(sc)} scenes." +
            (f" Updated {', '.join(refreshed)}; rebuild the worlds (Build all worlds)." if refreshed else "")}


def pin_set(body):
    """Move a scene's pin (all scenarios use it) or, with no id, create a new scene + pin."""
    try:
        lat, lon = round(float(body["lat"]), 7), round(float(body["lon"]), 7)
    except Exception:
        return {"ok": False, "out": "lat / lon"}
    pool = rj(POOL, {}) or {}
    locs = pool.setdefault("locations", [])
    backup(POOL)
    lid = body.get("id")
    if lid and any(l["id"] == lid for l in locs):
        for l in locs:
            if l["id"] == lid:
                l["lat"], l["lon"], l["source"] = lat, lon, "scenario_editor (pin moved)"
        wj(POOL, pool, indent=2)
        return {"ok": True, "id": lid, "out": f"Moved the pin of {lid} (every scenario using it). Build all worlds."}
    n = max([int(l["id"][1:]) for l in locs if re.fullmatch(r"L\d+", l["id"])] + [0]) + 1
    lid = f"L{n:02d}"
    label = str(body.get("label") or lid)
    locs.append({"id": lid, "landmark": label, "label": label, "call_type": None, "lat": lat, "lon": lon,
                 "alt_m": 10, "source": "scenario_editor"})
    wj(POOL, pool, indent=2)
    d = rj(LIB, {}) or {}
    s_ = SC.clean({"id": lid, "name": label, "setting": "ground", "depth": "none"})
    d.setdefault("scenes", []).append(s_)
    backup(LIB)
    wj(LIB, d)
    return {"ok": True, "id": lid, "out": f"New scene {lid} ({label}). Fill it in and Save scenes."}


# ---------------------------------------------------------------- study design (Ben 24 Nov)
SEQ = os.path.join(REPO, "calls", "sequences.json")


def _fmt(v):
    return str(int(v)) if float(v).is_integer() else str(v)


def williams(n):
    """Williams design: rows = sequences, values = condition index per block position.
    n even -> n rows; n odd -> 2n rows (each row and its mirror). Balanced for first-order carry-over."""
    first, lo, hi = [0], 1, n - 1
    while len(first) < n:
        first.append(lo); lo += 1
        if len(first) < n:
            first.append(hi); hi -= 1
    rows = [[(c + i) % n for c in first] for i in range(n)]
    if n % 2:
        rows += [list(reversed(r)) for r in rows]
    return rows


def set_square(W):
    """Call-set order per sequence: the Williams square's rows in another order, chosen so that
    condition x call-set pairings are spread as evenly as possible (deterministic search).
    Each set then appears once per sequence and equally often in each block position."""
    import itertools
    import random
    from collections import Counter
    m = len(W)

    def score(perm):
        c = Counter((W[i][j], W[perm[i]][j]) for i in range(m) for j in range(len(W[0])))
        return (max(c.values()), -len(c))
    if m <= 8:
        cands = itertools.permutations(range(m))
    else:
        rnd = random.Random(24)
        cands = (rnd.sample(range(m), m) for _ in range(20000))
    best = min(cands, key=score)
    return [W[best[i]] for i in range(m)]


def design_get():
    d = rj(SEQ, {}) or {}
    spec = d.get("design")
    if not spec:                                   # derive from the current file
        rows = (d.get("sequences") or {}).get("1", [])
        taus = sorted({r["tau_s"] for q in (d.get("sequences") or {}).values() for r in q if r.get("tau_s") is not None})
        study = [r for r in rows if r.get("condition") not in ("baseline", "training")]
        spec = {"tau_levels_s": taus, "control": any(r.get("condition") == "control" for r in rows),
                "baseline_first": any(r.get("condition") in ("baseline", "training") for r in rows),
                "baseline_set": (d.get("training") or {}).get("call_set", "BASELINE"),
                "sets": [r["call_set"] for r in study], "id_prefix": "P", "id_start": 101, "id_count": 25}
    return {"spec": spec, "current": {"sequences": d.get("sequences", {}), "assignment": d.get("participant_assignment", {})},
            "sets_available": [os.path.basename(p)[:-5] for p in sorted(glob.glob(os.path.join(SETS, "*.json")))]}


def design_make(spec):
    taus = [float(t) for t in spec.get("tau_levels_s", [])]
    if not taus or len(set(taus)) != len(taus) or min(taus) <= 0:
        raise ValueError("tau levels: distinct positive numbers")
    conds = [("tau_" + _fmt(t), t) for t in sorted(taus)] + ([("control", None)] if spec.get("control") else [])
    n = len(conds)
    sets = [str(x).strip() for x in spec.get("sets", []) if str(x).strip()]
    have = {os.path.basename(p)[:-5] for p in glob.glob(os.path.join(SETS, "*.json"))}
    if len(sets) != n:
        raise ValueError(f"{n} study conditions need {n} call sets (one per study block); {len(sets)} given")
    if len(set(sets)) != n:
        raise ValueError("call sets must all differ")
    miss = [x for x in sets + ([spec.get("baseline_set", "BASELINE")] if spec.get("baseline_first") else []) if x not in have]
    if miss:
        raise ValueError("call sets not found (create them first): " + ", ".join(miss))
    W = williams(n)
    L = set_square(W)
    seqs, pairs = {}, {}
    for i, row in enumerate(W):
        blocks = []
        if spec.get("baseline_first"):           # Ben 24 Nov: training block 0, outside the design
            blocks.append({"block": 0, "condition": "training", "tau_s": None, "call_set": spec.get("baseline_set", "BASELINE")})
        for j, ci in enumerate(row):
            name, tau = conds[ci]
            cs = sets[L[i][j]]                      # call sets: a second, row-shuffled Williams square
            blocks.append({"block": j + 1, "condition": name, "tau_s": tau, "call_set": cs})
            pairs.setdefault(name, {}).setdefault(cs, 0)
            pairs[name][cs] += 1
        seqs[str(i + 1)] = blocks
    start, count = int(spec.get("id_start", 101)), int(spec.get("id_count", 25))
    width = max(2, len(str(start)))
    ids = [f"{spec.get('id_prefix', 'P')}{k:0{width}d}" for k in range(start, start + count)]
    assign = {pid: (k % len(W)) + 1 for k, pid in enumerate(ids)}
    per_seq = {s: sum(1 for v in assign.values() if v == int(s)) for s in seqs}
    return {"sequences": seqs, "assignment": assign, "pairing": pairs, "per_sequence": per_seq,
            "n_conditions": n, "n_sequences": len(W),
            "note": (f"Williams design, {n} conditions -> {len(W)} sequences (balanced for first-order carry-over). "
                     f"Each call set appears once per sequence and equally often in each block position; condition x set pairings spread as evenly as possible (max {max(max(v.values()) for v in pairs.values())} per pair). "
                     + (f"{count} participants is not a multiple of {len(W)}: sequences get "
                        f"{min(per_seq.values())}-{max(per_seq.values())} participants." if count % len(W) else
                        f"{count} participants = {count // len(W)} per sequence."))}


def design_preview(body):
    try:
        return {"ok": True, **design_make(body.get("spec") or {})}
    except Exception as e:
        return {"ok": False, "out": str(e)}


def design_save(body):
    spec = body.get("spec") or {}
    try:
        m = design_make(spec)
    except Exception as e:
        return {"ok": False, "out": str(e)}
    d = rj(SEQ, {}) or {}
    backup(SEQ)
    hist = d.get("history", [])
    hist.append({"replaced": f"{datetime.now():%Y-%m-%d %H:%M}", "version": d.get("version"),
                 "sequences": d.get("sequences"), "participant_assignment": d.get("participant_assignment")})
    d.update({"version": f"editor {datetime.now():%Y-%m-%d %H:%M}", "design": spec, "sequences": m["sequences"],
              "participant_assignment": m["assignment"], "history": hist})
    d["_help"] = ("Session sequences and participant assignment, generated by the scenario editor's Study design "
                  "page (tools/scenario_editor.py): " + m["note"] + " Earlier designs (pilot P01-P25) are kept "
                  "under 'history'. Used by tools/session_setup.py and the study manager.")
    wj(SEQ, d)
    if study_config:
        cfg = study_config.load()
        sess = cfg.setdefault("session", {})
        sess["tau_levels_s"] = sorted(float(t) if not float(t).is_integer() else int(t) for t in spec["tau_levels_s"])
        backup(study_config.PATH)
        study_config.save(cfg)
        try:
            study_config.sync()
        except Exception:
            pass
    return {"ok": True, "out": "Saved calls/sequences.json (" + m["note"] + ") and study.json tau_levels_s. "
                               "Restart the study manager to see the new participant list."}


# ---------------------------------------------------------------- world map (Ben 24 Nov)
GEO = os.path.join(REPO, "geo")
FEAT = os.path.join(REPO, "calls", "world_features.json")
DEFAULT_BLDG_H, LEVEL_H = 8.0, 3.2


def _num(v):
    try:
        return float(str(v).split()[0].replace("m", ""))
    except (ValueError, IndexError, TypeError):
        return None


_osm_cache = {}


def osm_layers():
    """OSM buildings (id, [[lat, lon]], height, source) and wood/forest areas from geo/osm.json."""
    p = os.path.join(GEO, "osm.json")
    if not os.path.exists(p):
        return [], []
    mt = os.path.getmtime(p)
    if _osm_cache.get("mt") == mt:
        return _osm_cache["b"], _osm_cache["f"]
    el = json.load(open(p))["elements"]
    nodes = {e["id"]: (e["lat"], e["lon"]) for e in el if e["type"] == "node" and "lat" in e}
    bl, fo = [], []
    for e in el:
        t = e.get("tags", {})
        if e["type"] != "way":
            continue
        pts = [[round(nodes[n][0], 7), round(nodes[n][1], 7)] for n in e.get("nodes", []) if n in nodes]
        if len(pts) < 3:
            continue
        if "building" in t:
            h = _num(t.get("height"))
            src = "height" if h else None
            if h is None and _num(t.get("building:levels")) is not None:
                h, src = _num(t["building:levels"]) * LEVEL_H, "levels"
            bl.append({"id": e["id"], "pts": pts, "h": round(h or DEFAULT_BLDG_H, 1), "src": src or "default"})
        elif t.get("natural") == "wood" or t.get("landuse") == "forest":
            fo.append(pts)
    _osm_cache.update(mt=mt, b=bl, f=fo)
    return bl, fo


def features_get():
    f = rj(FEAT, None) or {"forests": [], "osm_forest": {"enabled": False, "density_per_ha": 100},
                           "buildings_added": [], "building_heights": {}, "buildings_removed": [],
                           "tree_clear_m": 30, "max_trees": 6000, "seed": 1, "car_lots": [], "street_parking": []}
    return f


def world_get():
    meta = rj(os.path.join(GEO, "geo_meta.json"), {}) or {}
    sc = rj(SCEN, {}) or {}
    tiles = [{"url": "/geo/" + t["file"], "bbox": t.get("bbox_lonlat")} for t in meta.get("tiles", []) if t.get("bbox_lonlat")]
    bl, fo = osm_layers()
    return {"home": sc.get("home"), "tiles": tiles, "buildings": bl, "osm_forests": fo, "features": features_get()}


def features_set(body):
    f = body.get("features")
    if not isinstance(f, dict):
        return {"ok": False, "out": "no features"}
    for fr in f.get("forests", []) + f.get("car_lots", []):
        if len(fr.get("pts", [])) < 3:
            return {"ok": False, "out": "a forest or car lot needs at least 3 points"}
    for st in f.get("street_parking", []):
        if len(st.get("pts", [])) < 2:
            return {"ok": False, "out": "street parking needs at least 2 points"}
    backup(FEAT)
    f["_help"] = ("World features drawn in the scenario editor (forests, added buildings, height overrides, "
                  "removed OSM buildings). Used by tools/make_world.py for every call set: rebuild all worlds after a change.")
    wj(FEAT, f, indent=1)
    return {"ok": True, "out": f"Saved {len(f.get('forests', []))} forests, {len(f.get('car_lots', []))} car lots, "
                               f"{len(f.get('street_parking', []))} parking streets, {len(f.get('buildings_added', []))} added "
                               f"buildings, {len(f.get('building_heights', {}))} height changes, "
                               f"{len(f.get('buildings_removed', []))} removed. Press 'Build all worlds' to apply."}


def place_call(body):
    """Put a call exactly at a map point: move its pool location there if no other call in any set
    uses it, else create a new pool location. The scene is then built at the pin (offset 0)."""
    try:
        lat, lon = float(body["lat"]), float(body["lon"])
    except Exception:
        return {"ok": False, "out": "lat / lon"}
    loc, sid, idx = body.get("location"), body.get("set_id"), body.get("index")
    users = 0
    for p in glob.glob(os.path.join(SETS, "*.json")):
        d = rj(p, {}) or {}
        for i, c in enumerate(d.get("calls", [])):
            if c.get("location") == loc and not (os.path.basename(p)[:-5] == sid and i == idx):
                users += 1
    pool = rj(POOL, {}) or {}
    locs = pool.setdefault("locations", [])
    backup(POOL)
    if loc and users == 0 and any(l["id"] == loc for l in locs):
        for l in locs:
            if l["id"] == loc:
                l["lat"], l["lon"], l["source"] = round(lat, 7), round(lon, 7), "scenario_editor (placed)"
        wj(POOL, pool, indent=2)
        return {"ok": True, "id": loc, "out": f"Moved {loc} to the clicked point."}
    n = max([int(l["id"][1:]) for l in locs if re.fullmatch(r"L\d+", l["id"])] + [0]) + 1
    lid = f"L{n:02d}"
    locs.append({"id": lid, "landmark": body.get("label") or lid, "label": body.get("label") or lid, "call_type": None,
                 "lat": round(lat, 7), "lon": round(lon, 7), "alt_m": 10, "source": "scenario_editor (placed)"})
    wj(POOL, pool, indent=2)
    return {"ok": True, "id": lid, "out": f"New location {lid} at the clicked point" +
            (f" ({loc} is used by {users} other call(s), so it was not moved)." if loc else ".")}


def build_all():
    with _lock:
        j = _jobs.get("build")
        if j and j["proc"].poll() is None:
            return {"ok": False, "out": "a build is already running"}
        os.makedirs(LOGS, exist_ok=True)
        log = os.path.join(LOGS, "scenario_build.log")
        sets = [os.path.basename(p)[:-5] for p in sorted(glob.glob(os.path.join(SETS, "*.json")))]
        cmd = " && ".join(f"python3 tools/make_world.py {s}" for s in sets) + " && python3 tools/make_tasks.py"
        proc = subprocess.Popen(["bash", "-c", cmd], cwd=REPO, stdout=open(log, "w"), stderr=subprocess.STDOUT,
                                start_new_session=True)
        _jobs["build"] = {"proc": proc, "log": log, "started": time.time(), "set": "all"}
    return {"ok": True, "out": f"Building {len(sets)} worlds ({', '.join(sets)})."}


def build(sid):
    if not re.fullmatch(r"[A-Za-z0-9_]+", sid):
        return {"ok": False, "out": "bad set id"}
    with _lock:
        j = _jobs.get("build")
        if j and j["proc"].poll() is None:
            return {"ok": False, "out": "a build is already running"}
        os.makedirs(LOGS, exist_ok=True)
        log = os.path.join(LOGS, "scenario_build.log")
        f = open(log, "w")
        cmd = f'python3 tools/make_world.py {sid} && python3 tools/make_tasks.py'
        proc = subprocess.Popen(["bash", "-c", cmd], cwd=REPO, stdout=f, stderr=subprocess.STDOUT,
                                start_new_session=True)
        _jobs["build"] = {"proc": proc, "log": log, "started": time.time(), "set": sid}
    return {"ok": True, "out": f"Building world for {sid} (log: {log})."}


def build_status():
    j = _jobs.get("build")
    if not j:
        return {}
    try:
        tail = open(j["log"]).read()[-5000:]
    except Exception:
        tail = ""
    rc = j["proc"].poll()
    return {"set": j["set"], "running": rc is None, "rc": rc, "elapsed_s": round(time.time() - j["started"]), "log": tail}


def close_window():
    """'Close editor' button (Ben 24 Nov): the kiosk window has no title bar, so the server
    closes its browser (profile uav_editor_profile); the editor server keeps running."""
    def worker():
        time.sleep(0.5)
        for d in os.listdir("/proc"):
            if not d.isdigit() or int(d) == os.getpid():
                continue
            try:
                cmd = open(f"/proc/{d}/cmdline", "rb").read()
            except Exception:
                continue
            if b"uav_editor_profile" in cmd:
                try:
                    os.kill(int(d), 15)
                except Exception:
                    pass
    threading.Thread(target=worker, daemon=True).start()
    return {"ok": True, "out": "Closing the editor window."}


def meta():
    pool = rj(POOL, {}) or {}
    sc = rj(SCEN, {}) or {}
    home = sc.get("home") or {}
    return {"settings": SC.SETTINGS, "depths": SC.DEPTHS, "motions": SC.MOTIONS, "worst": SC.WORST,
            "priorities": SC.PRIORITIES, "priority_label": SC.PRIORITY_LABEL, "directions": SC.DIRECTIONS,
            "max_people": SC.MAX_PEOPLE, "max_cars": SC.MAX_CARS, "per_car": SC.PER_CAR,
            "scenes": list(SC.load_library().values()), "locations": pool.get("locations", []),
            "home": {"lat": home.get("lat"), "lon": home.get("lon")}}


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, obj, code=200, ctype="application/json"):
        data = obj if isinstance(obj, bytes) else json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        p = self.path.split("?")[0]
        try:
            if p in ("/", "/index.html"):
                return self._send(open(PAGE, "rb").read(), ctype="text/html; charset=utf-8")
            if p.startswith("/geo/") and ".." not in p and p.lower().endswith((".jpg", ".jpeg", ".png")):
                fp = os.path.join(GEO, p[5:])
                if os.path.isfile(fp):
                    return self._send(open(fp, "rb").read(), ctype="image/jpeg" if fp.lower().endswith(("jpg", "jpeg")) else "image/png")
            if p.startswith("/vendor/") and ".." not in p:      # Leaflet + Leaflet.draw, shipped with the editor
                fp = os.path.join(os.path.dirname(os.path.abspath(__file__)), p[1:])
                if os.path.isfile(fp):
                    ct = {"js": "application/javascript", "css": "text/css", "png": "image/png", "svg": "image/svg+xml"}.get(fp.rsplit(".", 1)[-1], "application/octet-stream")
                    return self._send(open(fp, "rb").read(), ctype=ct)
            if p == "/api/world":
                return self._send(world_get())
            if p == "/api/meta":
                return self._send(meta())
            if p == "/api/sets":
                return self._send(list_sets())
            if p == "/api/summary":
                return self._send(summary())
            if p == "/api/build":
                return self._send(build_status())
            if p == "/api/timing":
                return self._send(timing_get())
            if p == "/api/scenes":
                return self._send(scenes_get())
            if p == "/api/design":
                return self._send(design_get())
            m = re.match(r"^/api/set/(\w+)$", p)
            if m:
                return self._send(get_set(m.group(1)))
            self._send({"error": "not found"}, 404)
        except Exception as e:
            self._send({"ok": False, "out": f"server error: {e}"}, 500)

    def do_POST(self):
        p = self.path.split("?")[0]
        try:
            body = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}")
            if p == "/api/save":
                return self._send(save_set(body))
            if p == "/api/check":                     # live warnings while editing (nothing saved)
                lib = SC.load_library()
                return self._send([{"w": check(clean_call(json.loads(json.dumps(c)), lib), lib)}
                                   for c in body.get("calls", [])])
            if p == "/api/scenes":
                return self._send(scenes_set(body))
            if p == "/api/pin":
                return self._send(pin_set(body))
            if p == "/api/close_window":
                return self._send(close_window())
            if p == "/api/scene_preview":             # answer key + warnings while editing (nothing saved)
                return self._send({"scenes": [{"_key": SC.answer_key(x), "_warnings": SC.warnings(SC.clean(x))}
                                              for x in body.get("scenes", [])]})
            if p == "/api/new_set":
                return self._send(new_set(body))
            if p == "/api/location":
                return self._send(add_location(body))
            if p == "/api/build":
                return self._send(build(str(body.get("set_id"))))
            if p == "/api/timing":
                return self._send(timing_set(body))
            if p == "/api/features":
                return self._send(features_set(body))
            if p == "/api/place":
                return self._send(place_call(body))
            if p == "/api/build_all":
                return self._send(build_all())
            if p == "/api/design/preview":
                return self._send(design_preview(body))
            if p == "/api/design":
                return self._send(design_save(body))
            self._send({"error": "not found"}, 404)
        except Exception as e:
            self._send({"ok": False, "out": f"server error: {e}"}, 500)


def main():
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), H)
    print(f"[scenario editor] http://127.0.0.1:{PORT}/  (repo {REPO})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

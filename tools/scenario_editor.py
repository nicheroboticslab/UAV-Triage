#!/usr/bin/env python3
"""
Scenario editor (Ben 23 Nov): build every call scene by hand, one call set at a time.

    python3 tools/scenario_editor.py          # http://127.0.0.1:8771/
    bash tools/start_scenario_editor.sh       # server + browser window

Separate from the study manager. Edits calls/sets/<SET>.json (the files the
simulator, portal, grader and make_world.py already read), so nothing else in
the pipeline changes. Per call:
  scene     - template (what is there: car, people on a roof, bridge, ...),
              people count, worst condition, water depth level, standing/flowing,
              location (pool L01-L30, or a new location), scene offset
  answers   - the answer key the grader uses: priority, people, water depth,
              water motion, worst condition, whether water is scored. Filled from
              the scene; can be changed.
  dispatch  - the 911 text, dispatcher urgency rank, open at the start or
              arriving at a time.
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
    """Triage guide in the AI prompt / reporting guide: Critical P1 ... no action P4."""
    t, w = c["truth"], (c.get("condition") or {}).get("worst", "none")
    if t.get("people", 0) <= 0 or w == "none":
        return "P4"
    if w == "unresponsive" or (c.get("condition") or {}).get("in_water") or t.get("water") == "flowing":
        return "P1"
    if w == "immobile_responsive" or t.get("depth") in ("waist", "neck"):
        return "P2"
    return "P3"


def check(c):
    """Warnings that make a scene unanswerable or inconsistent."""
    w = []
    code, t, cond = c.get("scenario_code"), c.get("truth", {}), c.get("condition", {})
    tpl = TEMPLATES.get(code)
    n = t.get("people", 0)
    if not tpl:
        w.append(f"unknown scene template {code}")
    elif tpl[2] == 0 and n:
        w.append("template is an empty scene but people > 0")
    elif tpl[2] == "n" and n <= 0:
        w.append("template shows people but people = 0")
    if n == 0 and cond.get("worst") not in (None, "none"):
        w.append("nobody present: worst condition should be none")
    if n > 0 and cond.get("worst") in (None, "none"):
        w.append("people present: worst condition cannot be none")
    if code == "S2d" and cond.get("worst") != "unresponsive":
        w.append("S2d shows one person lying still: worst should be unresponsive")
    if code == "S3b" and (t.get("water") != "flowing" or t.get("depth") not in ("waist", "neck")):
        w.append("S3b (person in the water) needs flowing water, waist or neck deep")
    if code in ("S1a",) and n > 4:
        w.append("a car holds at most 4 occupants")
    if t.get("depth") == "none" and t.get("water_motion") == "Flowing":
        w.append("no water but motion = Flowing")
    if t.get("water_scored") and n == 0 and code not in ("S1c", "S5a", "S5c", "S1a", "S1b", "S1d", "S5b"):
        w.append("water scored but nothing in the scene shows the depth (no people or cars)")
    if t.get("priority") and t.get("priority") != suggested_priority(c):
        w.append(f"answer priority {t.get('priority')} differs from the guide ({suggested_priority(c)})")
    if t.get("water_depth") != DEPTH_ANSWER.get(t.get("depth", "none")):
        w.append(f"answer depth '{t.get('water_depth')}' differs from the scene ({DEPTH_ANSWER.get(t.get('depth'))})")
    if not str(c.get("details", "")).strip():
        w.append("no 911 text")
    return w


def list_sets():
    out = []
    for p in sorted(glob.glob(os.path.join(SETS, "*.json"))):
        d = rj(p, {}) or {}
        calls = d.get("calls", [])
        out.append({"id": os.path.basename(p)[:-5], "n": len(calls),
                    "warnings": sum(len(check(c)) for c in calls)})
    return out


def get_set(sid):
    p = os.path.join(SETS, f"{sid}.json")
    d = rj(p)
    if d is None:
        raise ValueError(f"no set {sid}")
    keys = rj(KEYS, {}) or {}
    offs = rj(OFFS, {}) or {}
    for c in d.get("calls", []):
        c["_warnings"] = check(c)
        c["_suggested_priority"] = suggested_priority(c)
        c["_override"] = (keys.get(sid) or {}).get(c["call_id"])
        c["_by_scenario"] = (keys.get("by_scenario") or {}).get(c.get("scenario_code"))
        c["_offset"] = offs.get(f'{c.get("location")}/{c.get("scenario_code")}')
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


def clean_call(c):
    t = c.setdefault("truth", {})
    cond = c.setdefault("condition", {})
    t["people"] = int(t.get("people") or 0)
    if t.get("depth") not in DEPTHS:
        t["depth"] = "none"
    motion = t.get("water_motion") or ("Standing" if t["depth"] != "none" else "None")
    t["water"] = category(t["depth"], motion)
    cond["in_water"] = bool(cond.get("in_water"))
    if cond.get("worst") not in WORST:
        cond["worst"] = "none"
    c["priority"] = int(c.get("priority") or 1)
    c["urgency"] = t.get("priority") or c.get("urgency")
    c["call_type"] = (c.get("scenario_code") or "S?")[:2]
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
    calls = [clean_call(dict(c)) for c in body.get("calls", [])]
    for c in calls:
        c["_old_id"] = c.get("call_id")
    d["calls"] = relabel(calls)
    relab = [f"{c['_old_id']}->{c['call_id']}" for c in d["calls"] if c["_old_id"] and c["_old_id"] != c["call_id"]]
    for c in d["calls"]:
        c.pop("_old_id", None)
    d["route_order"] = [c["location"] for c in d["calls"]]
    d.setdefault("hazards", [])
    d.setdefault("prompts", [])
    d["edited"] = f"scenario_editor {datetime.now():%Y-%m-%d %H:%M}"
    backup(p)
    wj(p, d)
    # offsets edited in the page
    offs = rj(OFFS, {}) or {}
    changed_offs = False
    for c in body.get("calls", []):
        o = c.get("_offset")
        if isinstance(o, dict) and "east_m" in o and "north_m" in o:
            k = f'{c.get("location")}/{c.get("scenario_code")}'
            new = {"east_m": float(o["east_m"]), "north_m": float(o["north_m"]),
                   "method": o.get("method", "editor"), "found": o.get("found", f"{datetime.now():%Y-%m-%d}")}
            if offs.get(k) != new:
                offs[k] = new
                changed_offs = True
    if changed_offs:
        backup(OFFS)
        wj(OFFS, offs, indent=2)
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
    for s in list_sets():
        d = rj(os.path.join(SETS, f"{s['id']}.json"), {}) or {}
        cnt = {"depth": {}, "motion": {}, "worst": {}, "priority": {}, "type": {}}
        for c in d.get("calls", []):
            t = c.get("truth", {})
            for k, v in (("depth", t.get("depth", "none")), ("motion", t.get("water_motion", "None")),
                         ("worst", (c.get("condition") or {}).get("worst", "none")),
                         ("priority", t.get("priority", "?")),
                         ("type", TEMPLATES.get(c.get("scenario_code"), ("?",))[0])):
                cnt[k][v] = cnt[k].get(v, 0) + 1
        rows.append({"id": s["id"], "n": s["n"], "warnings": s["warnings"], **cnt})
    return rows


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


def meta():
    pool = rj(POOL, {}) or {}
    sc = rj(SCEN, {}) or {}
    home = sc.get("home") or {}
    return {"templates": TEMPLATES, "depths": DEPTHS, "depth_answer": DEPTH_ANSWER, "worst": WORST,
            "priorities": PRIO, "locations": pool.get("locations", []),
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
            if p == "/api/meta":
                return self._send(meta())
            if p == "/api/sets":
                return self._send(list_sets())
            if p == "/api/summary":
                return self._send(summary())
            if p == "/api/build":
                return self._send(build_status())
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
                return self._send([{"w": check(clean_call(json.loads(json.dumps(c)))),
                                    "sp": suggested_priority(clean_call(json.loads(json.dumps(c))))}
                                   for c in body.get("calls", [])])
            if p == "/api/new_set":
                return self._send(new_set(body))
            if p == "/api/location":
                return self._send(add_location(body))
            if p == "/api/build":
                return self._send(build(str(body.get("set_id"))))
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

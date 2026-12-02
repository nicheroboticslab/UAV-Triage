#!/usr/bin/env python3
"""
Grade one run's reports and secondary-task answers (J1 components, E4, H5).

    python3 tools/grade_reports.py 20261024_093012            # ~/uav_dataset/runs/<id>/ or ~/uav_dataset
    python3 tools/grade_reports.py ~/uav_dataset/runs/20261024_093012
    python3 tools/grade_reports.py --all                      # every archived run -> grades_all.csv

Writes grades_<run>.json next to the logs and prints a summary.

Reports: the LAST submission per call is scored field by field against the
call set's ground truth (never the call text; decisions log §7.1, §7.5):
  priority      truth.priority
  people        truth.people (5 or more -> "5+")
  water_depth   truth.water_depth mapped to the portal scale
                (None->None, Below knee->Low, Knee to waist->Medium, Chest or deeper->Deep);
                only when truth.depth_scored (people present)
  water_motion  truth.water_motion
  worst         call condition.worst; only when people are present
Calls with no submission are "missed". Revisions and times are kept.
Standard scenes (Ben 24 Nov): a call with "scene"/"scene_spec" is graded with
scenes.answer_key() instead (scene type, people, worst, water depth, motion,
priority; each only when the form asks it - see scenes.py). The scene copy stored
with the run's call set is used, so later library edits never change a flown run.

Secondary tasks: graded from the vehicle state logged with each answer (see
tools/make_tasks.py for the definitions); borderline cases (within a stated
tolerance of a boundary) accept either neighbouring answer and are flagged.

Composite score (Ben 25 Nov, replaces the 24 Nov points scheme): see composite().
"""
import csv
import glob
import json
import math
import os
import sys

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
DATA = os.path.expanduser(os.environ.get("UAV_DATASET", "~/uav_dataset"))
sys.path.insert(0, os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control"))
import scenes as SC  # noqa: E402
DEPTH_MAP = {"None": "None", "Below knee": "Low", "Knee to waist": "Medium", "Chest or deeper": "Deep"}
COMPASS = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"]
TOL = {"status_pct": 3.0, "nearest_m": 25.0, "bearing_deg": 10.0, "nofly_m": 15.0, "distance_m": 30.0}


def jl(path):
    out = []
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if line:
                    try:
                        out.append(json.loads(line))
                    except json.JSONDecodeError:
                        pass
    except FileNotFoundError:
        pass
    return out


def find_files(arg):
    if os.path.isdir(arg):
        d = arg
        rid = os.path.basename(os.path.normpath(arg))
    else:
        rid = arg
        d = os.path.join(DATA, "runs", rid)
        if not os.path.isdir(d):
            d = DATA
    pick = lambda pre: (sorted(glob.glob(os.path.join(d, f"{pre}_{rid}.json*"))) or [None])[0]
    return rid, d, {k: pick(k) for k in ("reports", "tasks", "meta", "condition", "inaction")}


def truth_for(meta_path, set_id):
    cs = None
    if meta_path:
        m = json.load(open(meta_path))
        cs = (m.get("call_set") or {}).get("content")
    if cs is None and set_id:
        cs = json.load(open(os.path.join(REPO, "calls", "sets", f"{set_id}.json")))
    out = {c["call_id"]: json.loads(json.dumps(c)) for c in (cs or {}).get("calls", [])}
    lib = SC.load_library()
    for c in out.values():
        if c.get("scene") or c.get("scene_spec"):
            spec = SC.spec_for(c, lib, prefer_copy=True)
            if spec:
                c["_key"] = SC.answer_key(spec)
                c["truth"] = {"priority": spec["priority"], "people": SC.people(spec)}
    sid = set_id or (cs or {}).get("set_id")
    try:
        allov = json.load(open(os.path.join(REPO, "calls", "key_overrides.json")))
    except FileNotFoundError:
        allov = {}
    ov = {}
    for cid, c in out.items():                   # per scenario code, every set
        fix = (allov.get("by_scenario") or {}).get(c.get("scenario_code"))
        if fix:
            ov[cid] = dict(fix)
    for cid, fix in (allov.get(sid) or {}).items():   # per set and call (wins)
        ov.setdefault(cid, {}).update(fix)
    for cid, fix in ov.items():                  # answer-key corrections (calls/key_overrides.json)
        if cid not in out or "_key" in out[cid]:  # standard scenes: the scene is the key
            continue
        for k, v in fix.items():
            if k.startswith("_"):
                continue
            if k == "worst":
                out[cid].setdefault("condition", {})["worst"] = v
            else:
                out[cid]["truth"][k] = v
        out[cid]["key_override"] = {k: v for k, v in fix.items() if not k.startswith("_")}
    return out


def run_override(rid):
    """calls/run_overrides.json: per-run grading corrections decided by the researcher
    (e.g. Condition lost to a simulator glitch). The logged values are kept in the grades file."""
    try:
        return (json.load(open(os.path.join(REPO, "calls", "run_overrides.json"))).get(rid) or {})
    except FileNotFoundError:
        return {}


def key_version(truth):
    """Hash of the answer key actually used (call-set truth after key_overrides), so a
    change of ground truth between runs is visible in every grades file."""
    import hashlib
    key = {cid: c["_key"] if "_key" in c else {"truth": c.get("truth"), "worst": (c.get("condition") or {}).get("worst")}
           for cid, c in sorted(truth.items())}
    return hashlib.sha256(json.dumps(key, sort_keys=True).encode()).hexdigest()[:16]


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy or 1e-9
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def grade_reports(reps, truth, calls_cfg):
    last, first_t, n_sub = {}, {}, {}
    for r in reps:
        if r.get("type") == "submit":
            c = r["call"]
            last[c] = r
            first_t.setdefault(c, r.get("t_s"))
            n_sub[c] = n_sub.get(c, 0) + 1
    out = []
    for cid in sorted(truth):
        c = truth[cid]
        t = c["truth"]
        if "_key" in c:
            key = dict(c["_key"])
        else:                                    # legacy call sets (before 24 Nov)
            ppl = t["people"]
            key = {"priority": t["priority"], "people": "5+" if ppl >= 5 else str(ppl),
                   "water_motion": t["water_motion"]}
            if t.get("depth_scored", ppl > 0):
                key["water_depth"] = DEPTH_MAP.get(t["water_depth"], t["water_depth"])
            if ppl > 0:
                key["worst"] = c.get("condition", {}).get("worst")
        sp = float(c.get("spawn_s") or 0.0)            # seconds after START the call appeared
        rc = float(c.get("received_s", sp) if c.get("received_s") is not None else sp)  # call start (Ben 25 Nov)
        row = {"call": cid, "location": c["location"], "truth_priority": t["priority"], "key": key,
               "scene": c.get("scene"), "spawn_s": sp,
               "received_s": rc,
               "response_s": round(first_t[cid] - rc, 1) if first_t.get(cid) is not None else None,
               "reported": cid in last, "submissions": n_sub.get(cid, 0),
               "first_submit_s": first_t.get(cid), "last_submit_s": last[cid].get("t_s") if cid in last else None}
        if cid in last:
            ans = last[cid]["fields"]
            row["answer"] = ans
            row["fields"] = {k: ans.get(k) == v for k, v in key.items()}
            row["fields_correct"] = sum(row["fields"].values())
            row["fields_scored"] = len(key)
        out.append(row)
    return out


def bearing_to_home(n, e):
    return math.degrees(math.atan2(-e, -n)) % 360.0          # 0 = north, clockwise


def grade_tasks(trec, calls_cfg, zones, truth, dist_bands):
    tasks = {}
    for r in trec:
        if r.get("type") == "task_list":
            tasks = {t["id"]: dict(t, status="not_logged") for t in r["tasks"]}
    calls = {c["id"]: c for c in calls_cfg}
    for r in trec:
        tid = r.get("task")
        if tid not in tasks:
            continue
        t = tasks[tid]
        typ = r["type"]
        if typ == "shown":
            t["status"], t["shown_s"] = "shown", r.get("t_s")
        elif typ == "opened":
            t.setdefault("opened_s", r.get("t_s"))
        elif typ in ("expired", "not_shown"):
            t["status"] = typ
            t["status_reason"] = r.get("reason")
        elif typ == "answer":
            t["status"], t["answer_s"], t["answer"] = "answered", r.get("t_s"), r["values"]
            t["response_s"] = round(r["t_s"] - t["shown_s"], 3) if t.get("shown_s") is not None else None
            t.update(_key(t, r, calls, zones, truth, dist_bands))
    return list(tasks.values())


def _key(t, r, calls, zones, truth, dist_bands):
    """Key for one answer. credit: correct 1.0; close 0.8 (adjacent compass point / distance
    band, status within 15 points, a call within 75 m of the nearest, a boat call that needs a
    boat but is not first or that the participant's own reports support); any other answer 0.5
    for answering. Expired tasks score 0 in composite()."""
    out = _key_strict(t, r, calls, zones, truth, dist_bands)
    close = (out.get("credit") or 0) > 0
    # Ben 25 Nov 10:45: correct 1.0, close 0.8, answered but wrong 0.5 (expired 0, in composite)
    out["credit"] = CREDIT["correct"] if out.get("correct") else (CREDIT["close"] if close else CREDIT["wrong"])
    out["close"] = bool(close and not out.get("correct"))
    return out


CREDIT = {"correct": 1.0, "close": 0.8, "wrong": 0.5}
PARTIAL = {"status_zero_pts": 15.0, "near_partial_m": 75.0, "adjacent": 0.5}


def _lin(err, full, zero):
    return 1.0 if err <= full else max(0.0, 1.0 - (err - full) / (zero - full))


def _key_strict(t, r, calls, zones, truth, dist_bands):
    snap = r.get("snapshot") or {}
    pos = snap.get("pos_ned") or [0.0, 0.0, 0.0]
    n, e = pos[0], pos[1]
    v = r["values"]
    k = t["kind"]
    if k == "ACK":
        return {"correct": True}
    if k == "STATUS":
        eb = abs(float(v["battery_pct"]) - float(snap.get("battery_pct") or 0))
        okb = eb <= TOL["status_pct"]
        cb = [_lin(eb, TOL["status_pct"], PARTIAL["status_zero_pts"])]
        okc = True
        if snap.get("condition_pct") is not None:
            ec = abs(float(v["condition_pct"]) - float(snap["condition_pct"]))
            okc = ec <= TOL["status_pct"]
            cb.append(_lin(ec, TOL["status_pct"], PARTIAL["status_zero_pts"]))
        return {"key": {"battery_pct": snap.get("battery_pct"), "condition_pct": snap.get("condition_pct")},
                "parts": {"battery_pct": okb, "condition_pct": okc}, "correct": okb and okc,
                "credit": round(sum(cb) / len(cb), 3)}
    if k == "NEAREST":
        # Ben 24 Nov: only the calls the question offered (calls dispatched later are not choices)
        offered = set(next((f.get("options") for f in t.get("fields", []) if f.get("name") == "call"), None) or calls)
        d = {cid: math.hypot(c["n"] - n, c["e"] - e) for cid, c in calls.items() if cid in offered}
        best = min(d.values())
        ok_set = sorted(cid for cid, x in d.items() if x - best <= TOL["nearest_m"])
        ok = v["call"] in ok_set
        cr = 1.0 if ok else (PARTIAL["adjacent"] if v["call"] in d and d[v["call"]] - best <= PARTIAL["near_partial_m"] else 0.0)
        return {"key": ok_set, "correct": ok, "borderline": len(ok_set) > 1, "credit": cr,
                "answer_extra_m": round(d[v["call"]] - best, 1) if v["call"] in d else None}
    if k == "HOME_BEARING":
        b = bearing_to_home(n, e)
        main = COMPASS[int(round(b / 45.0)) % 8]
        ok = {main}
        off = (b / 45.0) % 1.0                             # distance to the sector edges (edges at x.5)
        edge_deg = abs(off - 0.5) * 45.0
        if edge_deg <= TOL["bearing_deg"]:
            ok.add(COMPASS[int(math.floor(b / 45.0)) % 8]); ok.add(COMPASS[int(math.ceil(b / 45.0)) % 8])
        a = v["bearing"]
        steps = min(min((COMPASS.index(a) - COMPASS.index(x)) % 8, (COMPASS.index(x) - COMPASS.index(a)) % 8)
                    for x in ok) if a in COMPASS else 9
        cr = 1.0 if steps == 0 else (PARTIAL["adjacent"] if steps == 1 else 0.0)
        return {"key": sorted(ok), "bearing_deg": round(b, 1), "correct": a in ok, "borderline": len(ok) > 1,
                "credit": cr}
    if k == "NOFLY_LINE":
        c = calls[t["call"]]
        gaps = [seg_dist(z["east_m"], z["north_m"], e, n, c["e"], c["n"]) - z["radius_m"] for z in zones]
        g = min(gaps) if gaps else 1e9
        key = "Yes" if g < 0 else "No"
        ok = {"Yes", "No"} if abs(g) <= TOL["nofly_m"] else {key}
        return {"key": sorted(ok), "clearance_m": round(g, 1), "correct": v["nofly"] in ok, "borderline": len(ok) > 1}
    if k == "DISTANCE":
        c = calls[t["call"]]
        d = math.hypot(c["n"], c["e"])
        ok = {b[2] for b in dist_bands if b[0] - TOL["distance_m"] <= d < b[1] + TOL["distance_m"]}
        names = [b[2] for b in dist_bands]
        a = v["band"]
        steps = min(abs(names.index(a) - names.index(x)) for x in ok) if a in names and ok else 9
        cr = 1.0 if steps == 0 else (PARTIAL["adjacent"] if steps == 1 else 0.0)
        return {"key": sorted(ok), "distance_m": round(d, 1), "correct": a in ok, "borderline": len(ok) > 1,
                "credit": cr}
    if k == "BOAT":
        reps = r.get("reports_so_far") or {}
        rank = {"P1": 1, "P2": 2}
        def best(prio_of):
            cand = {cid: rank[p] for cid, p in ((cid, prio_of(cid)) for cid in reps) if p in rank}
            if not cand:
                return ["No call needs a boat"]
            m = min(cand.values())
            return sorted(cid for cid, x in cand.items() if x == m)
        tp = lambda cid: truth[cid]["truth"]["priority"] if cid in truth else None
        k_truth = best(tp)
        k_self = best(lambda cid: reps[cid].get("priority"))
        a = v["call"]
        ok = a in k_truth
        # close: a reported call that does need a boat (P1/P2) but is not the first, or the pick its own reports support
        cr = 1.0 if ok else (PARTIAL["adjacent"] if (a in reps and tp(a) in rank) or a in k_self else 0.0)
        return {"key": k_truth, "key_own_reports": k_self, "correct": ok,
                "consistent_with_own_reports": a in k_self, "credit": cr}
    return {"correct": None}


def condition_summary(rows):
    s = {"final_pct": None, "impacts": 0, "ground_impacts": 0, "nofly_entries": 0, "destroyed": False, "nofly_s": 0.0}
    last_in = None
    for r in rows:
        t = r.get("type")
        if "condition_pct" in r and t != "config":
            s["final_pct"] = r["condition_pct"]
        if t == "impact":
            s["impacts"] += 1
        elif t == "ground_impact":
            s["ground_impacts"] += 1
        elif t == "nofly_enter":
            s["nofly_entries"] += 1
            last_in = r.get("t_s")
        elif t == "nofly_exit" and last_in is not None:
            s["nofly_s"] += r.get("t_s", last_in) - last_in
            last_in = None
        elif t == "destroyed":
            s["destroyed"] = True
    s["nofly_s"] = round(s["nofly_s"], 1)
    return s


def grade(arg):
    rid, d, f = find_files(arg)
    reps, trec = jl(f["reports"]), jl(f["tasks"])
    cfg = next((r for r in reps + trec if r.get("type") == "config"), None)
    if cfg is None:
        print(f"{rid}: no portal logs")
        return None
    truth = truth_for(f["meta"], cfg.get("set_id"))
    # Ben 30 Nov: a report the participant was filing that the portal lost, entered by the researcher
    for _ar in run_override(rid).get("added_reports") or []:
        reps.append({"type": "submit", "call": _ar["call"], "fields": dict(_ar["fields"]), "revision": 1,
                     "t_s": float(_ar["t_s"]), "added_by_researcher": True})
    _kv = key_version(truth)
    try:
        bands = json.load(open(os.path.join(REPO, "calls", "tasks", f"{cfg['set_id']}.json")))["dist_bands"]
    except Exception:
        bands = [[0, 300, "Under 300 m"], [300, 600, "300-600 m"], [600, 900, "600-900 m"], [900, 99999, "Over 900 m"]]
    out = {"run_id": rid, "set_id": cfg.get("set_id"), "session": cfg.get("session"),
           "reports": grade_reports(reps, truth, cfg["calls"]),
           "tasks": grade_tasks(trec, cfg["calls"], cfg.get("zones", []), truth, bands),
           "condition": condition_summary(jl(f["condition"])) if f["condition"] else None,
           "tolerances": TOL}
    # Ben 25 Nov 15:48: the battery running out in flight counts as vehicle lost (Condition 0),
    # whether the simulator landed it in place or not ("Battery depleted" event; training blocks
    # log "Battery empty - training block" instead and are not affected).
    _ev = os.path.join(d, f"events_{rid}.jsonl")
    if out["condition"] is not None and os.path.exists(_ev):
        _bo = next((e for e in jl(_ev) if "Battery depleted" in str(e.get("event", ""))), None)
        if _bo is not None and not out["condition"].get("destroyed"):
            out["condition"]["logged"] = {k: out["condition"][k] for k in ("final_pct", "destroyed")}
            out["condition"].update(final_pct=0.0, destroyed=True, battery_out_s=_bo.get("t_s"))
    _ov = run_override(rid)
    for _t in out.get("tasks") or []:          # Ben 30 Nov: task logged as shown but never displayed
        if _t.get("id") in (_ov.get("tasks_not_shown") or []):
            _t["status_logged"], _t["status"] = _t["status"], "not_shown"
        if _t.get("id") in (_ov.get("task_credit") or {}):    # researcher-credited task
            _t["status_logged"], _t["credit_logged"] = _t["status"], _t.get("credit")
            _t["status"], _t["credit"], _t["correct"] = "answered", float(_ov["task_credit"][_t["id"]]), True
    if _ov.get("call_credit"):
        out["call_credit"] = _ov["call_credit"]
    if _ov.get("session"):           # Ben 27 Nov: run launched under the wrong participant ID
        out["session_logged"] = dict(out["session"] or {})
        out["session"] = {**(out["session"] or {}), **_ov["session"]}
    if _ov.get("condition_pct") is not None and out["condition"] is not None:
        out["condition"]["logged"] = {k: out["condition"][k] for k in ("final_pct", "destroyed")}
        out["condition"].update(final_pct=float(_ov["condition_pct"]), destroyed=False, override=_ov)
    rs = out["reports"]
    ts = out["tasks"]
    out["summary"] = {
        "calls_reported": sum(r["reported"] for r in rs), "calls": len(rs),
        "missed_p1_p2": [r["call"] for r in rs if not r["reported"] and r["truth_priority"] in ("P1", "P2")],
        "fields_correct": sum(r.get("fields_correct", 0) for r in rs),
        "fields_scored_reported": sum(r.get("fields_scored", 0) for r in rs),
        "priority_correct": sum(1 for r in rs if r.get("fields", {}).get("priority")),
        "tasks_shown": sum(1 for t in ts if t["status"] in ("answered", "expired")),
        "tasks_answered": sum(1 for t in ts if t["status"] == "answered"),
        "tasks_correct": sum(1 for t in ts if t.get("correct")),
        "tasks_credit": round(sum(t.get("credit") or 0 for t in ts if t["status"] == "answered"), 2),
        "task_median_response_s": _median([t["response_s"] for t in ts if t.get("response_s") is not None]),
    }
    path = os.path.join(d, f"grades_{rid}.json")
    out["key_version"] = _kv
    _c = out.get("condition") or {}
    out.setdefault("summary", {})["vehicle_survived"] = (not _c.get("destroyed")) if _c else None
    out["score"] = composite(out)
    out["summary"]["score"] = out["score"]["score"]
    json.dump(out, open(path, "w"), indent=1)
    s = out["summary"]
    print(f"{rid} set {out['set_id']}: reported {s['calls_reported']}/{s['calls']} calls, "
          f"fields {s['fields_correct']}/{s['fields_scored_reported']}, missed P1/P2 {s['missed_p1_p2']}; "
          f"tasks answered {s['tasks_answered']}/{s['tasks_shown']}, correct {s['tasks_correct']}; "
          f"score {out['score']['score']} -> {path}")
    return out


SCORING_DEFAULT = {"weights": {"p1_p2": 50, "p3_p4": 15, "tasks": 20, "condition": 15},
                   "time_steps": [[300, 0.9], [600, 0.8], [900, 0.5]], "reported_min_points": 1.0,
                   "priority_call_weights": {"P1": 4, "P2": 3, "P3": 2, "P4": 1}}


def scoring_cfg():
    try:
        sc = json.load(open(os.path.join(REPO, "study.json"))).get("scoring") or {}
    except Exception:
        sc = {}
    return {k: sc.get(k, v) for k, v in SCORING_DEFAULT.items()}


def time_factor(rt, cfg):
    """Ben 25 Nov: report time counted from CALL START (the call's received time, so a call
    that was already open at sim start has been running since before START). 1.0 up to 5 min,
    0.9 after 5 min, 0.8 after 10 min, 0.5 after 15 min (study.json scoring.time_steps)."""
    if rt is None:
        return 0.0
    f = 1.0
    for lim, v in sorted(cfg["time_steps"]):
        if rt > lim:
            f = v
    return f


def score_calls(rs, cfg=None):
    """Annotate report rows in place: accuracy (fields correct / fields scored), time_factor,
    call_score = accuracy x time_factor, points and max_points. Ben 25 Nov 13:58: the call
    points (p1_p2 + p3_p4 = 65) are shared by priority weight (P1 4 : P2 3 : P3 2 : P4 1,
    scoring.priority_call_weights), so a P1 is always worth 4x a P4 whatever the set's mix.
    Unreported calls score 0; a filed report earns at least reported_min_points."""
    cfg = cfg or scoring_cfg()
    W = cfg["weights"]
    PW = cfg["priority_call_weights"]
    pool = W["p1_p2"] + W["p3_p4"]
    grp = lambda r: "p1_p2" if r["truth_priority"] in ("P1", "P2") else "p3_p4"
    tw = sum(PW.get(r["truth_priority"], 0) for r in rs) or 1
    for r in rs:
        acc = (r["fields_correct"] / r["fields_scored"]) if r.get("reported") and r.get("fields_scored") else 0.0
        tf = time_factor(r.get("response_s"), cfg) if r.get("reported") else 0.0
        r["accuracy"], r["time_factor"], r["call_score"] = round(acc, 3), tf, round(acc * tf, 3)
        r["group"] = grp(r)
        r["max_points"] = round(pool * PW.get(r["truth_priority"], 0) / tw, 3)
        r["points"] = round(r["max_points"] * r["call_score"], 3)
        # Ben 25 Nov 11:39: visiting a site and filing a report earns at least reported_min_points
        if r.get("reported") and r["points"] < cfg["reported_min_points"]:
            r["points"] = round(min(cfg["reported_min_points"], r["max_points"]), 3)
            r["min_credit"] = True
    return rs


def composite(out):
    """Block score out of 100 (Ben 25 Nov): calls 65 (shared by priority weight P1 4 : P2 3 :
    P3 2 : P4 1; reported as P1/P2 and P3/P4 parts), secondary tasks 20, condition 15. Call score = fields correct / fields scored x report-time factor (see
    time_factor; first submission minus call start); unreported = 0. Tasks: mean credit over tasks shown (answered + expired; close
    answers get partial credit; a task still open at block end is not counted). Condition:
    final Condition % x 15, a destroyed vehicle scores 0. A component with nothing in it (e.g. no
    P3/P4 calls) is dropped and the rest are rescaled to 100. Weights: study.json "scoring"."""
    cfg = scoring_cfg()
    W = cfg["weights"]
    rs, ts, c = out["reports"], out["tasks"], out.get("condition") or {}
    score_calls(rs, cfg)
    # Ben 30 Nov: researcher-credited calls (simulator failure before the participant could finish a call)
    for r in rs:
        cr = (out.get("call_credit") or {}).get(r["call"])
        if cr:
            r["credited"] = cr
            r["points"] = round(r["max_points"] * float(cr.get("accuracy", 1.0)) * float(cr.get("time_factor", 1.0)), 3)
    parts, avail = {}, {}
    for g in ("p1_p2", "p3_p4"):
        mine = [r for r in rs if r["group"] == g]
        if mine:          # group share now follows the set's priority mix (priority-weighted calls)
            parts[g], avail[g] = round(sum(r["points"] for r in mine), 3), round(sum(r["max_points"] for r in mine), 3)
    shown = [t for t in ts if t["status"] in ("answered", "expired")]
    if shown:
        parts["tasks"] = round(W["tasks"] * sum((t.get("credit") or 0) if t["status"] == "answered" else 0
                                               for t in shown) / len(shown), 3)
        avail["tasks"] = W["tasks"]
    fin = c.get("final_pct")
    parts["condition"] = 0.0 if c.get("destroyed") else round(W["condition"] * (float(fin) if fin is not None else 100.0) / 100.0, 3)
    avail["condition"] = W["condition"]
    tot = sum(avail.values()) or 1
    return {"score": round(100.0 * sum(parts.values()) / tot, 1), "parts": parts, "available": avail,
            "max_without_penalties": 100, "weights": cfg}


def _median(x):
    x = sorted(x)
    return None if not x else (x[len(x) // 2] if len(x) % 2 else (x[len(x) // 2 - 1] + x[len(x) // 2]) / 2)


def main():
    a = sys.argv[1:]
    if not a:
        sys.exit(__doc__)
    if a[0] == "--all":
        rows = []
        for d in sorted(glob.glob(os.path.join(DATA, "runs", "*"))):
            g = grade(d)
            if g:
                rows.append({"run_id": g["run_id"], "set_id": g["set_id"],
                             **{k: g["session"].get(k) for k in ("participant", "block", "condition", "tau_s")},
                             **{k: v for k, v in g["summary"].items() if not isinstance(v, list)},
                             "missed_p1_p2": " ".join(g["summary"]["missed_p1_p2"]),
                             "condition_final": (g["condition"] or {}).get("final_pct")})
        if rows:
            p = os.path.join(DATA, "grades_all.csv")
            with open(p, "w", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0]))
                w.writeheader()
                w.writerows(rows)
            print(f"-> {p}")
    else:
        grade(a[0])


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""
Study-manager portal (N12, Ben 18 / 23 Nov): experimenter-only page, never shown
to the participant.

    python3 tools/study_manager.py            # http://127.0.0.1:8770/
    ./run.sh                                  # server (if not running) + window on the manager monitor

Stays up across blocks: stop_session.sh does not stop it (its process pattern
does not match study_manager / uav_manager_profile).

Panels
  Session   - participant / block from calls/sequences.json, or a test block
              (runs tools/session_setup.py, so study.json + session.json are
              written exactly as from the command line); launch / stop the stack.
  Live      - /tmp/uav_dashboard_state.json (pilot) + /tmp/uav_portal_state.json
              (report portal): state, battery, condition, target, calls,
              reports, secondary tasks, takeovers, events.
  AI        - every agent decision of the current run (flight_<run>.jsonl):
              target, confidence, latency, reasoning, severity, full prompt and reply.
  Settings  - every study.json section except session, as a form. Saving keeps
              a time-stamped backup in logs/study_backups/. Most programs read
              study.json at launch: changes apply to the NEXT block.
  Tools     - fixed list of repo tools (no free command line).
  Notes     - per-block experimenter notes -> ~/uav_dataset/manager_notes.jsonl.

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
DATASET = os.path.expanduser(os.environ.get("UAV_DATASET", "~/uav_dataset"))
PKG = os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control")
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import study_config  # noqa: E402
import display_info  # noqa: E402
import questionnaire  # noqa: E402

PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "study_manager.html")
PPAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "participant.html")
SPAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "standby.html")
PMODE = "/tmp/uav_participant_mode.json"      # what the participant screen shows (set by the manager)
DASH_STATE = os.environ.get("UAV_DASH_STATE", "/tmp/uav_dashboard_state.json")
PORTAL_STATE = os.environ.get("UAV_PORTAL_STATE", "/tmp/uav_portal_state.json")
SEQ = os.path.join(REPO, "calls", "sequences.json")
SETS_DIR = os.path.join(REPO, "calls", "sets")
LOG_DIR = os.path.join(REPO, "logs")
BACKUPS = os.path.join(LOG_DIR, "study_backups")
NOTES = os.path.join(DATASET, "manager_notes.jsonl")
PORT = int(sys.argv[sys.argv.index("--port") + 1]) if "--port" in sys.argv else 8770

# Fixed tools: name -> (argv, background?). Nothing else can be run from the page.
CHECK_BUILD = "tools/check_build.py"
TOOLS = {
    "displays":     (["python3", "tools/displays.py"], False),
    "spawns_check": (["python3", "tools/make_spawns.py", "--check"], False),
    "make_tasks":   (["python3", "tools/make_tasks.py"], False),
    "sync":         (["python3", os.path.join(PKG, "study_config.py"), "--sync"], False),
    "check_build":  (["python3", "tools/check_build.py"], False),
    "llm_bench":    (["python3", "tools/llm_bench.py", "--models", "llama3", "--reps", "3"], True),
}
# Sections that need a regeneration step after a change (shown on the page).
REGEN = {"tasks": "Run Tools > make_tasks.py",
         "spawns": "Run make_spawns.py, then make_world.py <SET> for each set, then make_tasks.py (terminal)"}
LIVE_S = 5.0                 # pilot state younger than this = run is live
START_FILE = "/tmp/uav_start_signal"   # the waiting pilot starts when this exists (tools/launch_stack.sh / start_gate.py)
ROLES = {"portal": "Participant portal (report form)", "camera": "Camera view (projector)",
         "manager": "Study manager (experimenter)"}

_jobs = {}                   # tool name -> {"proc", "log", "started"}
_lock = threading.Lock()


def read_json(path, default=None):
    try:
        with open(path) as f:
            return json.load(f)
    except Exception:
        return default


def run_id_of(dash):
    rid = (dash or {}).get("run_id")
    if rid:
        return rid
    fs = sorted(glob.glob(os.path.join(DATASET, "flight_*.jsonl")))
    return os.path.basename(fs[-1])[7:-6] if fs else None


def jsonl(path, limit=None):
    out = []
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if line:
                    try:
                        out.append(json.loads(line))
                    except Exception:
                        pass
    except FileNotFoundError:
        return []
    return out[-limit:] if limit else out


# ---------------------------------------------------------------- live status
def status():
    dash = read_json(DASH_STATE, {}) or {}
    port = read_json(PORTAL_STATE, {}) or {}
    age = time.time() - dash.get("timestamp", 0) if dash else None
    if not dash:
        run = "no run"
    elif dash.get("block_ended"):
        run = "block ended"
    elif age is not None and age <= LIVE_S:
        run = "live"
    else:
        run = "stale"
    rid = run_id_of(dash)
    ev = jsonl(os.path.join(DATASET, f"events_{rid}.jsonl")) if rid else []
    takeovers = sum(1 for e in ev if str(e.get("event", "")).startswith("Takeover tone"))
    reclaims = sum(1 for e in ev if "took control" in str(e.get("event", "")))
    decisions = sum(1 for e in ev if str(e.get("event", "")).startswith("AI chose target"))
    sess = (study_config.load().get("session") or {}).get("block", {})
    stack = stack_running()
    if stack and run in ("no run", "stale") and not os.path.exists(START_FILE):
        run = "waiting for START"
    # Ben 23 Nov: no active run -> show nothing from the last run in the live panels
    active = stack or run in ("live", "block ended")
    if not active:
        run = "no run"
        dash, ev = {}, []
    return {"run": run, "stack": stack, "active": active, "state_age_s": None if age is None else round(age, 1), "run_id": rid,
            "grade": last_grade(),
            "grade_popup": _qwatch.get("grade_popup"),
            "live_grades": live_grades(rid) if active else None,
            "active_key": active_key(rid, dash, port) if active else None,
            "weather": weather_now(sess),
            "session": sess, "dash": {k: dash.get(k) for k in (
                "flight_time", "egle_state", "drone_state", "llm_running", "battery_pct", "condition_pct",
                "altitude_m", "speed_ms", "vspeed_ms", "switches",
                "nofly_zone", "battery_low", "battery_crit", "current_wp", "current_intent", "llm_wp_name",
                "llm_confidence", "spawned_calls", "signal_loss_count", "call_set", "block_ended")},
            "events": dash.get("event_log", [])[-14:],
            "portal": {"pending_tasks": port.get("pending_tasks", []), "reported_calls": port.get("reported_calls", []),
                       "editing": port.get("editing"), "focus": port.get("focus")},
            "counts": {"takeovers": takeovers, "reclaims": reclaims, "ai_decisions": decisions},
            "tasks": task_status(rid) if active else [], "jobs": {k: job_info(k) for k in list(_jobs)}}


_LIVE = {"key": None, "out": None}
_AKEY = {"rid": None, "calls": None, "keys": None}
REPORT_RADIUS_M = 150.0                       # same as report_portal.REPORT_RADIUS_M


def active_key(rid, dash, port):
    """Ben 25 Nov: answer key of the scene the participant's portal has active (the call
    locked while a report is open, else the nearest dispatched call within REPORT_RADIUS_M,
    as in report_portal.py). Manager only; never sent to the participant."""
    if not rid:
        return None
    try:
        if _AKEY["rid"] != rid or _AKEY["keys"] is None:
            import grade_reports as GR
            reps = GR.jl(os.path.join(DATASET, f"reports_{rid}.jsonl"))
            cfg = next((r for r in reps if r.get("type") == "config"), None)
            if cfg is None:
                return None
            mp = os.path.join(DATASET, f"meta_{rid}.json")
            truth = GR.truth_for(mp if os.path.exists(mp) else None, cfg.get("set_id"))
            keys = {}
            for r in GR.grade_reports([], truth, cfg["calls"]):
                spec = truth[r["call"]].get("scene_spec") or {}
                keys[r["call"]] = {"call": r["call"], "location": r["location"], "key": r["key"],
                                   "scene_name": spec.get("name"), "scene_spec": spec or None}
            _AKEY.update(rid=rid, calls={c["id"]: c for c in cfg["calls"]}, keys=keys)
        calls, keys = _AKEY["calls"], _AKEY["keys"]
        ed = str(port.get("editing") or "")
        pos = dash.get("position") or [0.0, 0.0, 0.0]
        sp = dash.get("spawned_calls")
        sp = set(sp) if isinstance(sp, list) else set(calls)
        best = None
        for cid, c in calls.items():
            if cid not in sp:
                continue
            d = ((c["n"] - pos[0]) ** 2 + (c["e"] - pos[1]) ** 2) ** 0.5
            if d <= REPORT_RADIUS_M and (best is None or d < best[1]):
                best = (cid, d)
        cid, locked = (ed[7:], True) if ed.startswith("report:") else ((best[0], False) if best else (None, False))
        if not cid or cid not in keys:
            return {"call": None}
        c = calls.get(cid) or {}
        d = ((c.get("n", 0) - pos[0]) ** 2 + (c.get("e", 0) - pos[1]) ** 2) ** 0.5
        return {**keys[cid], "locked": locked, "dist_m": round(d),
                "reported": cid in (port.get("reported_calls") or [])}
    except Exception as e:
        return {"error": f"{type(e).__name__}: {e}"}


def live_grades(rid):
    """Ben 24 Nov: grade each report of the running block as it comes in (in memory only;
    the official grades file is still written at Stop by grade_reports.py)."""
    if not rid:
        return None
    rp = os.path.join(DATASET, f"reports_{rid}.jsonl")
    if not os.path.exists(rp):
        return None
    key = (rid, os.path.getmtime(rp))
    if _LIVE["key"] == key:
        return _LIVE["out"]
    try:
        import grade_reports as GR
        reps = GR.jl(rp)
        cfg = next((r for r in reps if r.get("type") == "config"), None)
        if cfg is None:
            return None
        mp = os.path.join(DATASET, f"meta_{rid}.json")
        truth = GR.truth_for(mp if os.path.exists(mp) else None, cfg.get("set_id"))
        rows = []
        for r in GR.score_calls(GR.grade_reports(reps, truth, cfg["calls"])):
            if not r.get("reported"):
                continue
            ans, fld = r.get("answer") or {}, r.get("fields") or {}
            sc = r.get("fields_scored") or 0
            rows.append({"call": r["call"], "truth": r.get("truth_priority"), "answer_priority": ans.get("priority"),
                         "correct": r.get("fields_correct"), "scored": sc,
                         "points": round(r["points"], 2), "max": round(r["max_points"], 2),
                         "response_s": r.get("response_s"), "time_factor": r.get("time_factor"),
                         "wrong": [{"field": k, "answer": ans.get(k), "key": (r.get("key") or {}).get(k)}
                                   for k, ok in fld.items() if not ok],
                         "t_s": r.get("last_submit_s")})
        out = {"run_id": rid, "rows": rows, "points": round(sum(x["points"] for x in rows), 2)}
    except Exception as e:
        out = {"run_id": rid, "error": f"{type(e).__name__}: {e}", "rows": []}
    _LIVE.update(key=key, out=out)
    return out


def weather_now(sess):
    try:
        import call_sets
        import weather
        sid = (sess or {}).get("call_set")
        return weather.summary(call_sets.environment(sid)).get("text") if sid else None
    except Exception as e:
        return f"weather unavailable ({e})"


def grades_index():
    """Ben 24 Nov: every graded run (runs/<rid>/grades_<rid>.json) for the Grades page."""
    rows = []
    for f in sorted(glob.glob(os.path.join(DATASET, "runs", "*", "grades_*.json")), reverse=True):
        try:
            g = json.load(open(f))
        except Exception:
            continue
        ses, sm = g.get("session") or {}, g.get("summary") or {}
        who = ses.get("participant") or (f"TEST ({ses.get('test_of')})" if ses.get("test_of") else "TEST")
        rows.append({"run_id": g.get("run_id"), "who": who, "participant": ses.get("participant") or "TEST",
                     "block": ses.get("block"), "set_id": g.get("set_id"), "condition": ses.get("condition"),
                     "tau_s": ses.get("tau_s"), "test": bool(ses.get("test")) or not ses.get("participant"),
                     "score": sm.get("score"), "max": (g.get("score") or {}).get("max_without_penalties"),
                     "calls": f"{sm.get('calls_reported')}/{sm.get('calls')}"})
    return {"runs": rows}


def grade_detail(rid):
    if not rid or not re.fullmatch(r"\d{8}_\d{6}", rid):
        return {"error": "bad run id"}
    f = os.path.join(DATASET, "runs", rid, f"grades_{rid}.json")
    if not os.path.exists(f):
        return {"error": f"no grades for {rid} (the run is graded when it is stopped)"}
    g = json.load(open(f))
    specs = {}
    try:                                       # the scene each call actually had, from the run's own metadata
        m = json.load(open(os.path.join(DATASET, "runs", rid, f"meta_{rid}.json")))
        for c in ((m.get("call_set") or {}).get("content") or {}).get("calls", []):
            if c.get("scene_spec"):
                specs[c["call_id"]] = c["scene_spec"]
    except Exception:
        pass
    if not specs:
        try:
            pool = {x["id"]: x for x in json.load(open(os.path.join(REPO, "calls", "scenes.json")))["scenes"]}
            for r in g.get("reports", []):
                if r.get("scene") in pool:
                    specs[r["call"]] = pool[r["scene"]]
        except Exception:
            pass
    for r in g.get("reports", []):
        r["scene_spec"] = specs.get(r.get("call"))
    return g


def last_grade():
    """Ben 24 Nov: newest graded run (grades_<run>.json, written at Stop by grade_reports.py)."""
    import glob as _g
    fs = sorted(_g.glob(os.path.join(DATASET, "runs", "*", "grades_*.json")), key=os.path.getmtime)
    if not fs:
        return None
    try:
        g = json.load(open(fs[-1]))
    except Exception:
        return None
    sc, s, ses = g.get("score") or {}, g.get("summary") or {}, g.get("session") or {}
    return {"run_id": g.get("run_id"), "set_id": g.get("set_id"), "participant": ses.get("participant"),
            "block": ses.get("block"), "test": ses.get("test"), "score": sc.get("score"),
            "max": sc.get("max_without_penalties"), "parts": sc.get("parts"),
            "calls": f"{s.get('calls_reported')}/{s.get('calls')}", "missed": s.get("missed_p1_p2"),
            "fields": f"{s.get('fields_correct')}/{s.get('fields_scored_reported')}",
            "tasks": f"{s.get('tasks_correct')}/{s.get('tasks_shown')}", "survived": s.get("vehicle_survived"),
            "graded": os.path.getmtime(fs[-1])}


def task_status(rid):
    """Secondary tasks of this run from tasks_<run>.jsonl: id -> shown / answered / expired."""
    if not rid:
        return []
    st, order = {}, []
    for r in jsonl(os.path.join(DATASET, f"tasks_{rid}.jsonl")):
        t = r.get("task")
        if t is None:
            continue
        if t not in st:
            order.append(t)
        st[t] = r.get("type")
    return [{"id": t, "status": st[t]} for t in order]


def decisions(rid, limit=60):
    if not rid:
        return []
    out = []
    for r in jsonl(os.path.join(DATASET, f"flight_{rid}.jsonl"), limit):
        lo = r.get("llm_output") or {}
        meta = lo.get("llm_meta") or {}
        out.append({"id": r.get("id"), "flight_time": r.get("flight_time"),
                    "battery_pct": (r.get("input") or {}).get("battery_pct"),
                    "intent": lo.get("intent_name"), "target": lo.get("target_wp"),
                    "confidence": lo.get("confidence"), "latency_s": lo.get("response_time_seconds"),
                    "fallback": lo.get("fallback_used"), "source": lo.get("decision_source"),
                    "applied": lo.get("applied"), "reasoning": lo.get("reasoning"),
                    "severity": meta.get("severity"), "planner": meta.get("planner"),
                    "llm_s": meta.get("total_duration_s"), "prompt": meta.get("prompt"),
                    "response": meta.get("response")})
    return out


# ---------------------------------------------------------------- participant screen (Ben 24 Nov)
# Modes: waiting (rest screen), pre (Section A), block (questionnaire for one block: B always;
# C-E only if the AI took over), final (F, G), thanks. The participant page polls /api/participant/state.
_pm_lock = threading.Lock()


def pmode_get():
    return read_json(PMODE, None) or {"mode": "waiting", "token": 0}


def pmode_set(mode, **ctx):
    with _pm_lock:
        d = {"mode": mode, "token": int(time.time() * 1000), **ctx}
        with open(PMODE + ".tmp", "w") as f:
            json.dump(d, f)
        os.replace(PMODE + ".tmp", PMODE)
    if mode in ("pre", "block", "final"):        # questionnaire on screen: give the participant the mouse
        threading.Thread(target=focus_participant, args=("EGLe Participant Screen",), daemon=True).start()
    return d


def _block_ctx(rid=None):
    b = (study_config.load().get("session") or {}).get("block", {}) or {}
    rid = rid or run_id_of(read_json(DASH_STATE, {}) or {})
    n = questionnaire.takeover_count(rid)          # spec v3.0: sections C-E iff logged takeovers >= 1
    ai = n >= 1
    return {"participant": b.get("participant") or "TEST", "block": b.get("block"), "condition": b.get("condition"),
            "tau_s": b.get("tau_s"), "call_set": b.get("call_set"), "run_id": rid, "ai_took_over": ai,
            "takeovers": n, "kind": "block_ai" if ai else "block_noai",
            "rule": f"sections C-E {'shown' if ai else 'skipped'}: logged takeover cues = {n} (shown when >= 1)"}


def participant_state():
    m = pmode_get()
    # spec v3.0: nothing on the participant screen may reveal tau, the condition or takeovers
    out = {k: v for k, v in m.items() if k not in ("condition", "tau_s", "takeovers", "rule", "ai_took_over", "kind")}
    if m["mode"] == "pre":
        out["sections"] = [x for x in questionnaire.page("pre") if x["id"] in _pre_todo(m.get("participant"))]
    elif m["mode"] == "block":
        out["sections"] = questionnaire.page(m.get("kind", "block_ai"))
        n = sum(1 for r in (read_json(SEQ, {}) or {}).get("sequences", {}).get(str(_seq_of(m.get("participant"))), [])
                if r.get("block", 0) > 0)                    # training (block 0) is not counted
        out["heading"] = (f"Block {m.get('block')} of {n}" if m.get("block") and n else
                          "Questions about the practice block" if m.get("block") == 0 else "Questions about the block you just flew")
        # NASA-TLX definitions open by default the first time (after the practice block)
        out["first_tlx"] = not questionnaire.done(m.get("participant")).get("blocks")
    elif m["mode"] == "final":
        out["sections"] = questionnaire.page("final")
    return out


def _pre_todo(pid):
    """Ben 24 Nov: background sections this participant has not answered yet (all if none)."""
    have = questionnaire.done(pid).get("pre_sections") or []
    todo = [x for x in questionnaire.PAGES["pre"] if x not in have]
    return todo or list(questionnaire.PAGES["pre"])


def _seq_of(pid):
    return ((read_json(SEQ, {}) or {}).get("participant_assignment") or {}).get(pid)


def _run_for(pid, block):
    """Newest archived run whose session is this participant and block (grades_<run>.json, written at Stop)."""
    for f in sorted(glob.glob(os.path.join(DATASET, "runs", "*", "grades_*.json")), reverse=True):
        try:
            ses = json.load(open(f)).get("session") or {}
        except Exception:
            continue
        if ses.get("participant") == pid and str(ses.get("block")) == str(block) and not ses.get("test"):
            return os.path.basename(os.path.dirname(f))
    return None


def participant_mode(body):
    mode = body.get("mode")
    b = (study_config.load().get("session") or {}).get("block", {}) or {}
    pid = b.get("participant") or "TEST"
    if mode == "block":
        # Ben 24 Nov: "Last block" by hand only uses the newest archived run of THIS participant and
        # block (never "whatever ran last"), so answers cannot be attached to the wrong run.
        if b.get("participant"):
            rid = _run_for(b.get("participant"), b.get("block"))
            if not rid:
                return {"ok": False, "out": f"No archived run found for {b.get('participant')} block {b.get('block')}: "
                                            "nothing sent. Select the block that was flown, or stop the run first."}
            return {"ok": True, "out": f"Participant screen: questionnaire for {b.get('participant')} block "
                                       f"{b.get('block')} (run {rid}).", "state": pmode_set("block", **_block_ctx(rid))}
        return {"ok": True, "out": "Participant screen: questionnaire for the last block.", "state": pmode_set("block", **_block_ctx())}
    if mode in ("pre", "final", "waiting", "thanks"):
        return {"ok": True, "out": f"Participant screen: {mode}.", "state": pmode_set(mode, participant=pid)}
    return {"ok": False, "out": f"unknown mode {mode}"}


def participant_submit(body):
    m = pmode_get()
    if body.get("token") != m.get("token"):
        return {"ok": False, "out": "This page was replaced by the researcher; answers not saved."}
    kind = {"pre": "pre", "final": "final"}.get(m["mode"], m.get("kind"))
    rec = {k: m.get(k) for k in ("participant", "block", "condition", "tau_s", "call_set", "run_id", "ai_took_over",
                                 "takeovers", "rule")}
    ans = body.get("answers") or {}
    sk = list(body.get("skipped") or body.get("unanswered") or [])
    secs = _pre_todo(m.get("participant")) if kind == "pre" else questionnaire.PAGES.get(kind, [])
    for sid in secs:                               # skipped and unanswered items stored as null
        for it in questionnaire.SECTIONS[sid]["items"]:
            ans.setdefault(it["id"], None)
    rec.update({"kind": kind, "answers": ans, "skipped": sk, "sections": secs, "screens": body.get("screens") or [],
                "seconds": body.get("seconds"), "unanswered": sk})
    questionnaire.save(rec)
    try:                                   # Ben 24 Nov: CSVs refreshed after every answer (no manual export)
        questionnaire.export()
    except Exception:
        pass
    pmode_set("thanks" if m["mode"] == "final" else "waiting", participant=m.get("participant"))
    return {"ok": True}


def participant_summary():
    b = (study_config.load().get("session") or {}).get("block", {}) or {}
    pid = b.get("participant") or "TEST"
    return {"participant": pid, "mode": pmode_get().get("mode"), "done": questionnaire.done(pid)}


_was_active = [None]
_qwatch = {"stack": None, "pending_since": None, "shown_rids": set(), "grade_popup": None}


def _watch():
    """Ben 24 Nov (fix): show the block questionnaire only after the pilot script has STOPPED
    (stack running -> not running), and only for the run that was actually flown: for a
    participant the newest archived run of THIS participant and block (written at Stop);
    for a test session the run in the live state. Never twice for the same run. (Before:
    any active -> inactive change, e.g. Launch clearing the old live state, could show the
    next block's questionnaire with the previous block's run.)"""
    while True:
        try:
            st = status()
            stack = bool(st["stack"])
            ses = st["session"] or {}
            pid = ses.get("participant")
            if _qwatch["stack"] is True and not stack:
                _qwatch["pending_since"] = time.time()          # pilot stopped: wait for its archive
            elif _qwatch["stack"] is False and stack:
                _qwatch["pending_since"] = None
                pmode_set("waiting", participant=pid or "TEST")
            _qwatch["stack"] = stack
            ps = _qwatch["pending_since"]
            if ps is not None and not stack:
                rid = _run_for(pid, ses.get("block")) if pid else st["run_id"]
                if rid and pid:                                  # must be the run archived by THIS stop
                    g = os.path.join(DATASET, "runs", rid, f"grades_{rid}.json")
                    if not os.path.exists(g) or os.path.getmtime(g) < ps - 15:
                        rid = None
                if rid and rid not in _qwatch["shown_rids"]:
                    _qwatch["shown_rids"].add(rid)
                    _qwatch["pending_since"] = None
                    pmode_set("block", **_block_ctx(rid))
                    # Ben 24 Nov: the run's grade report opens on the manager screen at the same time
                    _qwatch["grade_popup"] = {"run_id": rid, "t": time.time()}
                elif time.time() - ps > 90:                     # no archive appeared: leave it to "Last block"
                    _qwatch["pending_since"] = None
        except Exception:
            pass
        time.sleep(1.0)


# ---------------------------------------------------------------- session
def participants():
    d = read_json(SEQ, {}) or {}
    seqs = d.get("sequences", {})
    pa = d.get("participant_assignment", {})
    return {"participants": {p: {"sequence": s, "blocks": seqs.get(str(s), [])} for p, s in sorted(pa.items())},
            "sets": sorted(os.path.basename(p)[:-5] for p in glob.glob(os.path.join(SETS_DIR, "*.json"))),
            "tau_levels": ((study_config.load().get("session") or {}).get("tau_levels_s") or [])}


def session_set(body):
    if body.get("test") and body.get("participant") and body.get("block") is not None:     # Ben 24 Nov: a participant's block, logged as TEST
        args = ["--test-as", str(body["participant"]).upper(), str(int(body["block"]))]
    elif body.get("test"):
        args = ["--test", str(body["call_set"]), "control" if body.get("tau") in (None, "", "control") else str(body["tau"])]
    else:
        args = [str(body["participant"]).upper(), str(int(body["block"]))]
    if status()["run"] == "live":
        return {"ok": False, "out": "A run is live: stop it before changing the session."}
    return run(["python3", "tools/session_setup.py"] + args)


def run(argv, timeout=120):
    try:
        p = subprocess.run(argv, cwd=REPO, capture_output=True, text=True, timeout=timeout)
        return {"ok": p.returncode == 0, "out": (p.stdout + p.stderr)[-6000:]}
    except Exception as e:
        return {"ok": False, "out": str(e)}


# ---------------------------------------------------------------- pointer / controller / exit (Ben 24 Nov)
def focus_participant(title):
    """Put the mouse pointer in the middle of the participant monitor and raise the window
    with this title, so the participant can use mouse and keyboard straight away
    (X11 has one shared pointer). Needs xdotool (sudo apt install xdotool); wmctrl optional."""
    try:
        g = subprocess.run(["python3", os.path.join(REPO, "tools", "displays.py"), "geom", "portal"],
                           capture_output=True, text=True, timeout=5).stdout.split()
        x, y, w, h = (int(v) for v in g[:4])
    except Exception:
        return "participant monitor not found"
    msg = []
    if shutil.which("wmctrl"):
        subprocess.run(["wmctrl", "-a", title], capture_output=True)
    if shutil.which("xdotool"):
        subprocess.run(["xdotool", "mousemove", str(x + w // 2), str(y + h // 2)], capture_output=True)
        if not shutil.which("wmctrl"):
            subprocess.run(["xdotool", "search", "--name", title, "windowactivate"], capture_output=True)
    else:
        msg.append("xdotool missing: sudo apt install xdotool")
    return "; ".join(msg) or "pointer moved to the participant monitor"


CONTROLLERS = {"auto": "Auto (InterLink if plugged in, else Xbox)", "interlink": "Spektrum InterLink DX",
               "xbox": "Xbox", "xbox_legacy": "Xbox (legacy code, with Back-hold stop)"}


def controllers_get():
    found = []
    try:
        for blk in open("/proc/bus/input/devices").read().split("\n\n"):
            if "js" in blk:
                m = re.search(r'N: Name="([^"]+)"', blk)
                if m:
                    found.append(m.group(1))
    except Exception:
        pass
    prof = (study_config.load().get("controls") or {}).get("profile", "auto")
    return {"profile": prof, "options": CONTROLLERS, "connected": found}


def controllers_set(body):
    p = body.get("profile")
    if p not in CONTROLLERS:
        return {"ok": False, "out": f"unknown profile {p}"}
    cfg = study_config.load()
    cfg.setdefault("controls", {})["profile"] = p
    study_config.save(cfg)
    return {"ok": True, "out": f"Controller: {CONTROLLERS[p]}. Applies at the next Launch."}


# ---------------------------------------------------------------- action log (Ben 24 Nov)
ACTION_LOG = os.path.join(os.path.expanduser(os.environ.get("UAV_DATASET", "~/uav_dataset")), "manager_log.jsonl")
NO_BODY = ("/api/participant/submit",)          # questionnaire answers are saved by questionnaire.py


def log_action(path, body, result):
    """Every POST to the manager (button, setting, participant-screen change) with its reply.
    tools/archive_run.py copies the lines around each run into manager_<run>.jsonl."""
    try:
        from log_time import stamped
    except Exception:
        def stamped(r):
            return dict({"wall": time.time(), "mono_ns": time.monotonic_ns()}, **r)
    try:
        b = "(not logged: saved by questionnaire.py)" if path in NO_BODY else body
        txt = json.dumps(b)
        rec = {"action": path, "body": b if len(txt) <= 4000 else txt[:4000] + "...(truncated)"}
        if isinstance(result, dict):
            rec["ok"] = result.get("ok")
            rec["out"] = str(result.get("out") or result.get("text") or "")[:600]
        with open(ACTION_LOG, "a") as f:
            f.write(json.dumps(stamped(rec)) + "\n")
    except Exception:
        pass


def _pids_matching(pattern):
    """PIDs whose command line matches pattern (regex), read from /proc. Never this process or
    its parents, so a shell running the kill can never kill itself half-way (Ben 24 Nov: Exit
    only showed the pop-up - the old bash -c script matched its own pkill pattern and died)."""
    rx, skip, out = re.compile(pattern), set(), []
    pid = os.getpid()
    while pid > 1:                                   # this process and its ancestors
        skip.add(pid)
        try:
            pid = int(open(f"/proc/{pid}/stat").read().rsplit(")", 1)[1].split()[1])
        except Exception:
            break
    for d in os.listdir("/proc"):
        if not d.isdigit() or int(d) in skip:
            continue
        try:
            cmd = open(f"/proc/{d}/cmdline", "rb").read().replace(b"\0", b" ").decode(errors="replace")
        except Exception:
            continue
        if cmd and rx.search(cmd):
            out.append(int(d))
    return out


def _kill(pattern, sig=15):
    import signal
    n = 0
    for pid in _pids_matching(pattern):
        try:
            os.kill(pid, sig)
            n += 1
        except Exception:
            pass
    return n


def exit_all():
    """Exit button: stop a running session cleanly, then close every study window and the manager."""
    def worker():
        log = open(os.path.join(LOG_DIR, "manager_exit.log"), "w")
        time.sleep(1.0)                              # let the reply reach the page
        if stack_running():
            log.write("run active: stop_session.sh\n"); log.flush()
            try:
                subprocess.run(["bash", os.path.join(REPO, "tools", "stop_session.sh")], cwd=REPO,
                               stdout=log, stderr=subprocess.STDOUT, timeout=120)
            except Exception as e:
                log.write(f"stop_session: {e}\n")
        n = _kill(r"uav_participant_profile|uav_standby_profile|uav_manager_profile|uav_editor_profile|"
                  r"tools/scenario_editor\.py|start_gate\.py")
        log.write(f"closed {n} window/editor processes\n"); log.flush()
        time.sleep(1.5)
        _kill(r"uav_participant_profile|uav_standby_profile|uav_manager_profile|uav_editor_profile", 9)
        log.write("manager exits\n"); log.close()
        os._exit(0)
    threading.Thread(target=worker, daemon=True).start()
    return {"ok": True, "out": "Closing the study (run stopped first if one was active)."}


def open_editor():
    """Scenario editor button (Ben 24 Nov): starts the editor server if needed and opens its window."""
    sh = os.path.join(REPO, "tools", "start_scenario_editor.sh")
    if not os.path.exists(sh):
        return {"ok": False, "out": "tools/start_scenario_editor.sh not found"}
    subprocess.Popen(["bash", sh], cwd=REPO, start_new_session=True,
                     stdout=open(os.path.join(LOG_DIR, "editor_open.log"), "w"), stderr=subprocess.STDOUT)
    note = " A block is running: worlds you build now apply from the next Launch." if stack_running() else ""
    return {"ok": True, "out": "Opening the scenario editor (http://127.0.0.1:8771/)." + note}


def stack_running():
    """Is the pilot script running? Reads /proc directly (Ben 23 Nov: pgrep -f matched a
    second, concurrent pgrep whose own command line contained the pattern -> status flicker)."""
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            with open(f"/proc/{d}/cmdline", "rb") as f:
                argv = f.read().split(b"\0")
        except Exception:
            continue
        if argv and b"python" in os.path.basename(argv[0]) and any(a.endswith(b"autonomous_uav_stage5.py") for a in argv[1:]):
            return True
    return False


def start():
    if not stack_running():
        return {"ok": False, "out": "The simulator is not running: Launch first."}
    if os.path.exists(START_FILE):
        return {"ok": False, "out": "Already started."}
    open(START_FILE, "a").close()
    f = focus_participant("EGLe Operator Station")
    return {"ok": True, "out": f"START sent: the drone arms and takes off. ({f})"}


def next_block():
    b = (study_config.load().get("session") or {}).get("block", {})
    if not b.get("participant") or b.get("block") is None:
        return {"ok": False, "out": "No participant block set (test block?)."}
    return session_set({"participant": b["participant"], "block": int(b["block"]) + 1})


def displays_get():
    mons = display_info.monitors()
    cfg = {k: v for k, v in (study_config.load().get("displays") or {}).items() if not k.startswith("_")}
    try:
        import displays as _d                      # tools/displays.py resolves numbers / names / leftN
        resolved = {r: (_d.find(r) or {}).get("name") for r in ROLES}
    except Exception:
        resolved = {r: (cfg.get(r) if isinstance(cfg.get(r), str) else None) for r in ROLES}
    return {"monitors": mons, "roles": ROLES, "config": cfg, "resolved": resolved}


def displays_set(body):
    roles = body.get("roles") or {}
    conns = {m["connector"] for m in display_info.monitors()}
    bad = [f"{r}: {c}" for r, c in roles.items() if r not in ROLES or c not in conns]
    if bad:
        return {"ok": False, "out": "Unknown role or screen: " + ", ".join(bad)}
    cfg = study_config.load()
    os.makedirs(BACKUPS, exist_ok=True)
    shutil.copy2(study_config.PATH, os.path.join(BACKUPS, f"study_{datetime.now():%Y%m%d_%H%M%S}.json"))
    d = cfg.setdefault("displays", {})
    d.update(roles)
    d["_by"] = "Set in the study manager by connector name (Ubuntu display numbers: tools/display_info.py)."
    study_config.save(cfg)
    r = apply_displays()
    return {"ok": True, "out": "Saved. " + r["out"]}


# Windows per role, by title (pages' <title> / pygame caption), moved by "Apply" (Ben 24 Nov)
ROLE_WINDOWS = {"manager": ["EGLe Study Manager", "EGLe Scenario Editor"],
                "portal": ["EGLe Participant Screen", "EGLe Operator Station"],
                "camera": ["EGLe Projector Standby", "EGLe Camera"]}


def apply_displays():
    """Move every open study window to its role's screen now (tools/place_window.sh), so a
    display change needs no relaunch."""
    try:
        listing = subprocess.run(["wmctrl", "-l"], capture_output=True, text=True, timeout=5).stdout
    except Exception:
        listing = None
    moved, missing = [], []
    for role, titles in ROLE_WINDOWS.items():
        for t in titles:
            if listing is not None and t not in listing:
                continue
            subprocess.Popen(["bash", os.path.join(REPO, "tools", "place_window.sh"), t, role], cwd=REPO,
                             start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            moved.append(f"{t} -> {role}")
    note = "" if listing is not None else " (wmctrl not installed: sudo apt install wmctrl; windows not checked first)"
    return {"ok": True, "out": ("Moving: " + "; ".join(moved) if moved else "No study windows open to move.") + note}


def identify():
    mons = display_info.monitors()
    subprocess.Popen(["python3", os.path.join(REPO, "tools", "identify_displays.py")], cwd=REPO,
                     start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    lines = [f'  {m["ubuntu_n"]}: {m["connector"]} {m["model"]} {m["w"]}x{m["h"]}+{m["x"]}+{m["y"]}' for m in mons]
    note = ("" if len(mons) >= 4 else
            f"\nOnly {len(mons)} screen(s) are active in the desktop. A screen that is mirrored, off or was "
            "switched on after login may be missing: open Ubuntu Settings > Displays, set it to 'Join', then "
            "press Identify again (and Save displays if the numbers changed).")
    return {"ok": True, "out": f"Showing the number on every screen for 6 s. The desktop reports {len(mons)} screen(s):\n"
                               + "\n".join(lines) + note}


def launch_preview():
    """What 'Launch' will start (Ben 24 Nov), shown for confirmation."""
    cfg = study_config.load()
    b = (cfg.get("session") or {}).get("block") or {}
    sid = b.get("call_set")
    lines = [f"Participant: {b.get('participant') or 'TEST (no participant)'}"
             + (f"   block {b.get('block')}" if b.get("block") else ""),
             f"Condition: {b.get('condition') or '-'}   tau: {'control' if b.get('tau_s') is None else str(b.get('tau_s')) + ' s'}",
             f"Call set: {sid or '- (none: legacy scenario.json)'}"]
    warn = []
    if sid:
        sp = os.path.join(REPO, "calls", "sets", f"{sid}.json")
        wp = os.path.join(REPO, "worlds", f"egle_{sid}.sdf")
        try:
            cs = json.load(open(sp))
            env = cs.get("environment") or {}
            lines.append(f"  {len(cs.get('calls', []))} calls; weather: "
                         + (f"{env.get('time_of_day', 'night')}, brightness {env.get('brightness', '-')}%, "
                            f"rain {env.get('rain', '-')}, wind {env.get('wind_ms', 0)} m/s" if env else "old look (night, rain)"))
        except Exception as e:
            warn.append(f"call set file unreadable: {e}")
        try:                                   # Ben 24 Nov: Launch rebuilds a stale world itself
            import ensure_world
            need, why = ensure_world.stale(sid)
        except Exception as e:
            need, why = False, f"world check failed: {e}"
        if os.path.exists(wp):
            lines.append(f"  world built {(time.time() - os.path.getmtime(wp)) / 3600:.1f} h ago")
        if need:
            lines.append(f"  world will be rebuilt at Launch ({why})")
    prof = (cfg.get("controls") or {}).get("profile", "auto")
    lines.append(f"Controller: {CONTROLLERS.get(prof, prof)}")
    try:
        import displays as _d
        lines.append("Screens: " + ", ".join(f"{lab.split(' (')[0]} -> {(_d.find(r) or {}).get('name') or 'NOT CONNECTED'}"
                                             for r, lab in ROLES.items()))
    except Exception:
        pass
    if stack_running():
        warn.append("a run is already live")
    return {"ok": True, "text": "\n".join(lines), "warnings": warn}


def launch():
    if status()["run"] == "live":
        return {"ok": False, "out": "A run is already live."}
    os.makedirs(LOG_DIR, exist_ok=True)
    cmd = f'cd "{REPO}" && bash tools/launch_stack.sh; echo; echo "Launcher finished - this window can be closed."; exec bash'
    try:
        subprocess.Popen(["gnome-terminal", "--window", "--title=Launcher (study manager)", "--", "bash", "-c", cmd],
                         cwd=REPO, start_new_session=True)
        return {"ok": True, "out": "Launcher started in a new terminal window (tools/launch_stack.sh with the session above)."}
    except Exception as e:
        return {"ok": False, "out": f"Could not open gnome-terminal: {e}"}


def stop():
    return start_job("stop_session", ["bash", "tools/stop_session.sh"])


# ---------------------------------------------------------------- tools (background jobs)
def start_job(name, argv):
    with _lock:
        j = _jobs.get(name)
        if j and j["proc"].poll() is None:
            return {"ok": False, "out": f"{name} is already running."}
        os.makedirs(LOG_DIR, exist_ok=True)
        log = os.path.join(LOG_DIR, f"manager_{name}.log")
        f = open(log, "w")
        proc = subprocess.Popen(argv, cwd=REPO, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        _jobs[name] = {"proc": proc, "log": log, "started": time.time()}
    return {"ok": True, "out": f"{name} started (log: {log})."}


def job_info(name):
    j = _jobs.get(name)
    if not j:
        return None
    rc = j["proc"].poll()
    try:
        with open(j["log"]) as f:
            tail = f.read()[-4000:]
    except Exception:
        tail = ""
    return {"running": rc is None, "rc": rc, "elapsed_s": round(time.time() - j["started"]), "log": tail}


def tool(name):
    if name not in TOOLS:
        return {"ok": False, "out": f"unknown tool {name}"}
    argv, bg = TOOLS[name]
    if not os.path.exists(os.path.join(REPO, argv[1])) and not os.path.isabs(argv[1]):
        return {"ok": False, "out": f"{argv[1]} not found in the repo"}
    return start_job(name, argv) if bg else run(argv)


# ---------------------------------------------------------------- settings
def _check(old, new, path="", loose=False):
    """new must keep old's structure and types; returns list of errors.
    loose (displays): a monitor may be a number or a name ("HDMI-1", "left2")."""
    errs = []
    if isinstance(old, dict):
        if not isinstance(new, dict):
            return [f"{path or 'section'}: must be an object"]
        for k, v in old.items():
            if k.startswith("_"):
                continue
            if k not in new:
                errs.append(f"{path}{k}: missing")
            else:
                errs += _check(v, new[k], f"{path}{k}.", loose)
        return errs
    if isinstance(old, bool):
        return [] if isinstance(new, bool) else [f"{path[:-1]}: must be true/false"]
    if isinstance(old, (int, float)):
        if loose and isinstance(new, str) and new.strip():
            return []
        return [] if isinstance(new, (int, float)) and not isinstance(new, bool) else [f"{path[:-1]}: must be a number"]
    if isinstance(old, list):
        if not isinstance(new, list) or len(new) != len(old):
            return [f"{path[:-1]}: must be a list of {len(old)}"]
        return [e for o, n in zip(old, new) for e in _check(o, n, path)]
    if old is None:
        return []
    return [] if isinstance(new, (str, int, float)) else [f"{path[:-1]}: must be text"]


def _merge(old, new):
    """Copy values of new into old, keeping old's '_' notes."""
    if isinstance(old, dict) and isinstance(new, dict):
        for k, v in new.items():
            if k.startswith("_"):
                continue
            old[k] = _merge(old.get(k), v) if isinstance(old.get(k), dict) else v
        return old
    return new


def save_section(body):
    name = body.get("section")
    cfg = study_config.load()
    if name in ("session", "displays", "tasks", "spawns") or name not in cfg or not isinstance(cfg[name], dict):
        return {"ok": False, "out": f"section {name!r} cannot be edited here"}
    errs = _check(cfg[name], body.get("values"), loose=(name == "displays"))
    if errs:
        return {"ok": False, "out": "Not saved:\n" + "\n".join(errs[:20])}
    os.makedirs(BACKUPS, exist_ok=True)
    bk = os.path.join(BACKUPS, f"study_{datetime.now():%Y%m%d_%H%M%S}.json")
    shutil.copy2(study_config.PATH, bk)
    cfg[name] = _merge(cfg[name], body["values"])
    study_config.save(cfg)
    note = (" Applies to the next block (programs read study.json at launch)." if status()["run"] == "live" else "")
    extra = f" Next: {REGEN[name]}." if name in REGEN else ""
    return {"ok": True, "out": f"Saved {name} (backup {os.path.basename(bk)}).{note}{extra}"}


# ---------------------------------------------------------------- notes
def add_note(body):
    text = str(body.get("text", "")).strip()
    if not text:
        return {"ok": False, "out": "empty note"}
    st = status()
    rec = {"wall": time.time(), "wall_iso": datetime.now().isoformat(timespec="seconds"), "run_id": st["run_id"],
           "session": st["session"], "flight_time": st["dash"].get("flight_time"), "text": text}
    os.makedirs(DATASET, exist_ok=True)
    with open(NOTES, "a") as f:
        f.write(json.dumps(rec) + "\n")
    return {"ok": True, "out": "Note saved."}


def notes():
    return jsonl(NOTES, 30)


# ---------------------------------------------------------------- HTTP
class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, obj, code=200, ctype="application/json"):
        act = getattr(self, "_act", None)
        if act is not None:                         # Ben 24 Nov: log every manager action
            self._act = None
            log_action(act[0], act[1], obj)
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
                with open(PAGE, "rb") as f:
                    return self._send(f.read(), ctype="text/html; charset=utf-8")
            if p == "/participant":
                with open(PPAGE, "rb") as f:
                    return self._send(f.read(), ctype="text/html; charset=utf-8")
            if p == "/grades":                      # Ben 24 Nov: per-participant grade reports
                with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "grades.html"), "rb") as f:
                    return self._send(f.read(), ctype="text/html; charset=utf-8")
            if p == "/api/grades":
                return self._send(grades_index())
            if p == "/api/grade":
                from urllib.parse import parse_qs, urlparse
                return self._send(grade_detail((parse_qs(urlparse(self.path).query).get("run") or [""])[0]))
            if p == "/standby":
                with open(SPAGE, "rb") as f:
                    return self._send(f.read(), ctype="text/html; charset=utf-8")
            if p == "/api/participant/state":
                return self._send(participant_state())
            if p == "/api/participant/summary":
                return self._send(participant_summary())
            if p == "/api/standby":
                st = status()
                return self._send({"active": st["active"], "run": st["run"]})
            if p == "/api/status":
                return self._send(status())
            if p == "/api/decisions":
                return self._send(decisions(run_id_of(read_json(DASH_STATE, {}) or {})))
            if p == "/api/participants":
                return self._send(participants())
            if p == "/api/config":
                return self._send({"config": study_config.load(), "regen": REGEN, "path": study_config.PATH})
            if p == "/api/displays":
                return self._send(displays_get())
            if p == "/api/launch_preview":
                return self._send(launch_preview())
            if p == "/api/controller":
                return self._send(controllers_get())
            if p == "/api/notes":
                return self._send(notes())
            m = re.match(r"^/api/job/(\w+)$", p)
            if m:
                return self._send(job_info(m.group(1)) or {})
            self._send({"error": "not found"}, 404)
        except Exception as e:
            self._send({"ok": False, "out": f"server error: {e}"}, 500)

    def do_POST(self):
        p = self.path.split("?")[0]
        try:
            n = int(self.headers.get("Content-Length", 0))
            body = json.loads(self.rfile.read(n) or b"{}")
            self._act = (p, body)
            if p == "/api/session":
                return self._send(session_set(body))
            if p == "/api/launch":
                return self._send(launch())
            if p == "/api/controller":
                return self._send(controllers_set(body))
            if p == "/api/editor":
                return self._send(open_editor())
            if p == "/api/exit":
                return self._send(exit_all())
            if p == "/api/focus":                     # manager button or controller I button (N14)
                t = body.get("title") or ("EGLe Operator Station" if stack_running() else "EGLe Participant Screen")
                return self._send({"ok": True, "out": focus_participant(t)})
            if p == "/api/participant/mode":
                return self._send(participant_mode(body))
            if p == "/api/participant/submit":
                return self._send(participant_submit(body))
            if p == "/api/q_export":
                fb, fp, nb, npp = questionnaire.export()
                return self._send({"ok": True, "out": f"{nb} block rows -> {fb}\n{npp} participants -> {fp}"})
            if p == "/api/start":
                return self._send(start())
            if p == "/api/next":
                return self._send(next_block())
            if p == "/api/displays":
                return self._send(displays_set(body))
            if p == "/api/apply_displays":
                return self._send(apply_displays())
            if p == "/api/identify":
                return self._send(identify())
            if p == "/api/stop":
                return self._send(stop())
            if p == "/api/config":
                return self._send(save_section(body))
            if p == "/api/tool":
                return self._send(tool(str(body.get("name"))))
            if p == "/api/note":
                return self._send(add_note(body))
            self._send({"error": "not found"}, 404)
        except Exception as e:
            self._send({"ok": False, "out": f"server error: {e}"}, 500)


def main():
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), H)
    threading.Thread(target=_watch, daemon=True).start()
    print(f"[manager] study manager on http://127.0.0.1:{PORT}/  (repo {REPO}, data {DATASET})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()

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
            "session": sess, "dash": {k: dash.get(k) for k in (
                "flight_time", "egle_state", "drone_state", "llm_running", "battery_pct", "condition_pct",
                "nofly_zone", "battery_low", "battery_crit", "current_wp", "current_intent", "llm_wp_name",
                "llm_confidence", "spawned_calls", "signal_loss_count", "call_set", "block_ended")},
            "events": dash.get("event_log", [])[-14:],
            "portal": {"pending_tasks": port.get("pending_tasks", []), "reported_calls": port.get("reported_calls", []),
                       "editing": port.get("editing"), "focus": port.get("focus")},
            "counts": {"takeovers": takeovers, "reclaims": reclaims, "ai_decisions": decisions},
            "tasks": task_status(rid) if active else [], "jobs": {k: job_info(k) for k in list(_jobs)}}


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
    ai = questionnaire.ai_took_over(rid)
    return {"participant": b.get("participant") or "TEST", "block": b.get("block"), "condition": b.get("condition"),
            "tau_s": b.get("tau_s"), "call_set": b.get("call_set"), "run_id": rid, "ai_took_over": ai,
            "kind": "block_ai" if ai else "block_noai"}


def participant_state():
    m = pmode_get()
    out = dict(m)
    if m["mode"] == "pre":
        out["sections"] = questionnaire.page("pre")
    elif m["mode"] == "block":
        out["sections"] = questionnaire.page(m.get("kind", "block_ai"))
        n = len((read_json(SEQ, {}) or {}).get("sequences", {}).get(str(_seq_of(m.get("participant"))), []))
        out["heading"] = (f"Block {m.get('block')} of {n}" if m.get("block") and n else "Questions about the block you just flew")
    elif m["mode"] == "final":
        out["sections"] = questionnaire.page("final")
    return out


def _seq_of(pid):
    return ((read_json(SEQ, {}) or {}).get("participant_assignment") or {}).get(pid)


def participant_mode(body):
    mode = body.get("mode")
    b = (study_config.load().get("session") or {}).get("block", {}) or {}
    pid = b.get("participant") or "TEST"
    if mode == "block":
        return {"ok": True, "out": "Participant screen: questionnaire for the last block.", "state": pmode_set("block", **_block_ctx())}
    if mode in ("pre", "final", "waiting", "thanks"):
        return {"ok": True, "out": f"Participant screen: {mode}.", "state": pmode_set(mode, participant=pid)}
    return {"ok": False, "out": f"unknown mode {mode}"}


def participant_submit(body):
    m = pmode_get()
    if body.get("token") != m.get("token"):
        return {"ok": False, "out": "This page was replaced by the researcher; answers not saved."}
    kind = {"pre": "pre", "final": "final"}.get(m["mode"], m.get("kind"))
    rec = {k: m.get(k) for k in ("participant", "block", "condition", "tau_s", "call_set", "run_id", "ai_took_over")}
    rec.update({"kind": kind, "answers": body.get("answers") or {}, "seconds": body.get("seconds"),
                "unanswered": body.get("unanswered", [])})
    questionnaire.save(rec)
    pmode_set("thanks" if m["mode"] == "final" else "waiting", participant=m.get("participant"))
    return {"ok": True}


def participant_summary():
    b = (study_config.load().get("session") or {}).get("block", {}) or {}
    pid = b.get("participant") or "TEST"
    return {"participant": pid, "mode": pmode_get().get("mode"), "done": questionnaire.done(pid)}


_was_active = [None]


def _watch():
    """Run ended (active -> inactive): show that block's questionnaire on the participant screen."""
    while True:
        try:
            st = status()
            act, rid = st["active"], st["run_id"]
            if _was_active[0] is True and not act and rid:
                pmode_set("block", **_block_ctx(rid))
            elif _was_active[0] is False and act:
                pmode_set("waiting", participant=(st["session"] or {}).get("participant") or "TEST")
            _was_active[0] = act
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
    if body.get("test"):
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


def exit_all():
    """Exit button: stop a running session cleanly, then close every study window and the manager."""
    script = (f'sleep 1; if pgrep -f "python3 .*autonomous_uav_stage5.py" > /dev/null; then bash "{REPO}/tools/stop_session.sh"; fi; '
              'pkill -f "uav_participant_profile|uav_standby_profile|uav_manager_profile|scenario_editor.py|uav_editor_profile"; '
              'sleep 1; pkill -f "tools/study_manager.py"')
    subprocess.Popen(["bash", "-c", script], cwd=REPO, start_new_session=True,
                     stdout=open(os.path.join(LOG_DIR, "manager_exit.log"), "w"), stderr=subprocess.STDOUT)
    return {"ok": True, "out": "Closing the study (run stopped first if one was active)."}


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
    if not b.get("participant") or not b.get("block"):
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
    return {"ok": True, "out": "Saved. Windows open on these screens at the next Launch "
                               "(the manager itself: restart tools/start_manager.sh)."}


def identify():
    subprocess.Popen(["python3", os.path.join(REPO, "tools", "identify_displays.py")], cwd=REPO,
                     start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    return {"ok": True, "out": "Showing the display number on every screen for 6 s."}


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
            if p == "/api/session":
                return self._send(session_set(body))
            if p == "/api/launch":
                return self._send(launch())
            if p == "/api/controller":
                return self._send(controllers_set(body))
            if p == "/api/exit":
                return self._send(exit_all())
            if p == "/api/focus":
                return self._send({"ok": True, "out": focus_participant("EGLe Participant Screen")})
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

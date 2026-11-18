#!/usr/bin/env python3
"""
Agent latency benchmark (main-study prep, blocking action 1).

Builds the real flood prompt (flood_prompt.build_prompt) for a call set, with a
recent-events section of N lines, and times Ollama for each model and setting:

    python3 tools/llm_bench.py                                  # llama3, as in the pilot
    python3 tools/llm_bench.py --models llama3 llama3.2:3b qwen2.5:3b \
        --events 0 8 40 --num-predict 0 120 --json-format --reps 3
    python3 tools/llm_bench.py --pull --models llama3.2:3b      # download a model first

Reports per (model, events, num_predict, format): load / prompt-eval / generate /
total seconds, prompt and output tokens, valid-JSON rate, intent chosen. Writes
logs/llm_bench_<time>.csv. Nothing here touches the simulator.

Pilot reference: median decision latency 60.1 s (77 % hit the 60 s timeout).
The pilot prompt carried the WHOLE event log (it grows all block), so the
--events sweep shows how much of that latency the prompt length explains.
"""
import argparse
import csv
import json
import os
import re
import sys
import time
import urllib.request

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
for _d in (os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control"), os.path.join(REPO, "uav_control")):
    if os.path.isdir(_d):
        sys.path.insert(0, _d)
import flood_prompt  # noqa: E402

URL = os.environ.get("OLLAMA_URL", "http://localhost:11434")


def ctx_for(set_id, n_events):
    import call_sets
    scen = json.load(open(os.path.join(REPO, "scenario.json")))
    cs, resolved = call_sets.resolve(set_id, scen["home"], float(scen.get("cruise_alt_m", 10.0)))
    pos = {c["call_id"]: (c["pos"][1], c["pos"][0]) for c in resolved}   # NED -> (east, north)
    calls = []
    for i, c in enumerate(cs["calls"]):
        e, n = pos.get(c["call_id"], (150.0 * (i + 1), 100.0 * (i % 3)))
        calls.append({"id": c["call_id"], "text": c.get("details", ""), "rank": c.get("priority", i + 1),
                      "e": e, "n": n, "path_m": (e * e + n * n) ** 0.5 * 1.1,
                      "visited": i == 0, "reported": i == 0})
    events = "\n".join(f"  T+{60 + 7 * k}s Vehicle over C{1 + k % 5} (inspected). Battery: {80 - k * 0.5:.1f}%"
                       for k in range(n_events)) or "  none"
    order = [c["id"] for c in calls[1:]]
    return {"pos_en": (40.0, -30.0), "battery_pct": 62.0, "home_cost_pct": 4.0, "condition_pct": 100.0,
            "in_zone": None, "heading_to": order[0] if order else None, "idle_s": 5.0, "holding_for": None,
            "calls": calls, "zones": [], "plan": {"order": order, "time_s": 410.0, "battery_end_pct": 31.0},
            "events": events, "reserve_pct": 15.0, "reserve_per_100m": 0.6}


def post(path, body, timeout):
    req = urllib.request.Request(URL + path, data=json.dumps(body).encode(), headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode() or "{}")


def run_one(model, prompt, num_predict, json_format, timeout):
    opts = {"temperature": 0.0, "seed": 42}
    if num_predict:
        opts["num_predict"] = num_predict
    body = {"model": model, "prompt": prompt, "stream": False, "options": opts, "keep_alive": "30m"}
    if json_format:
        body["format"] = "json"
    t0 = time.time()
    try:
        r = post("/api/generate", body, timeout)
    except Exception as e:
        return {"wall_s": round(time.time() - t0, 2), "error": str(e)[:80]}
    resp = (r.get("response") or "").strip()
    m = re.search(r'\{[^{}]*"intent"[^{}]*\}', resp, re.DOTALL)
    intent, ok = None, False
    if m:
        try:
            intent = int(json.loads(m.group(), strict=False).get("intent"))
            ok = intent in flood_prompt.OFFERED
        except Exception:
            pass
    ns = 1e9
    return {"wall_s": round(time.time() - t0, 2), "load_s": round((r.get("load_duration") or 0) / ns, 2),
            "prompt_s": round((r.get("prompt_eval_duration") or 0) / ns, 2),
            "gen_s": round((r.get("eval_duration") or 0) / ns, 2),
            "total_s": round((r.get("total_duration") or 0) / ns, 2),
            "prompt_tok": r.get("prompt_eval_count"), "out_tok": r.get("eval_count"),
            "valid": ok, "intent": intent, "error": ""}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--models", nargs="+", default=["llama3"])
    ap.add_argument("--events", nargs="+", type=int, default=[0, 8, 40])
    ap.add_argument("--num-predict", nargs="+", type=int, default=[0, 120])
    ap.add_argument("--json-format", action="store_true", help="also test Ollama format=json")
    ap.add_argument("--set", default="A")
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--timeout", type=float, default=120.0)
    ap.add_argument("--pull", action="store_true")
    a = ap.parse_args()
    if a.pull:
        for m in a.models:
            print(f"pulling {m} ...", flush=True)
            post("/api/pull", {"name": m, "stream": False}, 3600)
    fmts = [False, True] if a.json_format else [False]
    os.makedirs(os.path.join(REPO, "logs"), exist_ok=True)
    out = os.path.join(REPO, "logs", time.strftime("llm_bench_%Y%m%d_%H%M%S.csv"))
    rows = []
    for model in a.models:
        print(f"\n== {model}: warm-up", flush=True)
        print("   ", run_one(model, "Reply with {}", 4, False, a.timeout))
        for ne in a.events:
            prompt = flood_prompt.build_prompt(ctx_for(a.set, ne))
            for npd in a.num_predict:
                for jf in fmts:
                    for rep in range(a.reps):
                        r = run_one(model, prompt, npd, jf, a.timeout)
                        r.update({"model": model, "events": ne, "num_predict": npd, "json_format": jf, "rep": rep})
                        rows.append(r)
                        print(f"   events={ne:3d} num_predict={npd:4d} json={int(jf)} rep={rep}: "
                              f"total {r.get('total_s', '-')} s (load {r.get('load_s', '-')}, prompt {r.get('prompt_s', '-')}, "
                              f"gen {r.get('gen_s', '-')}) tok {r.get('prompt_tok')}/{r.get('out_tok')} "
                              f"valid={r.get('valid')} intent={r.get('intent')} {r.get('error', '')}", flush=True)
    keys = ["model", "events", "num_predict", "json_format", "rep", "wall_s", "load_s", "prompt_s", "gen_s",
            "total_s", "prompt_tok", "out_tok", "valid", "intent", "error"]
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print(f"\n-> {out}")


if __name__ == "__main__":
    main()

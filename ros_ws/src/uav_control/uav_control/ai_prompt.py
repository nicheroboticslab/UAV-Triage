"""
AI-only agent planner (Ben, 9 / 18 Nov): the LLM chooses the next destination.

The model receives the current situation - every position as polar coordinates
RELATIVE TO THE DRONE (distance, compass bearing): home base, the 911 calls
dispatched so far (description, age, status) and the danger (no-fly) zones - plus
battery and condition, and the drone's recent history (position relative to home,
battery, condition). Ben 24 Nov: each call (and home) also shows an estimate of the
battery needed (fly there at normal speed, look 30 s, fly home; from the battery model
with the scenario's wind), because the model misjudged battery from the history alone.
No route plan: the decision is the model's.

It returns JSON, reasoning first:
    {"reasoning": "...", "severity": {"C1": 0-10, ...}, "target": "C3"|"HOME"|"HOLD", "confidence": 0-100}

Code only flies the chosen destination; the navigator routes around no-fly zones
(Ben 18 Nov, option b). An answer whose
target is not offered is invalid (logged; the agent holds and asks again).
Severity ratings are logged only, never used by code.
"""
import json
import math
import re

TARGETS_EXTRA = ("HOME", "HOLD")
# Ben 24 Nov: the AI also chooses its flight speed (study.json agent.speed_modes_ms).
SPEEDS = ("slow", "normal", "fast")

TEMPLATE = """You are the agentic-assist pilot of a rescue UAV performing triage operations during a flash flood. The human operator is not currently flying (no input), so you will fly until the operator takes control again. You decide which location the drone flies to next. A separate navigation system flies the path; you only choose the destination.

Information you will receive:
- 911 calls: the current 911 calls received, their positions relative to you, and the call description.
- No-fly zones: restricted airspace (for example a helicopter landing zone or an incident command post). Entering one damages the drone. You receive their positions relative to you and their radius.
- Current drone condition: battery % and drone condition estimate.
- Home base location.
- Previous travel: where the drone was, and its battery and condition, over the last few minutes.

Your task: identify the next appropriate location to fly to. Keep in mind the following factors:
- Vehicle condition: the navigation system flies around no-fly zones, but a zone between you and a call makes that flight longer and uses more battery.
- Battery: 0% battery means losing the drone. This must never happen, as it prevents future calls. Each call shows an estimate of the battery needed to fly there, look for {dwell:.0f} s and fly back home (straight line at normal speed, including the wind; a detour around a no-fly zone needs more).
- Distance: prefer locations closer to you over ones further away. Consider moving towards calls grouped near each other over a solitary call farther away.
- Speed: you also choose how fast to fly there: "slow" ({slow:.0f} m/s), "normal" ({normal:.0f} m/s, the most distance per battery) or "fast" ({fast:.0f} m/s). Fast arrives sooner but uses about 35% more battery per metre than normal; slow uses about 70% more battery per metre than normal and only suits short, careful moves.
- Severity: based on the 911 description, consider which call is most urgent. Reaching priority-1 calls earns the most score, then priority 2, 3 and 4. Judge priority as follows:
  - Critical: someone unresponsive or not moving; anyone in the water; people near flowing or rising water; people inside a vehicle in flowing water or water above the wheels.
  - Urgent: someone who cannot walk or is injured; people stranded with mid-depth or deep standing water around them; people inside a vehicle in shallow water.
  - Non-urgent: people able to move, with little or no water; people inside a vehicle with no water around it.
  - No action: no one reported present, or the call sounds like a false alarm.
  - A call that has waited longer is more urgent than an otherwise similar newer one.

Decision rules:
1. Battery comes first. Read the BATTERY CHECK line below and follow it: if it says RETURN HOME, your target must be HOME. Otherwise choose only calls marked AFFORDABLE (a call is affordable if your battery after flying there, looking and flying home stays at or above {spare:.0f}%). Being at home is not a reason to stay there.
2. Choose the target based on the factors above. Do not choose calls that have already been reported. A call that has been flown over but not reported may still need a visit.
3. Keep your current target unless a new call arrives, a call is reported, the battery requires it, or you have arrived.
4. Choose HOLD only if there is nothing useful to do at the moment.

Current Situation (positions are polar relative to the drone: distance in metres, compass bearing in degrees, 000 = north, 090 = east):
Drone: {alt:.0f} m up. Current target: {target}.
Home base: {home}.{homecost}
Battery: {battery:.1f}%. Vehicle condition: {condition:.0f}%{inzone}.
{battcheck}
Time since the flight started: {elapsed:.0f} s. Operator idle for {idle:.0f} s.{wind}

PREVIOUS TRAVEL (drone position relative to home, battery, condition):
{history}

{calls}

NO-FLY ZONES:
{zones}

RECENT EVENTS:
{events}

Reply with JSON only, reasoning first:
{{"reasoning":"<one or two sentences: the target you chose, whether it is an OPEN call marked AFFORDABLE (or HOME / HOLD), and the rule that decided it>","severity":{{{sev}}},"target":"<one of: {names}>","speed":"<one of: slow, normal, fast>","confidence":<0-100>}}"""


def polar(de, dn):
    """(distance m, compass bearing deg) of an east/north offset."""
    return math.hypot(de, dn), math.degrees(math.atan2(de, dn)) % 360.0


def rel(ctx, e, n):
    d, b = polar(e - ctx["pos_en"][0], n - ctx["pos_en"][1])
    return f"{d:.0f} m at bearing {b:03.0f} deg"


def crosses(a, b, c, r):
    """Does segment a->b (east, north) pass within r of point c?"""
    ax, ay = a
    bx, by = b
    cx, cy = c
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((cx - ax) * dx + (cy - ay) * dy) / L2))
    return math.hypot(ax + t * dx - cx, ay + t * dy - cy) <= r


def trip_pct(ctx, pts):
    """Battery % to fly the straight legs pts[0]->pts[1]->... at normal speed in the scenario's
    wind, plus the dwell (hover) at every intermediate point. None without an energy model."""
    en = ctx.get("energy")
    if not en:
        return None
    v, wind, wh = en["speed_ms"], en["wind_ned"], en["energy_wh"]
    joules = 0.0
    for (ae, an), (be, bn) in zip(pts, pts[1:]):
        d = math.hypot(be - ae, bn - an)
        if d < 1.0:
            continue
        vn, ve = v * (bn - an) / d, v * (be - ae) / d
        joules += en["power_w"]((vn, ve, 0.0), wind) * d / v
    joules += en["power_w"]((0.0, 0.0, 0.0), wind) * en["dwell_s"] * max(0, len(pts) - 2)
    return 100.0 * joules / 3600.0 / wh


def build_prompt(ctx):
    """ctx: pos_en, alt_m, battery_pct, condition_pct, in_zone, heading_to, idle_s, elapsed_s,
    calls [{id, text, e, n, age_s, spawn_s, visited, reported, new}], zones [{name, e, n, r}],
    history [{ago_s, e, n, battery_pct, condition_pct}], events (str)."""
    p = ctx["pos_en"]
    spare = float((ctx.get("energy") or {}).get("spare_pct", 10.0))
    affordable = []
    calls, done = [], []
    for c in sorted(ctx["calls"], key=lambda c: (c.get("spawn_s", 0.0), c["id"])):
        if c["reported"]:                          # Ben 24 Nov: done calls listed apart, briefly
            done.append(f'- {c["id"]}: "{c["text"]}" - REPORTED, no further action needed. '
                        f'Location: {rel(ctx, c["e"], c["n"])} from you.')
            continue
        status = "flown over, not reported" if c["visited"] else "not visited"
        need = None if c["reported"] else trip_pct(ctx, [p, (c["e"], c["n"]), (0.0, 0.0)])
        verdict = ""
        if need is not None:                       # Ben 24 Nov: arithmetic done here, decision left to the AI
            left = ctx["battery_pct"] - need
            ok = left >= spare
            if ok:
                affordable.append(c["id"])
            verdict = (f' Battery needed (there, look, home): about {need:.0f}% -> about {left:.0f}% left: '
                       + ("AFFORDABLE." if ok else f"NOT AFFORDABLE (below {spare:.0f}%)."))
        calls.append(f'- {c["id"]}{" (NEW)" if c.get("new") else ""}: "{c["text"]}" '
                     f'(received {max(0, c.get("age_s", 0)) / 60:.0f} min ago); status: {status}\n'
                     f'    Location: {rel(ctx, c["e"], c["n"])} from you.' + verdict)
    zones = []
    for z in ctx.get("zones", []):
        hit = [c["id"] for c in ctx["calls"] if crosses(p, (c["e"], c["n"]), (z["e"], z["n"]), z["r"])]
        if crosses(p, (0.0, 0.0), (z["e"], z["n"]), z["r"]):
            hit.append("HOME")
        zones.append(f'- {z["name"]}: circle centred {rel(ctx, z["e"], z["n"])} from you, radius {z["r"]:.0f} m'
                     + (f'; the straight line from you to {", ".join(hit)} crosses it.' if hit else '.'))
    hist = []
    for h in ctx.get("history", []):
        d, b = polar(h["e"], h["n"])
        hist.append(f'- {h["ago_s"]:.0f} s ago: {d:.0f} m from home at bearing {b:03.0f} deg; '
                    f'battery {h["battery_pct"]:.1f}%; condition {h["condition_pct"]:.0f}%')
    d, b = polar(p[0], p[1])
    hist.append(f'- now: {d:.0f} m from home at bearing {b:03.0f} deg; battery {ctx["battery_pct"]:.1f}%; '
                f'condition {ctx["condition_pct"]:.0f}%')
    ids = [c["id"] for c in ctx["calls"]]
    # Ben 24 Nov: reported calls are done - not offered as targets (the AI still decides among the rest)
    open_ids = [c["id"] for c in ctx["calls"] if not c["reported"]]
    at_home = math.hypot(p[0], p[1]) < 20.0
    tgt = ctx.get("heading_to") or "none"
    if tgt == "HOME" and at_home:                 # Ben 24 Nov: rule 3 must not keep it at home
        tgt = "none (you are at home)"
    home_need = trip_pct(ctx, [p, (0.0, 0.0)])
    hover = trip_pct(dict(ctx, energy=dict(ctx["energy"], dwell_s=60.0)), [p, p, p]) if ctx.get("energy") else None
    homecost = ""
    if home_need is not None and not at_home:
        homecost += f" Battery needed to fly home: about {home_need:.0f}%."
    if hover is not None:
        homecost += f" Holding position uses about {hover:.1f}% per minute."
    en = ctx.get("energy") or {}
    # Ben 24 Nov: explicit battery verdict (the 8B model does not do the subtraction reliably)
    battcheck = "BATTERY CHECK: no estimate available."
    ctx["battery_verdict"] = "ok"
    if home_need is not None:
        home_left = ctx["battery_pct"] - (0.0 if at_home else home_need)
        unreported = [c["id"] for c in ctx["calls"] if not c["reported"]]
        if not at_home and home_left <= spare + 3.0:
            ctx["battery_verdict"] = "return_home"
            battcheck = (f"BATTERY CHECK: RETURN HOME NOW. Flying home from here leaves about {home_left:.0f}% "
                         f"(minimum {spare:.0f}%). Target must be HOME.")
        elif not affordable and unreported and not at_home:
            ctx["battery_verdict"] = "return_home"
            battcheck = (f"BATTERY CHECK: RETURN HOME NOW. No unreported call is affordable; flying home leaves about "
                         f"{home_left:.0f}%. Target must be HOME.")
        elif not affordable and unreported:
            battcheck = "BATTERY CHECK: at home and no unreported call is affordable. Target must be HOLD."
        else:
            battcheck = (f"BATTERY CHECK: OK. Flying home from here would leave about {home_left:.0f}%. "
                         f"Affordable calls: {', '.join(affordable) or 'none'}.")
    return TEMPLATE.format(battcheck=battcheck, 
        alt=ctx.get("alt_m", 0.0), target=tgt, homecost=homecost,
        dwell=en.get("dwell_s", 30.0), spare=en.get("spare_pct", 10.0),
        home=rel(ctx, 0.0, 0.0) + " from you",
        battery=ctx["battery_pct"], condition=ctx["condition_pct"],
        inzone=(f'; INSIDE no-fly zone {ctx["in_zone"]}' if ctx.get("in_zone") else ""),
        elapsed=ctx["elapsed_s"], idle=ctx["idle_s"],
        history="\n".join(hist),
        calls=("OPEN CALLS (not yet reported; choose your target from these, or HOME / HOLD):\n"
               + ("\n".join(calls) or "- none open")
               + ("\n\nDONE CALLS (already reported; no need to go back):\n" + "\n".join(done) if done else "")),
        zones="\n".join(zones) or "- none", events=ctx.get("events") or "  none",
        sev=", ".join(f'"{i}":<0-10>' for i in open_ids) or '"none":0', names=", ".join(open_ids + list(TARGETS_EXTRA)),
        wind=(f'\nWind: {ctx["wind"]["ms"]:.0f} m/s from bearing {ctx["wind"]["from_deg"]:03.0f} deg. '
              f'Flying against the wind uses more battery than flying with it, and holding position in wind uses more battery than holding in calm air.' if ctx.get("wind") else ""),
        slow=ctx.get("speeds", {}).get("slow", 7.0), normal=ctx.get("speeds", {}).get("normal", 14.0),
        fast=ctx.get("speeds", {}).get("fast", 23.0))


def parse(text, valid):
    """Return (target, reasoning, confidence, severity, speed). Raises ValueError on an invalid answer.
    A missing or unknown speed falls back to "normal" (logged by the pilot as speed_valid False)."""
    text = text or ""
    d = None
    try:
        d = json.loads(text, strict=False)
    except Exception:
        m = re.search(r"\{.*\}", text, re.DOTALL)          # outermost braces (severity is nested)
        if m:
            try:
                d = json.loads(m.group(), strict=False)
            except Exception:
                d = None
    if not isinstance(d, dict) or "target" not in d:
        raise ValueError(f"No JSON with a target in response: {text[:150]!r}")
    t = str(d.get("target", "")).strip().upper()
    if t not in valid:
        raise ValueError(f"target {t!r} is not one of {sorted(valid)}")
    try:
        conf = max(0, min(100, int(d.get("confidence", 50))))
    except Exception:
        conf = 50
    sev = d.get("severity") if isinstance(d.get("severity"), dict) else {}
    sp = str(d.get("speed", "")).strip().lower()
    return t, str(d.get("reasoning", "")), conf, sev, (sp if sp in SPEEDS else None)

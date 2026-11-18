"""
AI-only agent planner (Ben, 9 / 18 Nov): the LLM chooses the next destination.

The model receives the current situation - every position as polar coordinates
RELATIVE TO THE DRONE (distance, compass bearing): home base, the 911 calls
dispatched so far (description, age, status) and the danger (no-fly) zones - plus
battery and condition, and the drone's recent history (position relative to home,
battery, condition) so it can judge for itself when to return home. No battery
formula, no route plan, no safe-route distances: the decision is the model's.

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

TEMPLATE = """You are the agentic-assist pilot of a rescue UAV performing triage operations during a flash flood. The human operator is not currently flying (no input), so you will fly until the operator takes control again. You decide which location the drone flies to next. A separate navigation system flies the path; you only choose the destination.

Information you will receive:
- 911 calls: the current 911 calls received, their positions relative to you, and the call description.
- No-fly zones: restricted airspace (for example a helicopter landing zone or an incident command post). Entering one damages the drone. You receive their positions relative to you and their radius.
- Current drone condition: battery % and drone condition estimate.
- Home base location.
- Previous travel: where the drone was, and its battery and condition, over the last few minutes.

Your task: identify the next appropriate location to fly to. Keep in mind the following factors:
- Vehicle condition: the navigation system flies around no-fly zones, but a zone between you and a call makes that flight longer and uses more battery.
- Battery: 0% battery means losing the drone. This must never happen, as it prevents future calls. Never go to a call without enough battery to arrive and make it back home.
- Distance: prefer locations closer to you over ones further away. Consider moving towards calls grouped near each other over a solitary call farther away.
- Severity: based on the 911 description, consider which call is most urgent. Reaching priority-1 calls earns the most score, then priority 2, 3 and 4. Judge priority as follows:
  - Critical: someone unresponsive or not moving; anyone in the water; people near flowing or rising water.
  - Urgent: someone who cannot walk or is injured; people stranded with deep standing water around them.
  - Non-urgent: people able to move, with little or no water.
  - No action: no one reported present, or the call sounds like a false alarm.
  - A call that has waited longer is more urgent than an otherwise similar newer one.

Decision rules:
1. Never choose a target that leaves too little battery to return home. You MUST choose HOME if there is not enough battery. Use the previous travel data (how far you flew and how much battery that used) and your distance from home to make this judgement.
2. Choose the target based on the factors above. Do not choose calls that have already been reported. A call that has been flown over but not reported may still need a visit.
3. Keep your current target unless a new call arrives, a call is reported, the battery requires it, or you have arrived.
4. Choose HOLD only if there is nothing useful to do at the moment.

Current Situation (positions are polar relative to the drone: distance in metres, compass bearing in degrees, 000 = north, 090 = east):
Drone: {alt} m up. Current target: {target}.
Home base: {home}.
Battery: {battery:.1f}%. Vehicle condition: {condition:.0f}%{inzone}.
Time since the flight started: {elapsed:.0f} s. Operator idle for {idle:.0f} s.

PREVIOUS TRAVEL (drone position relative to home, battery, condition):
{history}

CALLS (in the order received):
{calls}

NO-FLY ZONES:
{zones}

RECENT EVENTS:
{events}

Reply with JSON only, reasoning first:
{{"reasoning":"<one or two sentences: which rule decided it>","severity":{{{sev}}},"target":"<one of: {names}>","confidence":<0-100>}}"""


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


def build_prompt(ctx):
    """ctx: pos_en, alt_m, battery_pct, condition_pct, in_zone, heading_to, idle_s, elapsed_s,
    calls [{id, text, e, n, age_s, spawn_s, visited, reported, new}], zones [{name, e, n, r}],
    history [{ago_s, e, n, battery_pct, condition_pct}], events (str)."""
    p = ctx["pos_en"]
    calls = []
    for c in sorted(ctx["calls"], key=lambda c: (c.get("spawn_s", 0.0), c["id"])):
        status = "REPORTED" if c["reported"] else ("flown over, not reported" if c["visited"] else "not visited")
        calls.append(f'- {c["id"]}{" (NEW)" if c.get("new") else ""}: "{c["text"]}" '
                     f'(received {max(0, c.get("age_s", 0)) / 60:.0f} min ago); status: {status}\n'
                     f'    Location: {rel(ctx, c["e"], c["n"])} from you.')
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
    return TEMPLATE.format(
        alt=ctx.get("alt_m", 0.0), target=ctx.get("heading_to") or "none",
        home=rel(ctx, 0.0, 0.0) + " from you",
        battery=ctx["battery_pct"], condition=ctx["condition_pct"],
        inzone=(f'; INSIDE no-fly zone {ctx["in_zone"]}' if ctx.get("in_zone") else ""),
        elapsed=ctx["elapsed_s"], idle=ctx["idle_s"],
        history="\n".join(hist), calls="\n".join(calls) or "- none dispatched yet",
        zones="\n".join(zones) or "- none", events=ctx.get("events") or "  none",
        sev=", ".join(f'"{i}":<0-10>' for i in ids), names=", ".join(ids + list(TARGETS_EXTRA)))


def parse(text, valid):
    """Return (target, reasoning, confidence, severity). Raises ValueError on an invalid answer."""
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
    return t, str(d.get("reasoning", "")), conf, sev

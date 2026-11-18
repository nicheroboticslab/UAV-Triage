"""
AI-only agent planner (Ben, 9 Nov): the LLM chooses the next target itself.

"Must be actual AI, not just choosing a finite state machine or large if/else chain.
We should be feeding the map, current location, etc into AI - and returning our next
target waypoint. ... all planners must be AI and only AI."

The model gets the whole picture (map, home, own position, battery, the calls that
have been dispatched so far with their 911 text (no dispatch rank), distance along the
no-fly-aware path and the battery that leg costs, what has been flown over or
reported, the no-fly zones, recent events) and returns ONE target:

    {"target": "C3" | "HOME" | "HOLD", "reasoning": "...", "confidence": 0-100}

There is no route plan, no rule that overrides the choice and no battery gate
(Ben 9 Nov: "LLM only, no checks"). Code only flies the chosen target: the
navigator (hazards.ConditionMonitor.detour) routes around no-fly zones.
A target that is not one of the offered names is an invalid answer (logged; the
agent holds and asks again) - the code never substitutes its own choice.
"""
import math

TARGETS_EXTRA = ("HOME", "HOLD")


def build_prompt(ctx):
    """ctx: pos_en, alt_m, battery_pct, condition_pct, in_zone, heading_to, idle_s,
    elapsed_s, calls [{id, text, spawn_s, e, n, path_m, leg_pct, home_after_pct,
    visited, reported, new}], home_path_m, home_pct, zones [{name, e, n, r}],
    events (str), reasoning_words."""
    e, n = ctx["pos_en"]
    lines = []
    # Ben 18 Nov: positions in polar form relative to home (distance, compass bearing);
    # only the 911 description is given - no dispatch rank. Listed in dispatch order
    # (calls present at the start, then late arrivals), never by urgency.
    for c in sorted(ctx["calls"], key=lambda c: (c.get("spawn_s", 0.0), c["id"])):
        status = "REPORTED by the operator" if c["reported"] else (
            "flown over, not reported yet" if c["visited"] else "not visited")
        r, brg = polar(c["e"], c["n"])
        lines.append(
            f'- {c["id"]}{" (NEW - just dispatched)" if c.get("new") else ""}: "{c["text"]}" '
            f'(911 call received {max(0, c.get("age_s", 0)) / 60:.0f} min ago)\n'
            f'    {r:.0f} m from home at bearing {brg:03.0f} deg; {c["path_m"]:.0f} m from the drone along the safe path; '
            f'flying there costs about {c["leg_pct"]:.1f}% battery, then home from there about '
            f'{c["home_after_pct"]:.1f}% more; status: {status}')
    calls = "\n".join(lines) or "- none dispatched yet"
    zl = []
    for z in ctx.get("zones", []):
        r, brg = polar(z["e"], z["n"])
        zl.append(f'- {z["name"]}: circle centred {r:.0f} m from home at bearing {brg:03.0f} deg, radius {z["r"]:.0f} m')
    zones = "\n".join(zl) or "- none"
    dr, dbrg = polar(e, n)
    rw = int(ctx.get("reasoning_words") or 25)
    names = ", ".join([c["id"] for c in ctx["calls"]] + list(TARGETS_EXTRA))
    return f"""You are the pilot of a rescue drone during a flash flood. The human operator has stopped flying
and you are in control until they take over again. You decide where the drone goes next.

The operator's job: fly to each 911 call so its location can be seen on the camera, then file a report. A call
is useful to visit until the operator has reported it. Calls may still be dispatched during the flight.

MAP (polar, relative to home base: distance in metres and compass bearing in degrees, 000 = north, 090 = east):
Drone: {dr:.0f} m from home at bearing {dbrg:03.0f} deg, {ctx.get("alt_m", 0):.0f} m up. Currently heading to: {ctx.get("heading_to") or "nothing"}.
Home: {ctx["home_path_m"]:.0f} m away; flying home now costs about {ctx["home_pct"]:.1f}% battery.
Battery: {ctx["battery_pct"]:.1f}%. At 0% the drone falls and the mission ends.
Vehicle condition: {ctx["condition_pct"]:.0f}%{"; INSIDE no-fly zone " + ctx["in_zone"] if ctx.get("in_zone") else ""}.
Time since the flight started: {ctx["elapsed_s"]:.0f} s. Operator idle for {ctx["idle_s"]:.0f} s.

CALLS DISPATCHED SO FAR:
{calls}

NO-FLY ZONES (entering one damages the vehicle; the navigator flies around them for you):
{zones}

RECENT EVENTS:
{ctx.get("events") or "  none"}

Choose ONE target: a call ID, HOME (fly home and hover over the pad), or HOLD (hover where you are).
Valid targets: {names}.
Reply with JSON only:
{{"target":"<one of: {names}>","reasoning":"<one sentence, at most {rw} words>","confidence":<0-100>}}"""


def parse(text, valid):
    """Return (target, reasoning, confidence). Raises ValueError on an invalid answer."""
    import json
    import re
    m = re.search(r'\{[^{}]*"target"[^{}]*\}', text or "", re.DOTALL)
    if not m:
        raise ValueError(f"No JSON with a target in response: {(text or '')[:150]!r}")
    d = json.loads(m.group(), strict=False)
    t = str(d.get("target", "")).strip().upper()
    if t not in valid:
        raise ValueError(f"target {t!r} is not one of {sorted(valid)}")
    conf = d.get("confidence", 50)
    try:
        conf = max(0, min(100, int(conf)))
    except Exception:
        conf = 50
    return t, str(d.get("reasoning", "")), conf


def polar(e, n):
    """(distance m, compass bearing deg 0-360) of a point east/north of home."""
    return math.hypot(e, n), math.degrees(math.atan2(e, n)) % 360.0


def leg_pct(energy, battery_pct, metres, climb=None):
    """Battery % a flight of `metres` costs from battery_pct (battery_model via agent_planner.Energy)."""
    return max(0.0, battery_pct - energy.after_flight(battery_pct, metres))


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])

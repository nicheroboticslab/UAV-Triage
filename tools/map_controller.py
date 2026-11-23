#!/usr/bin/env python3
"""
Controller mapping wizard v2 (Ben 23 Nov 17:18) - Spektrum InterLink DX and any other
/dev/input/js* controller.

    python3 tools/map_controller.py              # full guided mapping (InterLink DX layout)
    python3 tools/map_controller.py --live       # live raw values of every axis / button
    python3 tools/map_controller.py --quick      # sticks, R knob and rear sliders only (switches/buttons kept)

Each step: read the instruction, press Enter, then do it within the window (a countdown
is shown). The tool records every axis and button during the window, so it catches
buttons that only pulse (scroll wheel) as well as latched switches. Nothing to copy:
the result goes to controllers/<device>.json and a readable summary to
controllers/<device>_summary.txt. Ctrl+C aborts; 's' + Enter skips a step.

Layout (InterLink DX manual, SPMRFTX1): sticks; switches A, H (2 position);
B, C, D, F, G (3 position); I button; Reset, Cancel; scroll wheel / Select button;
R knob; left and right rear sliders; four trim buttons (lower left / lower right:
left-right; upper left / upper right: up-down).
"""
import array
import fcntl
import json
import os
import re
import select
import struct
import sys
import time

DEV = next((a for a in sys.argv[1:] if not a.startswith("--")), "/dev/input/js0")
REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
EV = struct.Struct("IhBB")
JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80
FULL = 32767.0
AX_MIN_MOVE = 0.25 * FULL          # an axis counts as moved beyond this from its start value


def ioctl_name(fd):
    buf = array.array("B", [0] * 128)
    try:
        fcntl.ioctl(fd, 0x80006A13 + (128 << 16), buf)
        return buf.tobytes().split(b"\0")[0].decode(errors="replace")
    except OSError:
        return "joystick"


def ioctl_u8(fd, req):
    buf = array.array("B", [0])
    fcntl.ioctl(fd, req, buf)
    return buf[0]


class Pad:
    def __init__(self, dev):
        try:
            self.fd = os.open(dev, os.O_RDONLY | os.O_NONBLOCK)
        except PermissionError:
            sys.exit(f"No permission to read {dev}: sudo python3 tools/map_controller.py")
        except FileNotFoundError:
            sys.exit(f"{dev} not found - is the controller plugged in? (ls /dev/input/js*)")
        self.name = ioctl_name(self.fd)
        self.n_axes = ioctl_u8(self.fd, 0x80016A11)
        self.n_buttons = ioctl_u8(self.fd, 0x80016A12)
        self.axes = [0] * self.n_axes
        self.buttons = [0] * self.n_buttons
        self.events = []                    # (t, kind, number, value) while recording
        self.recording = False
        self.pump(0.5)

    def pump(self, secs):
        end = time.time() + secs
        while True:
            left = end - time.time()
            if left <= 0:
                return
            r, _, _ = select.select([self.fd], [], [], min(left, 0.05))
            if not r:
                continue
            try:
                data = os.read(self.fd, EV.size * 64)
            except BlockingIOError:
                continue
            for i in range(0, len(data) - EV.size + 1, EV.size):
                _, v, t, n = EV.unpack_from(data, i)
                kind = t & ~JS_INIT
                if kind == JS_AXIS and n < self.n_axes:
                    self.axes[n] = v
                elif kind == JS_BUTTON and n < self.n_buttons:
                    self.buttons[n] = v
                else:
                    continue
                if self.recording and not (t & JS_INIT):
                    self.events.append((time.time(), "axis" if kind == JS_AXIS else "button", n, v))

    def snap(self):
        return list(self.axes), list(self.buttons)


def ask(prompt):
    a = input(prompt).strip().lower()
    return a


def window(pad, secs, label):
    """Record everything for secs seconds. Returns (start, end, events)."""
    pad.pump(0.2)
    start = pad.snap()
    pad.events, pad.recording = [], True
    t_end = time.time() + secs
    while time.time() < t_end:
        pad.pump(0.1)
        print(f"\r    {label}: {t_end - time.time():3.1f} s ", end="", flush=True)
    pad.recording = False
    print("\r" + " " * 60 + "\r", end="")
    return start, pad.snap(), pad.events


def analyse(base, start, end, events):
    """What moved: axes (start, extreme, end), buttons pressed (pulses) and latched changes."""
    b_ax, b_bt = base
    s_ax, s_bt = start
    e_ax, e_bt = end
    axes = {}
    for _, kind, n, v in events:
        if kind != "axis":
            continue
        a = axes.setdefault(n, {"start": s_ax[n], "min": s_ax[n], "max": s_ax[n]})
        a["min"], a["max"] = min(a["min"], v), max(a["max"], v)
    for n in range(len(e_ax)):              # held still the whole window: no events, compare with the baseline
        if n not in axes and abs(e_ax[n] - b_ax[n]) >= AX_MIN_MOVE:
            axes[n] = {"start": b_ax[n], "min": min(b_ax[n], e_ax[n]), "max": max(b_ax[n], e_ax[n])}
    moved = {}
    for n, a in axes.items():
        ext = a["max"] if abs(a["max"] - a["start"]) >= abs(a["min"] - a["start"]) else a["min"]
        if abs(ext - a["start"]) >= AX_MIN_MOVE or abs(e_ax[n] - b_ax[n]) >= AX_MIN_MOVE:
            moved[n] = {"start": a["start"], "extreme": ext, "end": e_ax[n], "min": a["min"], "max": a["max"],
                        "baseline": b_ax[n]}
    pressed = sorted({n for _, k, n, v in events if k == "button" and v == 1})
    released = sorted({n for _, k, n, v in events if k == "button" and v == 0})
    on_now = [i for i, v in enumerate(e_bt) if v]
    changed_vs_base = [i for i, (a, b) in enumerate(zip(e_bt, b_bt)) if a != b]
    pulses = {}
    for _, k, n, v in events:
        if k == "button" and v == 1:
            pulses[n] = pulses.get(n, 0) + 1
    return {"axes": moved, "pressed": pressed, "released": released, "on_now": on_now,
            "changed_vs_base": changed_vs_base, "press_counts": pulses}


def describe(r):
    out = []
    for n, a in r["axes"].items():
        out.append(f"axis {n}: {a['start']:+d} -> {a['extreme']:+d} (now {a['end']:+d})")
    if r["pressed"]:
        out.append("pressed " + ", ".join(f"b{n}" + (f" x{r['press_counts'][n]}" if r['press_counts'].get(n, 0) > 1 else "")
                                          for n in r["pressed"]))
    out.append(f"buttons on now: {r['on_now']}")
    return "; ".join(out) if out else "nothing changed"


def step(pad, base, results, key, instruction, secs=3.0, hold=False):
    """One mapping step. hold=True: keep holding until the window ends."""
    a = ask(f"\n>>> {instruction}\n    Press Enter FIRST, then do it during the {secs:.0f} s countdown"
            f"{' and keep holding until it ends' if hold else ''} (s + Enter = skip): ")
    if a == "s":
        print("    skipped")
        return None
    start, end, ev = window(pad, secs, "now")
    r = analyse(base, start, end, ev)
    r["instruction"] = instruction
    results[key] = r
    print("    " + describe(r))
    return r


def sticks(pad, base, R):
    for stick in ("LEFT", "RIGHT"):
        for d in ("UP", "DOWN", "LEFT", "RIGHT"):
            step(pad, base, R, f"stick_{stick.lower()}_{d.lower()}",
                 f"{stick} stick: push fully {d} and HOLD it there", hold=True)
            ask("    let go / bring it back to centre, then Enter: ")
            pad.pump(0.5)
            print(f"    after release: " + " ".join(f"a{i}:{v:+d}" for i, v in enumerate(pad.axes[:6])))


def stick_summary(R, base):
    """Per stick direction: axis, sign; per stick axis: centre, both ends, springs back."""
    out = {}
    for stick in ("left", "right"):
        for pair, (neg, pos) in (("vertical", ("down", "up")), ("horizontal", ("left", "right"))):
            rp, rn = R.get(f"stick_{stick}_{pos}"), R.get(f"stick_{stick}_{neg}")
            cand = {}
            for r, sgn in ((rp, 1), (rn, -1)):
                if not r:
                    continue
                for n, a in r["axes"].items():
                    cand.setdefault(n, []).append((sgn, a))
            if not cand:
                continue
            n = max(cand, key=lambda k: sum(abs(a["extreme"] - a["start"]) for _, a in cand[k]))
            info = {"axis": n, "centre": base[0][n]}
            for sgn, a in cand[n]:
                info["end_" + (pos if sgn > 0 else neg)] = a["extreme"]
            if f"end_{pos}" in info:
                info["positive_is"] = pos if info[f"end_{pos}"] > info["centre"] else neg
            others = sorted(k for k in cand if k != n)
            if others:
                info["cross_talk_axes"] = others
            out[f"{stick}_{pair}"] = info
    return out


def main():
    pad = Pad(DEV)
    if "--live" in sys.argv:
        print(f"{pad.name}: Ctrl+C stops.")
        try:
            while True:
                pad.pump(0.1)
                ax = " ".join(f"a{i}:{v:+6d}" for i, v in enumerate(pad.axes))
                bt = ",".join(str(i) for i, v in enumerate(pad.buttons) if v)
                print(f"\r{ax}  on:[{bt}]      ", end="", flush=True)
        except KeyboardInterrupt:
            print()
            return
    print(f"Controller: {pad.name}  ({pad.n_axes} axes, {pad.n_buttons} buttons) on {DEV}")
    ask("\n>>> START POSITION: both sticks centred (throttle in the middle), ALL switches to position 0 "
        "(A, B, C, D, F, G, H all up/away from you), R knob and both rear sliders centred.\n    Enter when ready: ")
    pad.pump(0.5)
    base = pad.snap()
    print("    baseline axes: " + " ".join(f"a{i}:{v:+d}" for i, v in enumerate(base[0])) + f"  buttons on: "
          f"{[i for i, v in enumerate(base[1]) if v]}")
    R = {}
    sticks(pad, base, R)
    if "--quick" in sys.argv:
        for k, nm in (("r_knob", "R knob"), ("slider_left", "LEFT rear slider (under A)"),
                      ("slider_right", "RIGHT rear slider (under H)")):
            step(pad, base, R, f"{k}_min", f"{nm}: turn/slide it fully to one end (left / down) and leave it", secs=3)
            step(pad, base, R, f"{k}_max", f"{nm}: now fully to the OTHER end, and leave it", secs=3)
            ask(f"    put the {nm} back to the middle, Enter: ")
    else:
        for sw, npos in (("A", 2), ("H", 2), ("B", 3), ("C", 3), ("D", 3), ("F", 3), ("G", 3)):
            for p in range(1, npos):
                step(pad, base, R, f"switch_{sw}_pos{p}", f"Switch {sw}: move it to position {p}"
                     + (" (middle)" if npos == 3 and p == 1 else " (fully down/towards you)"), secs=2.5)
            step(pad, base, R, f"switch_{sw}_pos0", f"Switch {sw}: move it back to position 0", secs=2.5)
        step(pad, base, R, "button_I", "I button: press it once", secs=2.5)
        step(pad, base, R, "button_reset", "Reset button: press it once", secs=2.5)
        step(pad, base, R, "button_cancel", "Cancel button: press it once", secs=2.5)
        step(pad, base, R, "select_push", "Scroll wheel: PUSH it once (Select)", secs=2.5)
        step(pad, base, R, "select_roll_left", "Scroll wheel (vertical): SPIN it to the LEFT, several clicks", secs=4)
        step(pad, base, R, "select_roll_right", "Scroll wheel (vertical): SPIN it to the RIGHT, several clicks", secs=4)
        for t, dirs in (("lower_left", ("left", "right")), ("upper_left", ("up", "down")),
                        ("upper_right", ("up", "down")), ("lower_right", ("left", "right"))):
            for d in dirs:
                step(pad, base, R, f"trim_{t}_{d}", f"Trim button {t.replace('_', ' ')}: press {d.upper()} once", secs=2.5)
        for k, nm in (("r_knob", "R knob"), ("slider_left", "LEFT rear slider (under A)"),
                      ("slider_right", "RIGHT rear slider (under H)")):
            step(pad, base, R, f"{k}_min", f"{nm}: turn/slide it fully to one end (left / down) and leave it", secs=3)
            step(pad, base, R, f"{k}_max", f"{nm}: now fully to the OTHER end, and leave it", secs=3)
            ask(f"    put the {nm} back to the middle, Enter: ")

    # ---- summary
    out = {"device": pad.name, "path": DEV, "axes": pad.n_axes, "buttons": pad.n_buttons,
           "mapped": time.strftime("%Y-%m-%d %H:%M"), "baseline": {"axes": base[0], "buttons_on":
           [i for i, v in enumerate(base[1]) if v]}, "sticks": stick_summary(R, base), "steps": R}
    sw = {}
    for name, npos in (("A", 2), ("H", 2), ("B", 3), ("C", 3), ("D", 3), ("F", 3), ("G", 3)):
        pos = {0: {"buttons_on": [i for i, v in enumerate(base[1]) if v]}}
        for p in range(1, npos):
            r = R.get(f"switch_{name}_pos{p}")
            if r:
                pos[p] = {"buttons_on": r["on_now"], "axes": {n: a["end"] for n, a in r["axes"].items()}}
        if R.get(f"switch_{name}_pos0"):
            pos[0] = {"buttons_on": R[f"switch_{name}_pos0"]["on_now"]}
        # buttons that identify each position = on in that position and off in the others
        allb = set().union(*[set(v["buttons_on"]) for v in pos.values()])
        ident = {p: sorted(b for b in v["buttons_on"] if all(b not in w["buttons_on"] for q, w in pos.items() if q != p))
                 for p, v in pos.items()}
        sw[name] = {"positions": pos, "identifying_buttons": ident, "buttons_involved": sorted(allb)}
    out["switches"] = sw
    simple = {}
    for k in ("button_I", "button_reset", "button_cancel", "select_push", "select_roll_left", "select_roll_right"):
        r = R.get(k)
        if r:
            simple[k] = {"buttons_pressed": r["pressed"], "press_counts": r["press_counts"],
                         "axes": {n: [a["start"], a["extreme"], a["end"]] for n, a in r["axes"].items()}}
    for k in [k for k in R if k.startswith("trim_")]:
        simple[k] = {"buttons_pressed": R[k]["pressed"], "axes": {n: [a["start"], a["extreme"]] for n, a in R[k]["axes"].items()}}
    out["buttons_map"] = simple
    knobs = {}
    for k in ("r_knob", "slider_left", "slider_right"):
        lo, hi = R.get(f"{k}_min"), R.get(f"{k}_max")
        ax = set((lo or {}).get("axes", {})) | set((hi or {}).get("axes", {}))
        if ax:
            n = max(ax, key=lambda a: abs(((hi or {}).get("axes", {}).get(a, {}).get("end", 0))
                                         - ((lo or {}).get("axes", {}).get(a, {}).get("end", 0))))
            knobs[k] = {"axis": n, "one_end": (lo or {}).get("axes", {}).get(n, {}).get("end"),
                        "other_end": (hi or {}).get("axes", {}).get(n, {}).get("end")}
    out["knobs"] = knobs

    os.makedirs(os.path.join(REPO, "controllers"), exist_ok=True)
    stem = os.path.join(REPO, "controllers", re.sub(r"\W+", "_", pad.name).strip("_").lower())
    if "--quick" in sys.argv and os.path.exists(stem + ".json"):     # keep the earlier switches / buttons
        try:
            old = json.load(open(stem + ".json"))
            for k in ("switches", "buttons_map"):
                if old.get(k):
                    out[k] = old[k]
            sw, simple = out["switches"], out["buttons_map"]
            out["steps"] = {**old.get("steps", {}), **R}
        except Exception:
            pass
    with open(stem + ".json", "w") as f:
        json.dump(out, f, indent=2)
        f.write("\n")
    lines = [f"{pad.name}: {pad.n_axes} axes, {pad.n_buttons} buttons  ({out['mapped']})", "", "STICKS"]
    for k, s in out["sticks"].items():
        lines.append(f"  {k:17s} axis {s['axis']}  centre {s['centre']:+d}  " +
                     "  ".join(f"{e[4:]} {v:+d}" for e, v in s.items() if e.startswith("end_")) +
                     (f"  (+ = {s['positive_is']})" if "positive_is" in s else "") +
                     (f"  cross-talk {s['cross_talk_axes']}" if s.get("cross_talk_axes") else ""))
    lines += ["", "SWITCHES (buttons that are on only in that position)"]
    for k, s in sw.items():
        lines.append(f"  {k}: " + "   ".join(f"pos{p} -> {s['identifying_buttons'].get(p) or '-'}"
                                             for p in sorted(s["positions"])))
    lines += ["", "BUTTONS / WHEEL / TRIMS"]
    for k, s in simple.items():
        lines.append(f"  {k:22s} buttons {s['buttons_pressed'] or '-'}"
                     + (f" counts {s.get('press_counts')}" if s.get("press_counts") else "")
                     + (f" axes {s['axes']}" if s["axes"] else ""))
    lines += ["", "KNOBS / SLIDERS"]
    for k, s in knobs.items():
        lines.append(f"  {k:13s} axis {s['axis']}: {s['one_end']} .. {s['other_end']}")
    txt = "\n".join(lines) + "\n"
    with open(stem + "_summary.txt", "w") as f:
        f.write(txt)
    print("\n" + txt + f"\nSaved {stem}.json and {stem}_summary.txt")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\naborted (nothing saved)")

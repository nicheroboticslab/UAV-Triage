#!/usr/bin/env python3
"""
Monitors numbered as Ubuntu Settings > Displays numbers them (Ben 23 Nov).

    python3 tools/display_info.py            # list: number, connector, model, geometry
    python3 tools/display_info.py --json

Ubuntu (GNOME Settings) number: built-in screen first, then the other screens from
left to right (top to bottom on ties). Checked on bens-laptop 23 Nov: 1 = eDP-1
(laptop), 2 = DVI-I-2-1 (far left), 3 = DP-1-0.6, 4 = DP-1-0.5 - matches Settings.
Verify after rewiring with tools/identify_displays.py (big number on every screen).
Windows are assigned by connector name (study.json "displays"), so the assignment
survives re-numbering.
"""
import json
import re
import subprocess
import sys

LINE = re.compile(r"^\s*(\d+):\s+\S+\s+(\d+)/\d+x(\d+)/\d+\+(-?\d+)\+(-?\d+)\s+(\S+)")


def _xrandr():
    try:
        out = subprocess.run(["xrandr", "--listmonitors"], capture_output=True, text=True, timeout=5).stdout
    except Exception:
        return []
    mons = []
    for line in out.splitlines():
        m = LINE.match(line)
        if m:
            i, w, h, x, y, name = m.groups()
            mons.append({"xrandr_n": int(i) + 1, "connector": name, "w": int(w), "h": int(h), "x": int(x), "y": int(y)})
    return mons


def _mutter():
    """connector -> (model name, built-in) from GNOME's DisplayConfig; {} if unavailable."""
    try:
        out = subprocess.run(["gdbus", "call", "--session", "--dest", "org.gnome.Mutter.DisplayConfig",
                              "--object-path", "/org/gnome/Mutter/DisplayConfig", "--method",
                              "org.gnome.Mutter.DisplayConfig.GetCurrentState"],
                             capture_output=True, text=True, timeout=5).stdout
    except Exception:
        return {}
    info = {}
    # each monitor: (('CONNECTOR', 'VENDOR', 'PRODUCT', 'SERIAL'), [modes...], {'is-builtin': <..>, 'display-name': <'..'>})
    heads = list(re.finditer(r"\(\('([^']+)', '([^']*)', '([^']*)', '[^']*'\), \[", out))
    for i, m in enumerate(heads):
        seg = out[m.end(): heads[i + 1].start() if i + 1 < len(heads) else len(out)]
        conn, vendor, product = m.groups()
        bi = re.search(r"'is-builtin': <(true|false)>", seg)
        dn = re.search(r"'display-name': <'([^']*)'>", seg)
        info[conn] = {"model": dn.group(1) if dn else f"{vendor} {product}".strip(),
                      "builtin": bool(bi and bi.group(1) == "true"), "product": product}
    return info


def monitors():
    mons = _xrandr()
    mut = _mutter()
    for m in mons:
        mi = mut.get(m["connector"], {})
        m["model"] = mi.get("model", "")
        m["builtin"] = mi.get("builtin", m["connector"].startswith(("eDP", "LVDS", "DSI")))
    mons.sort(key=lambda m: (0 if m["builtin"] else 1, m["x"], m["y"]))
    for i, m in enumerate(mons):
        m["ubuntu_n"] = i + 1
    return mons


if __name__ == "__main__":
    ms = monitors()
    if "--json" in sys.argv:
        print(json.dumps(ms, indent=1))
    else:
        for m in ms:
            print(f'{m["ubuntu_n"]}: {m["connector"]:11s} {m["model"]:35s} {m["w"]}x{m["h"]}+{m["x"]}+{m["y"]}'
                  f'{"  (built-in)" if m["builtin"] else ""}')

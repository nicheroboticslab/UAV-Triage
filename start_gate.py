"""
Start gate: waits until the pilot presses START on the controller (no keyboard
start: Ben, 23 Oct), then exits; the launcher then creates /tmp/uav_start_signal,
which the already-running pilot script is waiting for.

Doesn't need window focus for the
controller button.

Usage:
    python3 start_gate.py            # wait for START on the controller
    python3 start_gate.py --detect   # print the number of every button pressed
                                     # (use this to confirm which one is Start)
"""
import os
import sys
import time

# Must be set before pygame is imported
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")                  # no window needed
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1") # button works without focus
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")

import pygame

# Focus-independent reader for /dev/input/js* (Ben, 24 Oct); SDL is the fallback.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "ros_ws/src/uav_control/uav_control"))
try:
    import js_joystick
except ImportError:
    js_joystick = None
USE_JS = (js_joystick is not None and os.environ.get("UAV_JOY_BACKEND", "js") == "js"
          and bool(js_joystick.devices()))

# Xbox 360 on Linux usually reports Start as button 7 (A=0 B=1 X=2 Y=3 LB=4 RB=5 Back=6).
# If Start doesn't work, run with --detect and put the number it prints here.
START_BUTTON = int(os.environ.get("UAV_START_BUTTON", "7"))
# Ben 23 Nov: Spektrum InterLink DX - button 7 is switch F, so START is the Select dial push
# (study.json controls.interlink.start_button, default 15; 23 Nov 17:31 mapping: push = 15, wheel spin = 16 / 17). UAV_START_BUTTON still wins.
IL_START = 15
try:
    import study_config
    IL_START = int(((study_config.section("controls") or {}).get("interlink") or {}).get("start_button", IL_START))
except Exception:
    pass


def start_button_for(name):
    if "UAV_START_BUTTON" in os.environ:
        return START_BUTTON
    if "interlink" in (name or "").lower():
        return IL_START
    return START_BUTTON

detect = "--detect" in sys.argv

pygame.display.init()
pygame.joystick.init()
pads = []


def scan():
    """(Re)attach controllers; called at start and every RESCAN_S while none is attached."""
    global pads
    pygame.joystick.quit()
    pygame.joystick.init()
    pads = [pygame.joystick.Joystick(i) for i in range(pygame.joystick.get_count())]
    for p in pads:
        p.init()
    return pads


RESCAN_S = 1.0
# Ben 23 Nov: the study manager starts a run by creating this file; the gate then exits as if
# START had been pressed (the launcher touches it again: harmless).
START_FILE = "/tmp/uav_start_signal"


def manager_started():
    if os.path.exists(START_FILE):
        print("START from the study manager.")
        sys.stdout.flush()
        return True
    return False


scan()
if pads:
    print(f"Controller found: {pads[0].get_name()}")
else:
    print("No controller found yet — plug it in.")

if detect:
    print("Press controller buttons to see their numbers. Ctrl+C to exit.")
else:
    print(">>> Press START on the controller to START the mission")
sys.stdout.flush()

def js_gate():
    """Same behaviour as the SDL loop below, reading /dev/input/js* directly."""
    j, prev, next_scan, said = None, [], 0.0, False
    while True:
        if manager_started():
            sys.exit(0)
        now = time.time()
        if j is None or not j.get_init():
            if j is not None:
                print("Controller disconnected — waiting for it.")
                sys.stdout.flush()
                j = None
            if now >= next_scan:
                next_scan = now + RESCAN_S
                j = js_joystick.open_first()
                if j is not None:
                    prev = [j.get_button(i) for i in range(j.get_numbuttons())]   # switches already on are not a press
                    sb = start_button_for(j.get_name())
                    print(f"Controller connected: {j.get_name()} ({j.path}) - START = button {sb}")
                    sys.stdout.flush()
            time.sleep(0.05)
            continue
        cur = [j.get_button(i) for i in range(j.get_numbuttons())]
        for b, (c, p) in enumerate(zip(cur, prev)):
            if c and not p:
                if detect:
                    print(f"  button {b}")
                    sys.stdout.flush()
                elif b == sb:
                    print("START pressed on controller.")
                    sys.exit(0)
        prev = cur
        time.sleep(0.02)


if USE_JS:
    try:
        js_gate()
    except KeyboardInterrupt:
        print("\nStart cancelled.")
        sys.exit(1)

next_scan = time.time() + RESCAN_S
try:
    while True:
        if manager_started():
            sys.exit(0)
        if not pads and time.time() >= next_scan:
            next_scan = time.time() + RESCAN_S
            if scan():
                print(f"Controller connected: {pads[0].get_name()}")
                sys.stdout.flush()
        for ev in pygame.event.get():
            if ev.type == getattr(pygame, "JOYDEVICEREMOVED", -1):
                print("Controller disconnected — waiting for it.")
                sys.stdout.flush()
                pads = []
            elif ev.type == pygame.JOYBUTTONDOWN:
                if detect:
                    print(f"  button {ev.button}")
                    sys.stdout.flush()
                elif ev.button == start_button_for(pads[0].get_name() if pads else ""):
                    print("START pressed on controller.")
                    sys.exit(0)
        time.sleep(0.02)
except KeyboardInterrupt:
    print("\nStart cancelled.")
    sys.exit(1)

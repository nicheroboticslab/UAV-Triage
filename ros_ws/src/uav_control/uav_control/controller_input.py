"""
Xbox 360 controller input for the UAV-Triage pilot script.

Layout (23 Oct remap; body-relative, i.e. relative to where the drone faces):
  Left stick up/down      fly forward / back (pitch)
  Left stick left/right   turn left / right (yaw)
  LT / RT (analog)        slide left / right (roll)
  RB held                 climb   (ALT_RATE m/s, ramped)
  LB held                 descend (ALT_RATE m/s, ramped)
  LB + RB held 0.5 s      emergency: return home and land (ends the block)
  Right stick up/down     camera pitch (0 = horizon .. 90 deg down)
  Right stick left/right  camera yaw relative to the nose (+-90 deg)
  R3 (right stick click)  recentre camera (45 deg down, forward)
  Start                   mission START (read by start_gate.py, not here)
  Back (Select) held 2 s  stop the whole session (tools/stop_session.sh)
  A/B/X/Y, D-pad, L3      unassigned (any press still counts as operator input)

Operator input (A1): any stick/trigger outside the deadzone or any button
press resets the inaction timer, except LB+RB together (emergency), which
must not be undone by its own press.

Handling: sticks set a desired velocity; the commanded velocity moves toward
it at a limited acceleration (ACCEL_XY / BRAKE_XY / ACCEL_Z), and the
position target is advanced along it. Releasing the sticks therefore brakes
along a smooth profile instead of snapping, which removes overshoot and
bounce-back. Stick curve: deadzone removed and rescaled, then RC-style expo.

Every poll writes nothing; every POLL_HZ/LOG_HZ polls one line goes to
~/uav_dataset/controls_<session>.jsonl (D6/H data, used for handling checks).

Spektrum InterLink DX profile (Ben 23 Nov; study.json controls.profile = "interlink",
or "auto" = by device name). Standard Mode 2 (left: throttle + yaw, right: pitch + roll):
  Right stick up/down     forward / back (pitch)        axis 4, up = +
  Right stick left/right  slide left / right (roll)     axis 3, right = +
  Left stick left/right   turn left / right (yaw)       axis 0, right = +
  Left stick up/down      altitude (throttle, no spring): moving it changes the height
                          by alt_per_travel_m per full travel; leaving it holds height.
                          Measured from where it is, so taking control never jumps.  axis 1
  Switch A (button 0)     0 = fly the drone, 1 = camera: right stick tilts / pans the
                          camera and the drone holds position
  Reset (button 13)       recentre the camera
  Other switches / dials  ignored (do not count as operator input)
Operator input: right stick (pitch/roll) and throttle take control back from the agent
(as the Xbox left stick + LB/RB); yaw and the camera do not; switch A counts while flying.
No emergency LB+RB and no Back-hold stop on this profile; the study manager stops a run.
Map a new controller: python3 tools/map_controller.py (--live for raw values).

Check your controller's numbering:
    python3 controller_input.py --detect
"""
import json
import math
import os
import sys
import threading
import time
import urllib.request
from datetime import datetime

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame
try:
    from . import js_joystick
    from .log_time import stamped
except ImportError:                 # run as a script / imported without the package
    import js_joystick
    from log_time import stamped

# Input backend (Ben, 24 Oct): read the controller from /dev/input/js* directly, so it
# works whatever window has focus. UAV_JOY_BACKEND=sdl falls back to pygame/SDL.
JOY_BACKEND = os.environ.get("UAV_JOY_BACKEND", "js")

# ---- Xbox 360 on Linux (xpad driver); confirm with --detect ----
AX_LEFT_X, AX_LEFT_Y = 0, 1
AX_LT = 2
AX_RIGHT_X, AX_RIGHT_Y = 3, 4
AX_RT = 5
BTN_A, BTN_B, BTN_X, BTN_Y = 0, 1, 2, 3
BTN_LB, BTN_RB, BTN_BACK, BTN_START = 4, 5, 6, 7
BTN_L3, BTN_R3 = 9, 10

POLL_HZ = 20
LOG_HZ = 10
DEADZONE = 0.18       # sticks: |v| below this = 0; rescaled to start at 0 at the edge (left stick rests at +0.14 on Ben's pad)
TRIGGER_DEADZONE = 0.05
EXPO = 0.75           # 0 = linear, 1 = cubic; RC-style blend out = (1-e)*x + e*x^3

# Vehicle (D1: M30T caps = PX4 MPC_* params)
MAX_SPEED = 14.0      # m/s horizontal at full stick (Ben 18 Nov: was 23, too sensitive; = agent cruise)
ALT_RATE = 3.0        # m/s climb (RB) / descent (LB)
ACCEL_XY = 3.5        # m/s^2 speeding up (Ben 18 Nov: was 5.0, smoother)
BRAKE_XY = 4.5        # m/s^2 slowing down (Ben 18 Nov: was 8.0; hard stops caused recoil)
ACCEL_Z = 6.0         # m/s^2 vertical ramp (0 -> 3 m/s in 0.5 s)
MAX_YAW_RATE = 45.0   # deg/s at full stick (Ben 7 Nov: was 60; PX4 heading lagged the command, so
                      # velocity rotated by the commanded heading came out sideways)
CROSS_RATIO = 0.35    # minor stick axis ignored below this fraction of the major one
LEASH_XY = 3.0        # max metres the target may lead the drone horizontally (Ben 18 Nov: was 8.0)
LEASH_Z = 3.0
# Ben 18 Nov: "body" = left stick moves the drone relative to its nose (commercial drones);
# "map" = left stick up always moves north on the map, regardless of heading.
STICK_FRAME = "body"
# Ben 18 Nov: every gamepad-feel setting can be overridden in study.json, section "controls"
# (legacy: controls.json). Keys: max_speed_ms, expo, accel_xy, brake_xy, accel_z, alt_rate_ms,
# max_yaw_rate_dps, leash_xy_m, leash_z_m, deadzone, cross_ratio, stick_frame.
try:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import study_config
    _cfg = study_config.section("controls", legacy="controls.json")
except Exception:
    _cfg = {}
MAX_SPEED = float(_cfg.get("max_speed_ms", MAX_SPEED))
EXPO = float(_cfg.get("expo", EXPO))
ACCEL_XY = float(_cfg.get("accel_xy", ACCEL_XY))
BRAKE_XY = float(_cfg.get("brake_xy", BRAKE_XY))
ACCEL_Z = float(_cfg.get("accel_z", ACCEL_Z))
ALT_RATE = float(_cfg.get("alt_rate_ms", ALT_RATE))
MAX_YAW_RATE = float(_cfg.get("max_yaw_rate_dps", MAX_YAW_RATE))
LEASH_XY = float(_cfg.get("leash_xy_m", LEASH_XY))
LEASH_Z = float(_cfg.get("leash_z_m", LEASH_Z))
DEADZONE = float(_cfg.get("deadzone", DEADZONE))
CROSS_RATIO = float(_cfg.get("cross_ratio", CROSS_RATIO))
STICK_FRAME = str(_cfg.get("stick_frame", STICK_FRAME)).lower()
# Ben 23 Nov: controller profile. "auto" = InterLink profile when the device name contains
# "interlink", else the Xbox layout; "xbox" / "interlink" force one; "xbox_legacy" = the
# unchanged pre-23-Nov Xbox code (controller_input_xbox.py), as a backup. back_stop: Back/Select held 2 s stops the session
# (Ben 23 Nov: removed - the study manager starts and stops runs).
PROFILE = str(_cfg.get("profile", "auto")).lower()
BACK_STOP = bool(_cfg.get("back_stop", False))
_il = _cfg.get("interlink") if isinstance(_cfg.get("interlink"), dict) else {}
IL_AX_PITCH = int(_il.get("axis_pitch", 4))
IL_AX_ROLL = int(_il.get("axis_roll", 3))
IL_AX_YAW = int(_il.get("axis_yaw", 0))
IL_AX_THROTTLE = int(_il.get("axis_throttle", 1))
IL_AX_DEV_SLIDER = int(_il.get("dev_slider_axis", 2))    # Ben 24 Nov: test-only speed boost (left rear slider)
DEV_BOOST_MS = 40.0
IL_SIGN = {k: float(_il.get(f"sign_{k}", 1.0)) for k in ("pitch", "roll", "yaw", "throttle")}
IL_ALT_PER_TRAVEL_M = float(_il.get("alt_per_travel_m", 30.0))   # full throttle travel (-1 .. +1 = 2.0) = this many metres
IL_THR_DEADBAND = float(_il.get("throttle_deadband", 0.03))      # ignore throttle noise below this (fraction of +-1)
# Ben 23 Nov 15:50: the relative throttle ran out of travel at the end stop. Pushed into its
# end zone (measured ends: up +0.585, down -0.714) it keeps climbing / descending at the full
# rate while held there. Only after the stick has been moved into the zone while the operator
# flies, so a throttle parked at an end never climbs or takes control on its own.
IL_THR_UP_END = float(_il.get("throttle_up_end", 0.55))      # full climb rate here (measured top +0.585)
IL_THR_DOWN_END = float(_il.get("throttle_down_end", -0.68))  # full descent rate here (measured bottom -0.714)
# Ben 23 Nov 17:02: throttle is a climb/descend RATE around a neutral band (no set height).
IL_THR_CENTER = float(_il.get("throttle_center", 0.0))        # raw value at the middle (live: a1 = 0)
IL_THR_BAND = float(_il.get("throttle_neutral_band", 0.15))   # +-band around centre = hold height
IL_THR_MOVE = float(_il.get("throttle_move", 0.05))           # movement that counts as operator input
IL_THR_EXPO = float(_il.get("throttle_expo", 0.3))            # gentler curve than the sticks
IL_BTN_CAMERA = int(_il.get("camera_switch_button", 0))
IL_BTN_RECENTRE = int(_il.get("recentre_button", 13))
# Ben 23 Nov 16:35: Cancel held 2 s = return home and land (ends the block, as Xbox LB+RB);
# switch H = operator hold: the drone holds position, the agent cannot take over, and only
# the camera works (right stick) until H is switched back.
IL_BTN_HOME = int(_il.get("home_button", 14))
IL_HOME_HOLD_S = float(_il.get("home_hold_s", 2.0))      # Ben 23 Nov 16:39: return home, block continues
IL_END_HOLD_S = float(_il.get("end_hold_s", 5.0))        # held this long: return home and land, block ends
IL_RTH_ALT_M = float(_il.get("rth_alt_m", 25.0))         # climb to this height above the pad before flying home
IL_RTH_SPEED = float(_il.get("rth_speed_ms", 10.0))
IL_BTN_HOLD = int(_il.get("hold_switch_button", 11))
# Ben 24 Nov (N14), InterLink DX switch functions. 3-position switches report a button
# in positions 0 and 2 and none in the middle (controllers/spektrum_interlinkdx_summary.txt).
#   B (1 / - / 2)  speed mode   slow / normal / fast (speed_modes_ms)
#   C (3 / - / 4)  camera tilt  ahead / 45 deg / straight down (camera_tilt_presets_deg)
#   D (5 / - / 6)  height       10 / 20 / 30 m above ground (height_presets_m)
#   F (8 / - / 7)  spotlight    off / normal / wide - read by camera_view.py
#   trims          camera nudges: upper left/right up 21/25, down 20/24 = tilt;
#                  lower left/right left 18/22, right 19/23 = pan
#   I (12)         mouse pointer to the participant portal (study manager /api/focus)
#   wheel spin 16 / 17  camera zoom out / in - read by camera_view.py
# Presets act when the switch is MOVED (not at start-up). Speed, camera and I are not
# operator input for tau; a height preset flies the drone, so it is (it takes control).
_sw = lambda key, dflt: _il.get(key, dflt)
IL_SW_SPEED = _sw("speed_switch_buttons", [1, 2])
IL_SW_TILT = _sw("tilt_switch_buttons", [3, 4])
IL_SW_HEIGHT = _sw("height_switch_buttons", [5, 6])
IL_SPEEDS = [float(v) for v in _sw("speed_modes_ms", [7.0, 14.0, 23.0])]
IL_TILTS = [float(v) for v in _sw("camera_tilt_presets_deg", [0.0, 45.0, 90.0])]
IL_HEIGHTS = [float(v) for v in _sw("height_presets_m", [10.0, 20.0, 30.0])]
IL_TRIM_TILT = {21: -5.0, 25: -5.0, 20: 5.0, 24: 5.0}      # button -> degrees (+ = look further down)
IL_TRIM_PAN = {18: -10.0, 22: -10.0, 19: 10.0, 23: 10.0}
IL_BTN_FOCUS = int(_il.get("focus_button", 12))
MANAGER_URL = os.environ.get("UAV_MANAGER_URL", "http://127.0.0.1:8770")
IL_HOLD_ENABLED = bool(_il.get("hold_switch_enabled", True))
MIN_ALT_M = 1.0       # never command below 1 m
IDLE_RESET_S = 0.5    # stopped and centred this long = next input starts a new burst

EMERGENCY_HOLD_S = 0.5
STOP_HOLD_S = 2.0          # Back/Select held this long stops the whole session (Ben, 23 Oct)
STOP_SCRIPT = os.path.expanduser("~/UAV-Triage/tools/stop_session.sh")
STOP_LOG = os.path.expanduser("~/UAV-Triage/logs/stop_session.log")

# Camera gimbal (degrees). Pitch: 0 = horizon, 90 = straight down.
GIMBAL_PITCH_RANGE = (0.0, 90.0)
GIMBAL_YAW_RANGE = (-90.0, 90.0)
GIMBAL_HOME = (45.0, 0.0)
GIMBAL_RATE = 60.0    # deg/s at full stick


NO_INPUT_RESET = {BTN_LB, BTN_RB}   # bumpers count via the altitude path instead
DATASET_DIR = os.path.expanduser("~/uav_dataset")


def shape(v, deadzone=DEADZONE):
    """Deadzone removed and rescaled to 0..1, then expo."""
    a = abs(v)
    if a < deadzone:
        return 0.0
    x = min(1.0, (a - deadzone) / (1.0 - deadzone))
    y = (1.0 - EXPO) * x + EXPO * x ** 3
    return y if v > 0 else -y


def approach(cur, target, up_rate, down_rate, dt):
    """Move cur toward target; down_rate applies when |target| < |cur| (braking)."""
    rate = down_rate if abs(target) < abs(cur) or cur * target < 0 else up_rate
    step = rate * dt
    if abs(target - cur) <= step:
        return target
    return cur + step if target > cur else cur - step


class ControllerInput:
    def __init__(self, node, joystick=None):
        self.node = node
        self.running = True
        self._joystick = joystick          # injectable for testing
        self._burst = False
        self._idle = 0.0
        self._v = [0.0, 0.0]               # commanded world velocity north, east (m/s)
        self._vz = 0.0                     # commanded climb rate (m/s, + = up)
        self._both_since = None
        self._emergency_sent = False
        self._back_since = None
        self._stop_sent = False
        self._trig_seen_rest = {AX_LT: False, AX_RT: False}
        self._profile = "xbox"             # set on attach (_set_profile)
        self._thr_ref = None               # InterLink throttle: position the last height change was measured from
        self._alt_pending = 0.0            # metres still to climb (+) / descend (-)
        self._thr_armed = False            # throttle rate active (been neutral or moved since takeover)
        self._home_since = None            # Cancel held time
        self._home_sent = False
        self._hold = False                 # H switch hold active
        self._rth = None                   # operator return home: list of (east, north) via-points
        self._thr_prev = None
        self._log_every = max(1, POLL_HZ // LOG_HZ)
        self._tick = 0
        self._log_path = None
        self._last = {}
        if not hasattr(node, "gimbal_cmd"):
            node.gimbal_cmd = list(GIMBAL_HOME)
        self._thread = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self.running = False

    def _log(self, msg):
        try:
            self.node.get_logger().info(msg)
        except Exception:
            print(msg)

    def _set_profile(self, j):
        name = ""
        try:
            name = j.get_name() or ""
        except Exception:
            pass
        p = PROFILE if PROFILE in ("xbox", "interlink") else ("interlink" if "interlink" in name.lower() else "xbox")
        self._profile, self._thr_ref, self._alt_pending = p, None, 0.0
        self._log(f"[CONTROLLER] profile: {p} ({name})")
        return p

    def _take_control(self):
        try:
            self.node.operator_input("controller")
        except Exception as e:
            self._log(f"[CONTROLLER] operator_input error: {e!r}")

    # ---------- raw input ----------
    def _axis(self, j, idx):
        return j.get_axis(idx) if idx < j.get_numaxes() else 0.0

    def _trigger(self, j, idx):
        """0..1. Triggers rest at -1 on xpad; some drivers report 0 until first
        moved, so a trigger is ignored until it has been seen at rest."""
        raw = self._axis(j, idx)
        if raw <= -0.9:
            self._trig_seen_rest[idx] = True
        if not self._trig_seen_rest.get(idx, False):
            return 0.0
        v = (raw + 1.0) / 2.0
        return 0.0 if v < TRIGGER_DEADZONE else v

    def _in_manual(self):
        return getattr(getattr(self.node, "drone_state", None), "name", "") == "MANUAL"

    def _commanded_yaw(self):
        """Heading the pilot script last sent to PX4, so takeover keeps it."""
        n = self.node
        if getattr(n, "manual_yaw", None) is not None and self._in_manual():
            return n.manual_yaw
        return float(getattr(n, "last_sp_yaw", 0.0) or 0.0)

    # ---------- flight ----------
    def _fly(self, fwd, right, up, turn, dt):
        n = self.node
        if not self._in_manual() and not (fwd or right or up):
            # Ben 18 Nov: only the LEFT stick and the altitude bumpers (LB/RB) take control
            # back from the agent; triggers, the camera stick and buttons do not.
            fwd = right = up = turn = 0.0
        active = bool(fwd or right or up or turn)
        n.manual_stick_active = bool(fwd or right)     # pilot: velocity mode while the stick is held
        now = time.time()

        if active and not self._burst:
            start_yaw = self._commanded_yaw()
            self._take_control()                   # MANUAL takeover + logging, target not moved
            if hasattr(n, "loitering"):
                n.loitering = False
            n.manual_yaw = start_yaw
            cur = list(n.current_pos)
            n.target_pos[0], n.target_pos[1] = cur[0], cur[1]
            # auto-launch (Ben 24 Oct): before control is live keep the 5 m launch height
            live = getattr(n, "_control_live", lambda: True)()
            n.target_pos[2] = cur[2] if live else min(cur[2], n.target_pos[2])
            self._v = [0.0, 0.0]
            self._vz = 0.0
            self._burst = True

        if not self._burst:
            if not self._in_manual() and hasattr(n, "manual_yaw"):
                n.manual_yaw = None                # agent flying: it controls heading
            n.manual_vel = None
            return

        if active:
            n.last_key_time = now                  # keeps the agent from taking over
            self._idle = 0.0

        # Yaw
        if turn:
            yaw = n.manual_yaw + turn * math.radians(MAX_YAW_RATE) * dt
            n.manual_yaw = math.atan2(math.sin(yaw), math.cos(yaw))

        # Desired body velocity -> world (PX4 yaw: 0 = north, + = clockwise)
        c, s = math.cos(n.manual_yaw), math.sin(n.manual_yaw)
        if STICK_FRAME == "map":                    # stick up = north on the map, whatever the heading
            c, s = 1.0, 0.0
        vmax = min(MAX_SPEED, getattr(self, "_speed_cap", None) or MAX_SPEED)   # N14 speed mode (switch B)
        if getattr(self, "_dev_boost", False):              # Ben 24 Nov: test-run speed boost (left slider)
            vmax = DEV_BOOST_MS
        vf, vr = fwd * vmax, right * vmax
        want = [c * vf - s * vr, s * vf + c * vr]
        wn = math.hypot(*want)
        if wn > vmax:                               # forward + slide combined: cap the total, not each axis
            want = [w * vmax / wn for w in want]
        self._v = [approach(self._v[i], want[i], ACCEL_XY, BRAKE_XY, dt) for i in range(2)]
        self._vz = approach(self._vz, up * ALT_RATE, ACCEL_Z, ACCEL_Z, dt)

        # Advance the target along the commanded velocity, leashed to the drone
        cur, t = n.current_pos, n.target_pos
        t[0] += self._v[0] * dt
        t[1] += self._v[1] * dt
        t[2] -= self._vz * dt                       # NED: up = negative
        if not (fwd or right):
            # Ben 18 Nov (recoil): stick centred -> aim at where the drone will stop at the
            # braking rate, instead of a point up to LEASH_XY ahead that PX4 overshoots and
            # pulls back from.
            sp = math.hypot(*self._v)
            k = sp / (2.0 * BRAKE_XY)
            t[0], t[1] = cur[0] + self._v[0] * k, cur[1] + self._v[1] * k
        dx, dy = t[0] - cur[0], t[1] - cur[1]
        d = math.hypot(dx, dy)
        if d > LEASH_XY:
            t[0] = cur[0] + dx * LEASH_XY / d
            t[1] = cur[1] + dy * LEASH_XY / d
        dz = t[2] - cur[2]
        if abs(dz) > LEASH_Z:
            t[2] = cur[2] + math.copysign(LEASH_Z, dz)
        # never below MIN_ALT_M above the ground (local frame starts on the rooftop pad)
        floor_z = getattr(n, "home_roof_m", 0.0) - MIN_ALT_M
        if t[2] > floor_z:
            t[2] = floor_z
        n.manual_vel = [self._v[0], self._v[1], -self._vz]

        stopped = not active and math.hypot(*self._v) < 0.05 and abs(self._vz) < 0.05
        if stopped:
            self._idle += dt
            n.manual_vel = [0.0, 0.0, 0.0]
            if self._idle > IDLE_RESET_S:
                self._burst = False

    # ---------- camera ----------
    def _camera(self, pitch_in, yaw_in, recentre, dt):
        g = self.node.gimbal_cmd
        if recentre:
            g[0], g[1] = GIMBAL_HOME
            if getattr(self, "_tilt_pos", None) is not None:      # Ben 24 Nov: Reset -> switch C's tilt, pan centred
                g[0] = IL_TILTS[self._tilt_pos]
            return
        g[0] = min(GIMBAL_PITCH_RANGE[1], max(GIMBAL_PITCH_RANGE[0], g[0] + pitch_in * GIMBAL_RATE * dt))
        g[1] = min(GIMBAL_YAW_RANGE[1], max(GIMBAL_YAW_RANGE[0], g[1] + yaw_in * GIMBAL_RATE * dt))

    # ---------- one poll ----------
    def step(self, j, prev, dt):
        """One polling cycle. Returns the current button states."""
        buttons = [j.get_button(i) for i in range(j.get_numbuttons())]
        # Back/Select held STOP_HOLD_S: stop the whole session (replaces dashboard Q Q).
        # Checked before block_ended so a finished block can still be closed.
        if self._profile == "interlink":
            return self._step_interlink(j, buttons, prev, dt)
        if BACK_STOP and BTN_BACK < len(buttons) and buttons[BTN_BACK]:
            self._back_since = (self._back_since or 0.0) + dt
            if not self._stop_sent and self._back_since >= STOP_HOLD_S - 1e-6:
                self._stop_sent = True
                self._log("[CONTROLLER] Back held 2 s → stopping the session")
                self._event("session_stop", "Back held 2 s")
                self._stop_session()
        else:
            self._back_since = None
        if getattr(self.node, "block_ended", False):
            # Ben 24 Oct 19:12: any stick, trigger or button takes control back from an
            # agent battery return / landing (never forced on the operator).
            reclaim = getattr(self.node, "can_reclaim", lambda: False)()
            if reclaim:
                reclaim = (any(shape(self._axis(j, a)) for a in (AX_LEFT_X, AX_LEFT_Y))
                           or any(i < len(buttons) and buttons[i] for i in (BTN_RB, BTN_LB)))   # left stick or LB/RB
            if not reclaim:
                return buttons                     # block over: ignore all other input
            self.node.operator_reclaim()

        def held(i):
            return i < len(buttons) and bool(buttons[i])

        def pressed(i):
            return held(i) and not (i < len(prev) and prev[i])

        lb, rb = held(BTN_LB), held(BTN_RB)
        now = time.time()

        # Emergency: both bumpers held EMERGENCY_HOLD_S
        if lb and rb:
            self._both_since = (self._both_since or 0.0) + dt     # held time (loop clock)
            if not self._emergency_sent and self._both_since >= EMERGENCY_HOLD_S - 1e-6:
                self._emergency_sent = True
                self._log("[CONTROLLER] LB+RB held → emergency return home and land")
                self.node.emergency_return()
                return buttons
        else:
            self._both_since = None
            self._emergency_sent = False

        fwd = -shape(self._axis(j, AX_LEFT_Y))     # pygame Y is negative when pushed up
        # Ben 7 Nov (N1b): left stick left/right = roll (sideways), triggers = yaw
        right = shape(self._axis(j, AX_LEFT_X))
        turn = self._trigger(j, AX_RT) - self._trigger(j, AX_LT)
        turn = (1.0 - EXPO) * turn + EXPO * turn ** 3      # Ben 18 Nov: same expo as the sticks
        # Ben 7 Nov (N1): forward and sideways share one thumbstick; small unintended
        # sideways deflection while pushing forward made the drone drift/roll. Drop the
        # minor axis while it is under CROSS_RATIO of the major one.
        if abs(right) < CROSS_RATIO * abs(fwd):
            right = 0.0
        elif abs(fwd) < CROSS_RATIO * abs(right):
            fwd = 0.0
        up = 0.0 if (lb and rb) else (1.0 if rb else (-1.0 if lb else 0.0))
        cam_pitch = shape(self._axis(j, AX_RIGHT_Y))   # stick down = look further down
        cam_yaw = shape(self._axis(j, AX_RIGHT_X))

        self._fly(fwd, right, up, turn, dt)
        self._camera(cam_pitch, cam_yaw, pressed(BTN_R3), dt)

        # A1: camera stick and any other button count as operator input
        other_press = any(pressed(i) for i in range(len(buttons)) if i not in NO_INPUT_RESET)
        # (If the agent is flying, the pilot's loop sees the fresh input time and
        # hands control back, the same path the old button handling used.)
        # Ben 18 Nov: the camera stick no longer counts as operator input, and buttons only
        # while the operator is flying (they never take control back from the agent).
        if other_press and self._in_manual() and hasattr(self.node, "last_key_time"):
            self.node.last_key_time = now

        self._last = {"lx": round(self._axis(j, AX_LEFT_X), 3), "ly": round(self._axis(j, AX_LEFT_Y), 3),
                      "rx": round(self._axis(j, AX_RIGHT_X), 3), "ry": round(self._axis(j, AX_RIGHT_Y), 3),
                      "lt": round(self._trigger(j, AX_LT), 3), "rt": round(self._trigger(j, AX_RT), 3),
                      "buttons": [i for i, b in enumerate(buttons) if b]}
        self._tick += 1
        if self._tick % self._log_every == 0:
            self._write_log()
        return buttons

    # ---------- InterLink DX (Ben 23 Nov) ----------
    def _throttle_up(self, j, dt, use):
        """Ben 23 Nov 17:02: throttle = climb RATE, not a height. Above the neutral band
        climbs, below descends (faster the further out), inside it holds height.
        The stick does not spring back, so it only commands while 'armed': after it has been
        in the neutral band, or moved, since the operator took control. A stick parked
        off-centre therefore never climbs/descends or takes control on its own; moving it
        while the agent flies takes control (returns a non-zero command)."""
        thr = IL_SIGN["throttle"] * self._axis(j, IL_AX_THROTTLE) - IL_THR_CENTER
        if self._thr_ref is None:
            self._thr_ref = thr
        moved = abs(thr - self._thr_ref) >= IL_THR_MOVE
        neutral = abs(thr) <= IL_THR_BAND
        if not use or not self._in_manual() and not moved:
            if not use or not self._in_manual():
                self._thr_armed = False
                self._thr_ref = thr
            return 0.0
        if not self._in_manual():
            self._thr_armed = True
            self._thr_ref = thr
            return 1e-3 if neutral else (0.3 if thr > 0 else -0.3)   # moved while the agent flies: take control
        if neutral or moved:
            self._thr_armed = True
        if not self._thr_armed or neutral:
            if neutral:
                self._thr_ref = thr
            return 0.0
        self._thr_ref = thr
        end = IL_THR_UP_END - IL_THR_CENTER if thr > 0 else IL_THR_CENTER - IL_THR_DOWN_END
        x = min(1.0, (abs(thr) - IL_THR_BAND) / max(0.05, end - IL_THR_BAND))
        x = (1.0 - IL_THR_EXPO) * x + IL_THR_EXPO * x ** 3
        return x if thr > 0 else -x

    # ---------- operator return home (Cancel held 2 s) ----------
    def _rth_start(self):
        n = self.node
        if not hasattr(n, "current_pos"):
            return
        e, no = float(n.current_pos[1]), float(n.current_pos[0])
        via = []
        try:
            if getattr(n, "cond", None) is not None and n.cond.ok:
                via = list(n.cond.detour((e, no), (0.0, 0.0)) or [])    # around no-fly zones
        except Exception as ex:
            self._log(f"[CONTROLLER] RTH detour error: {ex!r}")
        self._rth = [tuple(p) for p in via] + [(0.0, 0.0)]
        n.operator_rth = True
        self._log(f"[CONTROLLER] Cancel held 2 s -> return home ({len(via)} detour points)")
        self._event("operator_return_home", f"started, {len(via)} detour points")

    def _rth_stop(self, why):
        if self._rth is None:
            return
        self._rth = None
        n = self.node
        n.operator_rth = False
        if hasattr(n, "last_key_time"):
            n.last_key_time = time.time()          # tau restarts now
        if why:
            self._event("operator_return_home", why)

    def _rth_inputs(self, dt):
        """Stick-equivalent inputs that fly the RTH path: climb to IL_RTH_ALT_M, then
        fly the via-points at IL_RTH_SPEED, turning to face the direction of travel;
        stop over home and hover (the operator then flies or the agent takes over)."""
        n = self.node
        cur = n.current_pos
        alt = -float(cur[2])
        if alt < IL_RTH_ALT_M - 1.0:
            return 0.0, 0.0, 1.0, 0.0
        while len(self._rth) > 1 and math.hypot(self._rth[0][0] - cur[1], self._rth[0][1] - cur[0]) < 6.0:
            self._rth.pop(0)
        ge, gn = self._rth[0]
        de, dn = ge - float(cur[1]), gn - float(cur[0])
        d = math.hypot(de, dn)
        if len(self._rth) == 1 and d < 2.0 and math.hypot(*self._v) < 0.5:
            self._rth_stop("arrived over home")
            return 0.0, 0.0, 0.0, 0.0
        sp = min(IL_RTH_SPEED, math.sqrt(2.0 * BRAKE_XY * 0.8 * d)) if len(self._rth) == 1 else IL_RTH_SPEED
        vn, ve = dn / max(d, 1e-6) * sp, de / max(d, 1e-6) * sp
        yaw = getattr(n, "manual_yaw", None)
        yaw = self._commanded_yaw() if yaw is None else yaw
        c, s = math.cos(yaw), math.sin(yaw)
        fwd = (c * vn + s * ve) / MAX_SPEED
        right = (-s * vn + c * ve) / MAX_SPEED
        turn = 0.0
        if d > 8.0:
            err = math.atan2(math.sin(math.atan2(ve, vn) - yaw), math.cos(math.atan2(ve, vn) - yaw))
            turn = max(-1.0, min(1.0, err / math.radians(30.0)))
        lim = lambda x: max(-1.0, min(1.0, x))
        return lim(fwd), lim(right), 0.0, turn

    def _set_hold(self, on):
        """H switch: take control and hold position (agent off), or release the hold.
        Switching either way counts as operator input (tau restarts when H is released)."""
        n = self.node
        if on == self._hold:
            return
        self._hold = on
        if on:
            self._rth_stop("cancelled by the hold switch")
            self._take_control()                       # agent flying -> MANUAL (logged by the pilot)
            if hasattr(n, "current_pos") and hasattr(n, "target_pos"):
                cur = list(n.current_pos)
                n.target_pos[0], n.target_pos[1] = cur[0], cur[1]
                live = getattr(n, "_control_live", lambda: True)()
                n.target_pos[2] = cur[2] if live else min(cur[2], n.target_pos[2])
            self._v, self._vz, self._burst = [0.0, 0.0], 0.0, False
            n.manual_vel = None
            n.manual_stick_active = False
        n.operator_hold = on
        if hasattr(n, "last_key_time"):
            n.last_key_time = time.time()
        self._event("operator_hold", "ON (agent off, flight controls off)" if on else "OFF")

    @staticmethod
    def _pos3(buttons, pair):
        """3-position switch: 0 if the first button is on, 2 if the second, else 1 (middle)."""
        a, b = pair
        if a < len(buttons) and buttons[a]:
            return 0
        if b < len(buttons) and buttons[b]:
            return 2
        return 1

    def _focus_portal(self):
        def go():
            try:
                req = urllib.request.Request(MANAGER_URL + "/api/focus", data=b"{}",
                                             headers={"Content-Type": "application/json"})
                urllib.request.urlopen(req, timeout=3).read()
            except Exception as e:
                self._log(f"[CONTROLLER] I button: study manager not reachable ({e!r})")
        threading.Thread(target=go, daemon=True).start()
        self._event("focus_portal", "I button")

    def _switch_functions(self, buttons):
        """N14: act on switch MOVES only. Returns an altitude command (-1..1) while a
        height preset is being flown, else None."""
        n = self.node
        cur = {"speed": self._pos3(buttons, IL_SW_SPEED), "tilt": self._pos3(buttons, IL_SW_TILT),
               "height": self._pos3(buttons, IL_SW_HEIGHT)}
        last = getattr(self, "_sw_last", None)
        self._sw_last = cur
        self._tilt_pos = cur["tilt"]
        # Ben 24 Nov: switch positions for the study manager (shown to the experimenter only)
        on = lambda i: i < len(buttons) and bool(buttons[i])
        n.switch_state = {
            "A": "camera" if on(IL_BTN_CAMERA) else "fly",
            "B": ("slow", "normal", "fast")[cur["speed"]] + f" {IL_SPEEDS[cur['speed']]:.0f} m/s",
            "C": ("ahead", "45 deg", "down")[cur["tilt"]],
            "D": f"{IL_HEIGHTS[cur['height']]:.0f} m",
            "F": ("off", "normal", "wide")[0 if on(8) else 2 if on(7) else 1],
            "G": ("1x", "2x", "3x")[0 if on(10) else 2 if on(9) else 1] + " zoom",
            "H": "HOLD" if getattr(n, "operator_hold", False) else ("on" if on(IL_BTN_HOLD) else "off"),
            "Dev": "40 m/s" if getattr(self, "_dev_boost", False) else "off",
        }
        if last is None:                                   # first poll: remember positions only
            self._speed_cap = IL_SPEEDS[cur["speed"]]
            self._btn_last = list(buttons)
            return None
        if cur["speed"] != last["speed"]:
            self._speed_cap = IL_SPEEDS[cur["speed"]]
            self._event("speed_mode", f"{('slow', 'normal', 'fast')[cur['speed']]} {self._speed_cap:.0f} m/s")
        if cur["tilt"] != last["tilt"] and hasattr(n, "gimbal_cmd"):
            n.gimbal_cmd[0] = IL_TILTS[cur["tilt"]]
            self._event("camera_tilt_preset", f"{IL_TILTS[cur['tilt']]:.0f} deg")
        if cur["height"] != last["height"] and not getattr(n, "block_ended", False):
            self._alt_goal = IL_HEIGHTS[cur["height"]]
            self._event("height_preset", f"{self._alt_goal:.0f} m")
        bl = getattr(self, "_btn_last", [0] * len(buttons))
        self._btn_last = list(buttons)
        rise = lambda i: i < len(buttons) and buttons[i] and not (i < len(bl) and bl[i])
        if hasattr(n, "gimbal_cmd"):
            for b, d in IL_TRIM_TILT.items():
                if rise(b):
                    n.gimbal_cmd[0] = min(GIMBAL_PITCH_RANGE[1], max(GIMBAL_PITCH_RANGE[0], n.gimbal_cmd[0] + d))
            for b, d in IL_TRIM_PAN.items():
                if rise(b):
                    n.gimbal_cmd[1] = min(GIMBAL_YAW_RANGE[1], max(GIMBAL_YAW_RANGE[0], n.gimbal_cmd[1] + d))
        if rise(IL_BTN_FOCUS):
            self._focus_portal()
        goal = getattr(self, "_alt_goal", None)
        if goal is None or not hasattr(n, "current_pos"):
            return None
        agl = -float(n.current_pos[2]) + float(getattr(n, "home_roof_m", 0.0))
        err = goal - agl
        if abs(err) < 0.3:
            self._alt_goal = None
            return None
        return max(-1.0, min(1.0, err / 3.0))

    def _step_interlink(self, j, buttons, prev, dt):
        def held(i):
            return i < len(buttons) and bool(buttons[i])

        def changed(i):
            return i < len(buttons) and (i >= len(prev) or bool(buttons[i]) != bool(prev[i]))

        fwd = shape(IL_SIGN["pitch"] * self._axis(j, IL_AX_PITCH))
        right = shape(IL_SIGN["roll"] * self._axis(j, IL_AX_ROLL))
        turn = shape(IL_SIGN["yaw"] * self._axis(j, IL_AX_YAW))
        camera_mode = held(IL_BTN_CAMERA)
        n = self.node
        preset_up = self._switch_functions(buttons)
        # Ben 24 Nov: TEST RUNS ONLY - left rear slider (axis 2) at its -1 end = speed boost:
        # the stick's top speed becomes DEV_BOOST_MS (PX4 cap raised to 40 in test runs only).
        boost = bool(getattr(n, "dev_test", False)) and self._axis(j, IL_AX_DEV_SLIDER) <= -0.9
        if boost != getattr(self, "_dev_boost", False):
            self._event("dev_speed_boost", f"{DEV_BOOST_MS:.0f} m/s" if boost else "off")
        self._dev_boost = boost

        # Ben 23 Nov 16:54: Cancel held 2 s = return home, land, block ends (as Xbox LB+RB).
        # Held 5 s = close the program (tools/stop_session.sh: stop, archive, grade).
        # Checked before block_ended, so a finished block can still be closed.
        if held(IL_BTN_HOME):
            self._home_since = (self._home_since or 0.0) + dt
            if self._home_sent != "stop" and self._home_since >= IL_END_HOLD_S - 1e-6:
                self._home_sent = "stop"
                self._log("[CONTROLLER] Cancel held 5 s -> closing the session (stop_session.sh)")
                self._event("session_stop", "Cancel held 5 s")
                self._stop_session()
                return buttons
            if not self._home_sent and self._home_since >= IL_HOME_HOLD_S - 1e-6:
                self._home_sent = "home"
                if not getattr(n, "block_ended", False):
                    self._rth_stop(None)
                    self._set_hold(False)
                    self._log("[CONTROLLER] Cancel held 2 s -> return home and land (block ends)")
                    self._event("return_home_end_block", "Cancel held 2 s")
                    n.emergency_return()
        else:
            self._home_since, self._home_sent = None, False

        # Switch H: operator hold
        want_hold = IL_HOLD_ENABLED and held(IL_BTN_HOLD) and not getattr(n, "block_ended", False)
        if want_hold != self._hold:
            self._set_hold(want_hold)
        if self._hold:
            self._alt_goal = None                  # no height preset while holding
            self._throttle_up(j, dt, use=False)    # re-reference: no jump when H is released
            self._fly(0.0, 0.0, 0.0, 0.0, dt)
            self._camera(-fwd, right, held(IL_BTN_RECENTRE) and changed(IL_BTN_RECENTRE), dt)
            self._last = {"pitch": round(self._axis(j, IL_AX_PITCH), 3), "roll": round(self._axis(j, IL_AX_ROLL), 3),
                          "yaw": round(self._axis(j, IL_AX_YAW), 3), "thr": round(self._axis(j, IL_AX_THROTTLE), 3),
                          "camera_mode": True, "operator_hold": True,
                          "buttons": [i for i, b in enumerate(buttons) if b], "profile": "interlink"}
            self._tick += 1
            if self._tick % self._log_every == 0:
                self._write_log()
            return buttons

        if getattr(self.node, "block_ended", False):
            reclaim = getattr(self.node, "can_reclaim", lambda: False)()
            thr = IL_SIGN["throttle"] * self._axis(j, IL_AX_THROTTLE)
            moved = self._thr_ref is not None and abs(thr - self._thr_ref) >= IL_THR_DEADBAND
            if reclaim and not camera_mode and (fwd or right or moved):
                self.node.operator_reclaim()
            else:
                self._thr_ref = thr                 # block over: follow the stick, no jump later
                return buttons

        if self._rth is not None:
            thr = IL_SIGN["throttle"] * self._axis(j, IL_AX_THROTTLE)
            thr_moved = self._thr_ref is not None and abs(thr - self._thr_ref) >= IL_THR_DEADBAND
            if (fwd or right or turn or thr_moved) and not camera_mode:
                self._rth_stop("cancelled by the operator")
            else:
                self._throttle_up(j, dt, use=False)
                f2, r2, u2, t2 = self._rth_inputs(dt)
                self._fly(f2, r2, u2, t2, dt)
                if camera_mode:
                    self._camera(-fwd, right, held(IL_BTN_RECENTRE) and changed(IL_BTN_RECENTRE), dt)
                fwd = right = turn = 0.0
        if self._rth is not None:
            pass
        elif camera_mode:
            # camera: right stick tilts (down = look further down) / pans; drone holds
            self._throttle_up(j, dt, use=False)
            self._fly(0.0, 0.0, 0.0, 0.0, dt)
            self._camera(-fwd, right, held(IL_BTN_RECENTRE) and changed(IL_BTN_RECENTRE), dt)
        else:
            if abs(right) < CROSS_RATIO * abs(fwd):
                right = 0.0
            elif abs(fwd) < CROSS_RATIO * abs(right):
                fwd = 0.0
            up = self._throttle_up(j, dt, use=True)
            if up:
                self._alt_goal = None                      # throttle overrides a height preset
            elif preset_up is not None:
                up = preset_up
            self._fly(fwd, right, up, turn, dt)
            if held(IL_BTN_RECENTRE) and changed(IL_BTN_RECENTRE):
                self._camera(0.0, 0.0, True, dt)
        if not self._in_manual():
            self._alt_pending = 0.0                 # agent flying: throttle moves only re-reference
        # flipping switch A counts as operator input while the operator flies
        if changed(IL_BTN_CAMERA) and self._in_manual() and hasattr(self.node, "last_key_time"):
            self.node.last_key_time = time.time()

        self._last = {"pitch": round(self._axis(j, IL_AX_PITCH), 3), "roll": round(self._axis(j, IL_AX_ROLL), 3),
                      "yaw": round(self._axis(j, IL_AX_YAW), 3), "thr": round(self._axis(j, IL_AX_THROTTLE), 3),
                      "camera_mode": camera_mode, "alt_pending_m": round(self._alt_pending, 2),
                      "buttons": [i for i, b in enumerate(buttons) if b], "profile": "interlink"}
        self._tick += 1
        if self._tick % self._log_every == 0:
            self._write_log()
        return buttons

    # ---------- controls log ----------
    def _write_log(self):
        n = self.node
        t0 = getattr(n, "flight_start_time", None)
        if t0 is None:
            return
        try:
            if self._log_path is None:
                os.makedirs(DATASET_DIR, exist_ok=True)
                sid = datetime.fromtimestamp(t0).strftime("%Y%m%d_%H%M%S")
                self._log_path = os.path.join(DATASET_DIR, f"controls_{sid}.jsonl")
            mv = getattr(n, "manual_vel", None)
            rec = {"t_s": round(time.time() - t0, 3),
                   "state": getattr(getattr(n, "drone_state", None), "value", None),
                   **self._last,
                   "cmd_vel_ned": [round(v, 3) for v in mv] if mv else None,
                   "yaw_sp_deg": round(math.degrees(n.manual_yaw), 2) if getattr(n, "manual_yaw", None) is not None else None,
                   "gimbal_pitch_deg": round(n.gimbal_cmd[0], 2), "gimbal_yaw_deg": round(n.gimbal_cmd[1], 2),
                   "pos_ned": [round(float(v), 2) for v in n.current_pos] if hasattr(n, "current_pos") else None}
            with open(self._log_path, "a") as f:
                f.write(json.dumps(stamped(rec)) + "\n")
        except Exception as e:
            self._log(f"[CONTROLLER] log error: {e!r}")

    # ---------- thread ----------
    # Hot-plug (Ben, 23 Oct): the controller may be missing at start or be
    # unplugged / lose its wireless link. The thread keeps running: while no
    # controller is attached it rescans every RESCAN_S; on disconnect it stops
    # all flight input (the drone brakes and holds) and waits for reconnection.
    RESCAN_S = 1.0

    def _attach(self):
        """Open the first controller, or None."""
        if JOY_BACKEND == "js" and js_joystick.devices():
            j = js_joystick.open_first()
            if j is None:
                return None
            self._log(f"[CONTROLLER] Connected: {j.get_name()} via {j.path} "
                      f"({j.get_numaxes()} axes, {j.get_numbuttons()} buttons; focus-independent)")
            self._event("controller_connected", j.get_name())
            self._set_profile(j)
            return j
        pygame.joystick.quit()
        pygame.joystick.init()
        if pygame.joystick.get_count() == 0:
            return None
        j = pygame.joystick.Joystick(0)
        j.init()
        self._log(f"[CONTROLLER] Connected: {j.get_name()} "
                  f"({j.get_numaxes()} axes, {j.get_numbuttons()} buttons)")
        self._event("controller_connected", j.get_name())
        self._set_profile(j)
        return j

    def _detach(self, why):
        self._log(f"[CONTROLLER] Disconnected ({why}) — no flight input until it is reconnected")
        self._event("controller_disconnected", why)
        n = self.node
        # stop commanding motion: the drone brakes to a hold at its position
        self._v, self._vz, self._burst = [0.0, 0.0], 0.0, False
        self._both_since, self._emergency_sent = None, False
        self._trig_seen_rest = {AX_LT: False, AX_RT: False}
        if hasattr(n, "manual_vel"):
            n.manual_vel = None
        if hasattr(n, "current_pos") and hasattr(n, "target_pos") and self._in_manual():
            cur = list(n.current_pos)
            n.target_pos[0], n.target_pos[1] = cur[0], cur[1]
            # auto-launch (Ben 24 Oct): before control is live keep the 5 m launch height
            live = getattr(n, "_control_live", lambda: True)()
            n.target_pos[2] = cur[2] if live else min(cur[2], n.target_pos[2])

    def _stop_session(self):
        """Run tools/stop_session.sh detached: it SIGINTs the pilot (this process),
        so it must not be a child that dies with it."""
        import subprocess
        try:
            os.makedirs(os.path.dirname(STOP_LOG), exist_ok=True)
            with open(STOP_LOG, "a") as log:
                subprocess.Popen(["bash", STOP_SCRIPT], stdout=log, stderr=subprocess.STDOUT,
                                 stdin=subprocess.DEVNULL, start_new_session=True)
        except Exception as e:
            self._log(f"[CONTROLLER] could not start stop_session.sh: {e!r}")

    def _event(self, kind, detail):
        """Connection events go into the pilot's event log (and from there the decision records)."""
        try:
            self.node.log_event(f"[CONTROLLER] {kind}: {detail}")
        except Exception:
            pass

    def _loop(self):
        if self._joystick is not None:          # test path: injected joystick, no hot-plug
            j, prev, last = self._joystick, [0] * self._joystick.get_numbuttons(), time.time()
            self._set_profile(j)
            while self.running:
                now = time.time(); dt = min(0.2, max(1e-3, now - last)); last = now
                prev = self.step(j, prev, dt)
                time.sleep(1.0 / POLL_HZ)
            return
        pygame.display.init()
        j, prev, next_scan, warned = None, [], 0.0, False
        last = time.time()
        while self.running:
            now = time.time()
            if j is None:
                if now >= next_scan:
                    next_scan = now + self.RESCAN_S
                    j = self._attach()
                    if j is None and not warned:
                        self._log("[CONTROLLER] No controller found — waiting for one to be connected")
                        self._event("controller_missing", "waiting")
                        warned = True
                    if j is not None:
                        prev, warned, last = [0] * j.get_numbuttons(), False, time.time()
                if j is None:
                    time.sleep(0.2)
                    continue
            removed = False
            if not isinstance(j, js_joystick.JsJoystick):
                for ev in pygame.event.get():
                    if ev.type == getattr(pygame, "JOYDEVICEREMOVED", -1):
                        removed = True
            try:
                if removed or not j.get_init():
                    raise pygame.error("device removed")
                dt = min(0.2, max(1e-3, now - last))
                last = now
                prev = self.step(j, prev, dt)
            except pygame.error as e:
                self._detach(str(e))
                j, next_scan = None, time.time() + self.RESCAN_S
                continue
            time.sleep(1.0 / POLL_HZ)


# Ben 23 Nov: backup = the unchanged pre-InterLink Xbox code (controller_input_xbox.py),
# loaded from the source folder when study.json controls.profile = "xbox_legacy".
if PROFILE in ("xbox_legacy", "legacy"):
    import importlib.util as _ilu
    _src = os.path.dirname(os.path.realpath(__file__))
    if not os.path.exists(os.path.join(_src, "controller_input_xbox.py")):
        _src = os.path.expanduser("~/UAV-Triage/ros_ws/src/uav_control/uav_control")
    sys.path.insert(0, _src)
    _spec = _ilu.spec_from_file_location("controller_input_xbox", os.path.join(_src, "controller_input_xbox.py"))
    _legacy = _ilu.module_from_spec(_spec)
    _spec.loader.exec_module(_legacy)
    ControllerInput = _legacy.ControllerInput          # noqa: F811
    print("[CONTROLLER] profile: xbox_legacy (controller_input_xbox.py)")


def _detect():
    pygame.display.init(); pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        sys.exit("No controller found.")
    j = pygame.joystick.Joystick(0); j.init()
    print(f"{j.get_name()}: {j.get_numaxes()} axes, {j.get_numbuttons()} buttons. Ctrl+C to exit.")
    print("Move ONE stick/trigger at a time; note which axis number changes.")
    last = None
    try:
        while True:
            pygame.event.pump()
            axes = tuple(round(j.get_axis(i), 1) for i in range(j.get_numaxes()))
            btns = [i for i in range(j.get_numbuttons()) if j.get_button(i)]
            state = (axes, tuple(btns))
            if state != last:
                print("axes " + " ".join(f"{i}:{v:+.1f}" for i, v in enumerate(axes)), "| buttons", btns)
                last = state
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass


def _detect_js():
    j = js_joystick.open_first()
    if j is None:
        sys.exit(f"No readable /dev/input/js* device ({js_joystick.devices() or 'none present'}).")
    print(f"{j.get_name()} ({j.path}): {j.get_numaxes()} axes, {j.get_numbuttons()} buttons. Ctrl+C to exit.")
    print("Same numbering as --detect should appear; move ONE control at a time.")
    last = None
    try:
        while j.get_init():
            axes = tuple(round(j.get_axis(i), 1) for i in range(j.get_numaxes()))
            btns = [i for i in range(j.get_numbuttons()) if j.get_button(i)]
            if (axes, tuple(btns)) != last:
                print("axes " + " ".join(f"{i}:{v:+.1f}" for i, v in enumerate(axes)), "| buttons", btns)
                last = (axes, tuple(btns))
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    if "--detect-js" in sys.argv:
        _detect_js()
    elif "--detect" in sys.argv:
        _detect()
    else:
        print(__doc__)

#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    BatteryStatus,
    EstimatorStatusFlags,
)
import time
import subprocess
import urllib.request
import re
import json
import math
import threading
import os
import sys
import hashlib
import inspect
from nofly_monitor import NoFlyMonitor
from session_config import load_session
from run_meta import write_meta
from inaction_log import InactionLog
from battery_model import BatterySystem, load_config as load_battery_config
from hazards import ConditionMonitor, load_config as load_condition_config
from agent_planner import Planner, load_config as load_agent_config
from log_time import stamped
import flood_prompt
import ai_prompt
from px4_battery_display import PX4BatteryDisplay
import call_sets
from datetime import datetime
from enum import Enum
from uav_control.controller_input import ControllerInput

# ============================================================
#  INTENT DEFINITIONS
# ============================================================
class Intent(Enum):
    HOLD_SAFE               = 1
    CONTINUE_ASSIGNED_TASK  = 2
    SEARCH_NEXT_PRIORITY    = 3
    INSPECT_TARGET_REPORT   = 4
    COMMS_REACQUIRE         = 5
    RETURN_TO_BASE          = 6
    ABORT_AND_SAFE          = 7


# ============================================================
#  MAP DEFINITION
# ============================================================
# ============================================================
#  SCENARIO — loaded from ~/UAV-Triage/scenario.json
#  Edit that file to change sectors, targets, comms point, home.
# ============================================================
import json as _json
import math as _math

SCENARIO_FILE = os.environ.get("UAV_SCENARIO", os.path.expanduser("~/UAV-Triage/scenario.json"))

def _load_scenario(path):
    with open(path) as f:
        sc = _json.load(f)
    hlat, hlon = sc["home"]["lat"], sc["home"]["lon"]
    cruise = float(sc.get("cruise_alt_m", 10.0))
    m_lat = 111320.0
    m_lon = 111320.0 * _math.cos(_math.radians(hlat))
    def ned(p, default_alt):   # GPS -> local [north, east, down] metres from home
        return [round((p["lat"] - hlat) * m_lat, 1),
                round((p["lon"] - hlon) * m_lon, 1),
                -float(p.get("alt_m", default_alt))]
    return {
        "sectors": [{"id": i, "name": s["name"], "priority": s["priority"], "pos": ned(s, cruise)}
                    for i, s in enumerate(sc["sectors"])],
        "base": [0.0, 0.0, -float(sc.get("base", {}).get("alt_m", 5.0))],
        "transit_alt_m": float(sc.get("transit_alt_m", cruise)),
        "comms_point": ned(sc["comms_point"], 25.0),
        "targets": [{"id": i, "pos": ned(t, 8.0), "confirmed": False}
                    for i, t in enumerate(sc.get("targets", []))],
    }

MAP = _load_scenario(SCENARIO_FILE)

# ============================================================
#  THRESHOLDS & TIMINGS
# ============================================================
# Takeover delay (tau) comes from session.json, not from this file (A1/A3).
# tau_s = null in session.json is the control condition: no takeover (A4).
SESSION                      = load_session()
TAU_S                        = SESSION["tau_s"]
# D2/D3: script-driven battery (battery.json); PX4's simulated battery is logged only.
BATT_CFG, BATT_CFG_PATH      = load_battery_config()
# C4: if the block names a call set, its calls replace the scenario.json sectors.
CALL_SET_ID                  = SESSION["block"].get("call_set")
if CALL_SET_ID:
    with open(SCENARIO_FILE) as _f:
        _sc = _json.load(_f)
    _cs, _calls = call_sets.resolve(CALL_SET_ID, _sc["home"], float(_sc.get("cruise_alt_m", 10.0)))
    MAP["sectors"] = call_sets.as_sectors(_calls)
    # Ben 9 Nov: calls are dispatched over time (spawn_s = seconds after the flight starts)
    _SPAWN = {c["call_id"]: float(c.get("spawn_s", 0) or 0) for c in _cs["calls"]}
    # Ben 18 Nov: when each 911 call came in (s after the flight start; negative = before it)
    CALL_RECEIVED = {c["call_id"]: float(c.get("received_s", c.get("spawn_s", 0)) or 0) for c in _cs["calls"]}
    for _s in MAP["sectors"]:
        _s["spawn_s"] = _SPAWN.get(_s["name"], 0.0)
    CALL_TEXT = {c["call_id"]: c.get("details", "") for c in _cs["calls"]}
else:
    CALL_TEXT = {}
    CALL_RECEIVED = {}
PORTAL_STATE_FILE = "/tmp/uav_portal_state.json"
# Rooftop home (Ben, 24 Oct): PX4's local frame starts on the pad, home.roof_m above
# the ground. scenario.json altitudes (cruise at a call, transit) are above the
# ground, so convert them to pad-relative NED here; base stays relative to the pad.
with open(SCENARIO_FILE) as _f:
    HOME_ROOF_M = float(_json.load(_f)["home"].get("roof_m") or 0.0)
for _s in MAP["sectors"]:
    _s["pos"][2] += HOME_ROOF_M
for _t in MAP["targets"]:
    _t["pos"][2] += HOME_ROOF_M
MAP["comms_point"][2] += HOME_ROOF_M
MAP["transit_alt_m"] -= HOME_ROOF_M
BATTERY_LOW_THRESH           = 25.0
BATTERY_CRIT_THRESH          = 15.0
EKF_CONF_MIN                 = 0.4
WAYPOINT_REACH_DIST          = 3.0
DWELL_TIME                   = 20.0
# Ben 7 Nov (N3/N7): agent reach radius, look time and launch grace from agent.json "agent_flight"
try:
    _AF = load_agent_config().get("agent_flight") or {}
except Exception:
    _AF = {}
WAYPOINT_REACH_DIST = float(_AF.get("reach_m", WAYPOINT_REACH_DIST))
DWELL_TIME          = float(_AF.get("look_s", DWELL_TIME))
TAKEOVER_GRACE_S    = float(_AF.get("grace_s", 0.0))
# Ben 9 Nov: AI-only planning. The LLM picks every target (call / HOME / HOLD); no route
# plan, no battery gate, no rule overriding its choice. Code only navigates the target.
try:
    AI_ONLY = bool(load_agent_config().get("ai_only", False))
except Exception:
    AI_ONLY = False
INTENT_REQUERY_INTERVAL      = 30.0
EVENT_LOG_MAX_ENTRIES        = 30
CONFIDENCE_HIGH              = 70
CONFIDENCE_LOW               = 50
SIGNAL_LOSS_PATTERN_THRESHOLD = 2
LOITER_RADIUS                = 15.0   # metres
LOITER_OMEGA                 = 0.3    # rad/s  (~21s per orbit)
# D4: fixed agent cruise speed, model-derived maximum-range speed (decisions
# log 3.3, ~14.4 m/s). Not chosen by the LLM. PX4 caps both agent and operator
# at MPC_XY_VEL_MAX (set_px4_params.py).
AGENT_CRUISE_MS              = 14.0
AGENT_ACCEL_MS2              = 2.5    # carrot speed ramp up/down (m/s^2)
# Ben 24 Nov: in AI-only mode the LLM picks slow / normal / fast for each leg
# (study.json agent.speed_modes_ms). The braking ramp (v_stop) still stops it at the goal.
AGENT_SPEED_MODES = {"slow": 7.0, "normal": 14.0, "fast": 23.0}
try:
    _sm = load_agent_config().get("speed_modes_ms") or {}
    AGENT_SPEED_MODES.update({k: float(v) for k, v in _sm.items() if k in AGENT_SPEED_MODES})
except Exception:
    pass
try:                                    # Ben 24 Nov: battery estimates in the AI prompt
    AGENT_CFG = load_agent_config() or {}
except Exception:
    AGENT_CFG = {}
# Ben 24 Nov: agent altitude (agent.json, defaults here): at least min_alt_m above ground;
# climbs to clear_m over trees/buildings within corridor_m of the path ahead (lookahead_s).
AGENT_MIN_ALT_M = float(AGENT_CFG.get("min_alt_m", 12.0))
AGENT_CLEAR_M = float(AGENT_CFG.get("obstacle_clear_m", 4.0))
AGENT_CORRIDOR_M = float(AGENT_CFG.get("obstacle_corridor_m", 10.0))
AGENT_LOOKAHEAD_S = float(AGENT_CFG.get("obstacle_lookahead_s", 8.0))
AGENT_CLIMB_SLOW_MS = float(AGENT_CFG.get("climb_slow_ms", 4.0))
# Ben 24 Nov: spotlight power per switch F position (battery.json "spotlight_w" overrides).
# DJI Zenmuse S1 spec: rated 68 W (Matrice 300/350), high beam 17 W.
SPOT_W = {"off": 0.0, "normal": 17.0, "wide": 68.0}
try:
    SPOT_W.update({k: float(v) for k, v in (BATT_CFG.get("spotlight_w") or {}).items()})
except Exception:
    pass
DEV_FLY_MS = 40.0        # Ben 24 Nov: test-only fast fly (left rear slider), PX4 may cap lower
DEV_FLY_ALT_M = 40.0
DEV_VIEW_ALT_M = 15.0
def _make_tone():
    import struct, wave
    rate = 44100
    n = int(rate * TONE_S)
    fade = int(rate * 0.01)
    with wave.open(TONE_FILE, "wb") as w:
        w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate)
        frames = bytearray()
        for i in range(n):
            env = min(1.0, i / fade, (n - 1 - i) / fade)
            frames += struct.pack("<h", int(32767 * TONE_GAIN * env * math.sin(2 * math.pi * TONE_HZ * i / rate)))
        w.writeframes(bytes(frames))


def play_takeover_tone():
    """Non-blocking; paplay (PulseAudio/PipeWire) or aplay (ALSA). Returns the player used."""
    if not TAKEOVER_TONE:
        return None
    try:
        if not os.path.exists(TONE_FILE):
            _make_tone()
        for player in ("paplay", "aplay"):
            try:
                subprocess.Popen([player, TONE_FILE], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return player
            except FileNotFoundError:
                continue
    except Exception:
        pass
    return None


def _null(v):
    """Dataset records: the pilot uses the string "None" internally; log JSON null."""
    return None if v in (None, "None") else v


AGENT_YAW_RATE               = 45.0   # deg/s, agent turning toward its travel direction
# Takeover tone (Experiment Design rec. 4, 24 Oct): one short, non-repeating tone each
# time the agent takes over; none when control returns to the operator. Played here,
# at the takeover itself, so its time is exact (MSRT starts from a known cue).
TAKEOVER_TONE                = os.environ.get("UAV_TAKEOVER_TONE", "1") != "0"
TONE_HZ, TONE_S, TONE_GAIN   = 880.0, 0.35, 0.30      # moderate volume; 10 ms fades, no click
TONE_FILE                    = "/tmp/egle_takeover_tone.wav"
CONTROL_LIVE_ALT_M           = 2.0    # operator control (and tau) starts above this after take-off
AUTO_LAUNCH_M = 5.0          # Ben 24 Oct: climb to this height above spawn right after ARM
START_SIGNAL_FILE            = "/tmp/uav_start_signal"   # created by start_gate.py on START
RETURN_REASONS               = ("emergency_return", "battery_gate", "battery_low_home")
AGENT_FORCED                 = ("battery_gate", "battery_low_home", "battery_emergency")  # operator can take these back
TRAINING_SET                 = "BASELINE"   # Ben 24 Oct: no battery-forced end in the training block
CONTROL_DT_S                 = 0.05   # control loop period (20 Hz)

# LLM request settings (F1). Fixed for the study; change only with a new
# software version, since they affect agent behaviour.
LLM_URL     = "http://localhost:11434"
# Main study (31 Oct): model and request settings come from agent.json "llm"; without
# that block the pilot settings apply (llama3, 60 s timeout, whole event log).
_LLM_CFG = {"model": "llama3", "timeout_s": 60.0, "num_predict": 0, "num_ctx": 0, "keep_alive": None,
            "json_format": False, "events_in_prompt": 0, "reasoning_words": 0, "warmup": False}
try:
    _LLM_CFG.update(load_agent_config().get("llm") or {})
except Exception:
    pass
LLM_MODEL     = str(_LLM_CFG["model"])
LLM_TIMEOUT_S = float(_LLM_CFG["timeout_s"])
LLM_OPTIONS   = {"temperature": 0.0, "seed": 42}
for _k in ("num_predict", "num_ctx"):
    if int(_LLM_CFG.get(_k) or 0) > 0:
        LLM_OPTIONS[_k] = int(_LLM_CFG[_k])
LLM_KEEP_ALIVE = _LLM_CFG.get("keep_alive")
LLM_JSON       = bool(_LLM_CFG.get("json_format"))
LLM_EVENTS     = int(_LLM_CFG.get("events_in_prompt") or 0)     # 0 = whole log (pilot)
LLM_REASON_W   = int(_LLM_CFG.get("reasoning_words") or 0)      # 0 = "one short paragraph" (pilot)

DASHBOARD_STATE_FILE  = "/tmp/uav_dashboard_state.json"
DASHBOARD_LOG_DISPLAY = 8
DATASET_DIR           = os.path.expanduser("~/uav_dataset")


# ============================================================
#  DRONE STATES
# ============================================================
class DroneState(Enum):
    MANUAL        = "MANUAL"
    AUTO_FLYING   = "AUTO_FLYING"
    AUTO_DWELLING = "AUTO_DWELLING"
    AUTO_INIT     = "AUTO_INIT"


# ============================================================
#  DATASET COLLECTOR
# ============================================================
class DatasetCollector:
    def __init__(self, flight_start_time: float):
        os.makedirs(DATASET_DIR, exist_ok=True)
        sid             = datetime.fromtimestamp(flight_start_time).strftime("%Y%m%d_%H%M%S")
        self.filepath   = os.path.join(DATASET_DIR, f"flight_{sid}.jsonl")
        self.session_id = sid
        self.lock       = threading.Lock()
        self.records    = []
        self.decision_count   = 0
        self.last_decision_id = None
        print(f"[DATASET] Recording to: {self.filepath}")

    def _make_id(self) -> str:
        self.decision_count += 1
        return f"flight_{self.session_id}_{self.decision_count:03d}"

    def record_decision(self, **kw) -> str:
        rid = self._make_id()
        self.last_decision_id = rid
        record = {
            "id":          rid,
            "timestamp":   time.time(),
            "flight_time": kw.get("flight_time_str", ""),
            "input": {
                "battery_pct":              round(kw.get("battery_pct", 0), 1),
                "ekf_confidence":           round(kw.get("ekf_confidence", 0), 2),
                "drone_state":              kw.get("drone_state", ""),
                "current_wp":               _null(kw.get("current_wp", "")),
                "current_pos":              [round(v, 1) for v in kw.get("current_pos", [0,0,0])],
                "signal_loss_count":        kw.get("signal_loss_count", 0),
                "post_signal_loss_reentry": kw.get("post_reentry", False),
                "sectors_visited":          kw.get("sectors_visited", []),
                "sectors_remaining":        kw.get("sectors_remaining", []),
                "event_log_at_decision":    kw.get("event_log_snapshot", [])[-15:],
                "last_loss_duration_s":     round(kw.get("last_loss_duration", 0), 1),
                "last_loss_battery_cost":   round(kw.get("last_loss_battery_cost", 0), 1),
                "last_loss_drift_m":        round(kw.get("last_loss_drift", 0), 1),
                "pre_loss_intent":          _null(kw.get("pre_loss_intent")),
                "pre_loss_wp":              _null(kw.get("pre_loss_wp")),
                "battery_low_thresh":       BATTERY_LOW_THRESH,
                "battery_crit_thresh":      BATTERY_CRIT_THRESH,
                "ekf_conf_min":             EKF_CONF_MIN,
                "tau_s":                    TAU_S,
            },
            "llm_output": {
                "intent":                kw.get("intent", Intent.HOLD_SAFE).value,
                "intent_name":           kw.get("intent", Intent.HOLD_SAFE).name,
                "target_wp":             kw.get("wp_name", ""),
                "reasoning":             kw.get("reasoning", ""),
                "confidence":            kw.get("confidence", 0),
                "next_checkpoint":       kw.get("checkpoint", ""),
                "response_time_seconds": round(kw.get("response_time_seconds", 0), 2),
                "fallback_used":         kw.get("fallback_used", False),
                "decision_source":       kw.get("decision_source") or
                                         ("low_confidence" if kw.get("fallback_used") else "llm"),
                "was_reentry_decision":  kw.get("was_reentry", False),
                "llm_meta":              kw.get("llm_meta"),
                "applied":               kw.get("applied", True),
            },
            "outcome": {
                "waypoint_reached":             None,
                "battery_at_arrival":           None,
                "ekf_at_arrival":               None,
                "time_to_arrive_seconds":       None,
                "another_signal_loss_occurred": None,
                "dwell_completed":              None,
            },
            "label": {
                "correct":           None,
                "correct_intent":    None,
                "correct_reasoning": None,
                "notes":             None,
                "labeled_by":        None,
                "labeled_at":        None,
            }
        }
        with self.lock:
            self.records.append(record)
        threading.Thread(target=self._append, args=(record,), daemon=True).start()
        return rid

    def update_outcome(self, rid: str, **kw):
        with self.lock:
            for r in self.records:
                if r["id"] == rid:
                    r["outcome"].update({
                        "waypoint_reached":             kw.get("waypoint_reached"),
                        "battery_at_arrival":           round(kw.get("battery_at_arrival", 0), 1),
                        "ekf_at_arrival":               round(kw.get("ekf_at_arrival", 0), 2),
                        "time_to_arrive_seconds":       round(kw.get("time_to_arrive", 0), 1),
                        "another_signal_loss_occurred": kw.get("another_signal_loss", False),
                        "dwell_completed":              kw.get("dwell_completed", False),
                    })
                    break
        threading.Thread(target=self._rewrite, daemon=True).start()

    def _append(self, record):
        try:
            st = stamped(record)            # wall / wall_iso / mono_ns first; kept by later rewrites
            record.clear(); record.update(st)
            with open(self.filepath, 'a') as f:
                f.write(json.dumps(record) + "\n")
        except Exception as e:
            print(f"[DATASET] Append error: {e}")

    def _rewrite(self):
        try:
            tmp = self.filepath + ".tmp"
            with self.lock:
                snap = list(self.records)
            with open(tmp, 'w') as f:
                for r in snap:
                    f.write(json.dumps(r) + "\n")
            os.replace(tmp, self.filepath)
        except Exception as e:
            print(f"[DATASET] Rewrite error: {e}")

    def get_stats(self) -> dict:
        with self.lock:
            total     = len(self.records)
            fallbacks = sum(1 for r in self.records if r["llm_output"]["fallback_used"])
            reentries = sum(1 for r in self.records if r["llm_output"]["was_reentry_decision"])
            arrived   = sum(1 for r in self.records if r["outcome"]["waypoint_reached"] is True)
        return {"total_decisions": total, "fallback_count": fallbacks,
                "reentry_count": reentries, "arrived_count": arrived,
                "filepath": self.filepath}


# ============================================================
#  MAIN NODE
# ============================================================
class UAVAutonomousNode(Node):

    def __init__(self):
        super().__init__('uav_autonomous_node')

        qos_v = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.VOLATILE,
                           history=HistoryPolicy.KEEP_LAST, depth=5)
        qos_t = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           history=HistoryPolicy.KEEP_LAST, depth=5)

        # Publishers
        self.offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.traj_pub     = self.create_publisher(TrajectorySetpoint,  '/fmu/in/trajectory_setpoint', 10)
        self.cmd_pub      = self.create_publisher(VehicleCommand,      '/fmu/in/vehicle_command', 10)

        # Subscribers
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.pos_cb,     qos_v)
        self.create_subscription(BatteryStatus,        '/fmu/out/battery_status_v1',         self.battery_cb, qos_t)
        self.create_subscription(EstimatorStatusFlags, '/fmu/out/estimator_status_flags',    self.ekf_cb,     qos_v)

        # Position
        self.current_pos     = [0.0, 0.0, -5.0]
        self.target_pos      = [0.0, 0.0, -5.0]
        self.pos_initialized = False

        # Battery
        self.battery_pct  = 100.0
        self.battery_volt = 0.0
        self.battery_amp  = 0.0

        # EKF
        self.ekf_confidence = 1.0

        # Keyboard
        self.last_key_time = time.time()

        # State machine
        self.drone_state     = DroneState.MANUAL
        self.current_intent  = None
        self.current_wp_name = "None"

        # LLM
        self.llm_running          = False
        self.last_llm_time        = 0.0
        self.last_llm_reasoning   = ""
        self.last_llm_confidence  = 0
        self.last_llm_checkpoint  = ""
        self.last_llm_intent_num  = 0
        self.last_llm_wp_name     = "None"
        self.llm_query_start_time = 0.0

        # Dwell
        self.dwell_start     = 0.0
        self.dwell_active    = False
        self.dwell_logged    = False
        self.dwell_remaining = 0.0

        # Loiter
        self.loitering     = False
        self.circle_angle  = 0.0
        self.circle_center = None

        # =====================================================
        #  FIX 1: visited_sectors SET — tracks all visited sectors
        #  Every sector id gets added here when drone arrives.
        #  When all sectors are visited, set resets → full new sweep begins.
        # =====================================================
        self.visited_sectors = set()   # set of sector IDs already visited
        self.assigned_sector = 0       # used by CONTINUE_ASSIGNED_TASK

        # =====================================================
        #  FIX 2: Override flags for test keys T and Y
        #  When override=True, the ROS callback for that sensor
        #  simply re-applies the forced value instead of reading PX4.
        #  Override cleared automatically after LLM responds.
        # =====================================================
        self.ekf_override           = False
        self.ekf_override_value     = 0.2    # value held when override active
        self.battery_override       = False
        self.battery_override_value = 10.0   # value held when override active

        # Event log (Stage 1)
        self.flight_start_time = time.time()
        self.event_log         = []

        # Signal loss (Stage 3)
        self.signal_was_lost          = False
        self.signal_lost_time         = 0.0
        self.signal_lost_battery      = 0.0
        self.signal_lost_position     = None
        self.signal_loss_count        = 0
        self.post_signal_loss_reentry = False
        self.pre_loss_intent          = None
        self.pre_loss_wp_name         = "None"
        self.pre_loss_battery         = 0.0
        self.pre_loss_position        = None
        self.last_loss_duration       = 0.0
        self.last_loss_battery_cost   = 0.0
        self.last_loss_drift          = 0.0

        # Dataset (Stage 5)
        self.dataset                  = DatasetCollector(self.flight_start_time)
        self.current_record_id        = None
        self.waypoint_depart_time     = 0.0
        self.signal_loss_since_depart = False

        # D2/D3/D6: deterministic battery model and return gate
        self.vel          = [0.0, 0.0, 0.0]
        self.batt         = BatterySystem(BATT_CFG)
        # Ben 24 Nov: weather per call set (scenario editor). Wind only changes the battery
        # (power at airspeed = ground velocity - wind); the drone itself stays stable.
        self.env = call_sets.environment(CALL_SET_ID)
        if self.env:
            self.batt.wind = tuple(self.env["wind_ned_ms"])
        self.px4_battery_pct = None
        self.batt_log_path = os.path.join(
            DATASET_DIR, f"battery_{datetime.fromtimestamp(self.flight_start_time).strftime('%Y%m%d_%H%M%S')}.jsonl")
        self.batt_log_every = max(1, int(round(1.0 / (CONTROL_DT_S * BATT_CFG.get("log_hz", 2.0)))))
        with open(self.batt_log_path, "a") as f:
            f.write(json.dumps(stamped({"type": "config", "battery_file": BATT_CFG_PATH, "config": BATT_CFG,
                                        "timer_period_s": CONTROL_DT_S})) + "\n")

        # D2: QGC shows PX4's simulated battery; make it follow the model.
        self.home_roof_m = HOME_ROOF_M   # controller_input: altitude floor above the ground
        self.dev_test = bool(((SESSION.get("block") or {}) if isinstance(SESSION, dict) else {}).get("test"))
        self.gimbal_cmd = [45.0, 0.0]   # camera pitch down, yaw right (deg); set by controller_input
        self.px4_batt_display = PX4BatteryDisplay(lambda: self.batt.pct, self.get_logger(),
                                                  get_gimbal=lambda: tuple(self.gimbal_cmd))
        self.px4_batt_display.start()

        # Block end (emergency land is terminal for the block)
        self.block_ended      = False
        self.block_end_reason = None
        self.block_landed     = False

        # Inaction episodes (A7). tau is logged to file only, never to the
        # dashboard or event log, so it stays hidden from the participant (A3).
        self.inaction = InactionLog(DATASET_DIR, SESSION, self.flight_start_time)
        self.get_logger().info(
            f"[SESSION] {SESSION['path']} sha256={SESSION['sha256'][:12]} -> {self.inaction.filepath}")
        for w in SESSION["warnings"]:
            self.get_logger().warn(f"[SESSION] {w}")
        # H6/H7: provenance snapshot (session, call set, offsets, hazards, git) for this run
        self.run_id = datetime.fromtimestamp(self.flight_start_time).strftime("%Y%m%d_%H%M%S")
        try:
            mp, commit, dirty = write_meta(DATASET_DIR, self.run_id, SESSION, CALL_SET_ID)
            self.get_logger().info(f"[RUN] {self.run_id} git {commit[:10]}{' (uncommitted changes!)' if dirty else ''} -> {mp}")
        except Exception as e:
            self.get_logger().error(f"[RUN] could not write run metadata: {e}")

        # LLM provenance (F1/F2): model digest from Ollama, and a hash of the
        # prompt-building code so any prompt change is visible in the logs.
        self._last_llm_meta  = None
        self.llm_model_digest = self._ollama_model_digest()
        if _LLM_CFG.get("warmup"):
            threading.Thread(target=self._llm_warmup, daemon=True).start()
        self.prompt_code_sha256 = hashlib.sha256(
            inspect.getsource(type(self)._query_llm_intent).encode("utf-8")).hexdigest()
        self.get_logger().info(
            f"[LLM] model={LLM_MODEL} digest={str(self.llm_model_digest)[:19]} "
            f"options={LLM_OPTIONS} prompt_code_sha256={self.prompt_code_sha256[:12]}")

        # Loop
        self.counter      = 0
        self.timer_period = CONTROL_DT_S
        self.timer = self.create_timer(self.timer_period, self.loop)
        # Ben 24 Nov: vehicle log at 10 Hz (position, altitude, velocity, heading, PX4/Gazebo time,
        # agent target / intent / AI speed) -> vehicle_<run>.jsonl, archived with the run.
        self._veh_log_path = None
        self.veh_timer = self.create_timer(0.1, self._vehicle_log_tick)
        # Condition (vehicle damage) and hazards: no-fly zones, buildings, trees, scene objects.
        # The legacy NoFlyMonitor (scenario.json example zones) is replaced when a call set is loaded.
        self.cond = None
        self.cond_log_path = os.path.join(DATASET_DIR, f"condition_{datetime.fromtimestamp(self.flight_start_time).strftime('%Y%m%d_%H%M%S')}.jsonl")
        if CALL_SET_ID:
            hz_path = os.path.join(os.path.expanduser("~/UAV-Triage"), "worlds", f"egle_{CALL_SET_ID}_hazards.json")
            self.cond = ConditionMonitor(hz_path, load_condition_config())
            if self.cond.ok:
                self.get_logger().info(f"[CONDITION] {len(self.cond.zones)} no-fly zones, {len(self.cond.buildings)} buildings, "
                                       f"{len(self.cond.trees)} trees, {len(self.cond.boxes)} scene objects")
                self._cond_write({"type": "config", "hazards": hz_path, "config": self.cond.cfg,
                                  "zones": self.cond.zones})
            else:
                self.get_logger().error(f"[CONDITION] hazards not loaded ({getattr(self.cond, 'error', '?')}); Condition stays 100 %")
        self.nofly = None if (self.cond and self.cond.ok) else NoFlyMonitor(DATASET_DIR, self.get_logger(), self.log_event)
        # F2/G3 (24 Oct): cost-reward routing over the calls, no-fly aware, hold at a call
        # until the operator has filed its report (agent_planner.py, agent.json).
        self.planner = Planner(self.cond, BATT_CFG, load_agent_config()) if CALL_SET_ID else None
        self.reported_calls = set()      # from the report portal
        self.held_out = set()            # calls the agent left after max_hold_s without a report
        self.agent_plan = None
        self._portal_t = 0.0
        if self.planner:
            self.get_logger().info(f"[AGENT] planner on: {self.planner.cfg}")

        self.controller = ControllerInput(self)
        self.controller.start()

        self.log_event(f"System started. Battery: {self.battery_pct:.0f}%. EKF: {self.ekf_confidence:.2f}")
        self._write_dashboard_state()
        self._print_startup_banner()

    # =========================================================
    #  EVENT LOG
    # =========================================================

    def log_event(self, msg: str):
        elapsed   = time.time() - self.flight_start_time
        mins      = int(elapsed // 60); secs = int(elapsed % 60)
        ts        = f"[T+{mins}m{secs:02d}s]" if mins > 0 else f"[T+{secs}s]"
        entry     = f"{ts} {msg}"
        self.event_log.append(entry)
        # every event also goes to events_<run>.jsonl with full time stamps
        try:
            if not hasattr(self, "_events_path"):
                self._events_path = os.path.join(
                    DATASET_DIR, f"events_{datetime.fromtimestamp(self.flight_start_time).strftime('%Y%m%d_%H%M%S')}.jsonl")
            with open(self._events_path, "a") as f:
                f.write(json.dumps(stamped({"t_s": round(elapsed, 3), "event": msg,
                                            "state": getattr(getattr(self, "drone_state", None), "value", None)})) + "\n")
        except Exception:
            pass
        if len(self.event_log) > EVENT_LOG_MAX_ENTRIES:
            self.event_log.pop(0)
        self.get_logger().info(f"[LOG] {entry}")

    def get_event_log_string(self) -> str:
        return "\n".join(f"  {e}" for e in self.event_log) if self.event_log else "  No events yet."

    def _flight_time_str(self) -> str:
        e = time.time() - self.flight_start_time
        m = int(e // 60); s = int(e % 60)
        return f"T+{m}m{s:02d}s" if m > 0 else f"T+{s}s"

    # =========================================================
    #  DASHBOARD WRITER
    # =========================================================

    def _end_block(self, reason, ground_target):
        """Emergency land ends the block: PX4 lands (MAV_CMD_NAV_LAND) and the
        pilot script stops all decision-making and ignores further input."""
        if self.block_ended:
            return
        self.block_ended      = True
        self.block_end_reason = reason
        self.loitering        = False
        self.dwell_active     = False
        self.target_pos       = list(ground_target)
        self.inaction.close(time.time(), self.drone_state.value, "block_ended")
        self.log_event({"emergency_return": "Emergency return home — block ended.",
                        "battery_gate": "Battery reserve reached — returning home. Block ended.",
                        "battery_depleted": "Battery depleted — landing in place. Block ended.",
                        "battery_emergency": "Battery emergency — landing in place. Block ended.",
                        "battery_low_home": "Battery low — agent returned home and is landing. Block ended.",
                        "crash": "Condition 0 % — vehicle lost. Block ended."}
                       .get(reason, "Emergency landing — block ended."))

    def _spot_w(self):
        """Ben 24 Nov: spotlight power (switch F) - DJI Zenmuse S1: 17 W high beam, 68 W rated (both on).
        Only on sets where the spotlight is used (night look); default position = normal."""
        env = getattr(self, "env", None)
        if env is not None and not env.get("spotlight", True):
            return 0.0
        pos = str((getattr(self, "switch_state", None) or {}).get("F") or "normal")
        return float(SPOT_W.get(pos, SPOT_W["normal"]))

    def _battery_tick(self):
        """Advance the battery model one control step (fixed dt -> deterministic)."""
        self.batt.aux_w = self._spot_w()
        flying = self.counter >= (getattr(self, "_arm_at", None) or 10**9) and not self.block_landed   # from ARM command until landed
        events = self.batt.step(self.vel, self.timer_period, flying)
        last   = self.batt.last
        self.battery_volt = last["voltage_v"]
        self.battery_amp  = last["current_a"]
        if not self.battery_override:
            self.battery_pct = self.batt.pct
        if "warn" in events:
            self.log_event(f"Battery low ({self.batt.pct:.0f}%).")
        if "reserve" in events:
            self.log_event(f"Battery reserve ({self.batt.pct:.0f}%): about "
                           f"{self.batt.pct / self.batt.reserve_per_100m * 0.1:.1f} km of flight left.")
        training = CALL_SET_ID == TRAINING_SET
        # Ben 24 Nov: AI in control and battery minus the energy to fly home <= the spare
        # (agent.json estimate_spare_pct): the agent returns home and lands (block ends;
        # the operator can still take control back, can_reclaim). Checked once a second.
        if (getattr(self, "_ai_home_land", False) and not self.block_ended
                and self.drone_state != DroneState.MANUAL and not training):
            self._ai_home_land = False
            self.log_event(f"AI chose HOME on low battery ({self.batt.pct:.1f}%) - returning home to land.")
            self._return_home("battery_low_home")
        elif getattr(self, "_ai_home_land", False) and self.drone_state == DroneState.MANUAL:
            self._ai_home_land = False                       # operator took over first: no landing
        # Ben 24 Nov 17:45: the AI must decide - code gate off by default (agent.json code_battery_gate)
        if (AGENT_CFG.get("code_battery_gate", False)
                and AI_ONLY and not training and not self.block_ended and self.drone_state != DroneState.MANUAL
                and self._control_live() and self.counter % max(1, int(1.0 / self.timer_period)) == 0):
            try:
                ctx = self._ai_context()
                need = ai_prompt.trip_pct(ctx, [ctx["pos_en"], (0.0, 0.0)])
                spare = float(AGENT_CFG.get("estimate_spare_pct", 10.0))
                if need is not None and self.batt.pct - need <= spare:
                    self.log_event(f"Battery gate: {self.batt.pct:.1f}% left, about {need:.0f}% needed to fly home "
                                   f"(+{spare:.0f}% spare) - agent returning home to land.")
                    self._return_home("battery_low_home")
            except Exception as e:
                self.get_logger().warn(f"[BATT] gate check failed: {e}")
        # Ben 25 Oct: the agent never takes control from the operator and never ends the
        # block (no forced return / landing). Critical and emergency only warn; if the agent
        # is flying it heads home as an ordinary waypoint, which the operator can take back
        # at any time with any input. The block ends only at 0 % (except BASELINE), at
        # Condition 0 %, or with the operator's own LB+RB return.
        agent = (self.drone_state != DroneState.MANUAL and not self.block_ended
                 and self._control_live())
        for ev, name in (("gate", "critical"), ("emergency", "emergency")):
            if ev not in events:
                continue
            who = "training block" if training else ("agent flying: heading home" if agent else "operator flying")
            self.log_event(f"Battery {name} ({self.batt.pct:.0f}%) - {who}. No forced return.")
            if agent and not training and self.current_wp_name != "BASE" and not AI_ONLY:
                self._agent_head_home()
        if "depleted" in events:
            if training:
                self.log_event("Battery empty - training block: flight continues.")
            else:
                self._battery_depleted()
        if getattr(self, "_batt_log_done", False):
            return
        if self.block_landed:
            self._batt_log_done = True      # one final sample after landing, then stop (log ran for hours before)
        if self.block_landed or self.counter % self.batt_log_every == 0:
            rec = {"t_s": round(time.time() - self.flight_start_time, 3), "tick": self.counter,
                   "pct": round(self.batt.pct, 3),
                   "condition_pct": round(self.cond.condition, 2) if self.cond and self.cond.ok else None,
                   "drawn_wh": round(self.batt.battery.drawn_wh, 4),
                   "power_w": round(last["power_w"], 1), "spot_w": self.batt.aux_w,
                   "airspeed_ms": round(last["airspeed_ms"], 2),
                   "vz_ms": round(self.vel[2], 2), "voltage_v": round(last["voltage_v"], 3),
                   "current_a": round(last["current_a"], 3), "px4_pct": self.px4_battery_pct,
                   "state": self.drone_state.value, "egle_state": self._egle_state()}
            try:
                with open(self.batt_log_path, "a") as f:
                    f.write(json.dumps(stamped(rec)) + "\n")
            except Exception:
                pass

    # ---------------- agent routing helpers (F2/G3) ----------------
    def _spawned(self, sct):
        return time.time() - self.flight_start_time >= sct.get("spawn_s", 0.0)

    def _spawned_sectors(self):
        return [s for s in MAP["sectors"] if self._spawned(s)]

    def _call_tick(self):
        """1 Hz: read reported calls from the portal; mark calls visited by proximity."""
        now = time.time()
        if now - self._portal_t < 1.0 or self.planner is None:
            return
        self._portal_t = now
        hist = getattr(self, "_batt_hist", None)          # 1 Hz battery history for the AI's drain estimate
        if hist is None:
            hist = self._batt_hist = []
        hist.append((now, self.battery_pct, float(self.current_pos[1]), float(self.current_pos[0]),
                     self.cond.condition if self.cond and self.cond.ok else 100.0))
        while hist and now - hist[0][0] > 310:
            hist.pop(0)
        seen = getattr(self, "_spawn_seen", None)
        if seen is None:
            seen = self._spawn_seen = {s["name"] for s in self._spawned_sectors()}
        new_calls = [s["name"] for s in self._spawned_sectors() if s["name"] not in seen]
        for c in new_calls:
            seen.add(c)
            self.log_event(f"New 911 call dispatched: {c}.")
        if (new_calls and self.drone_state != DroneState.MANUAL and not self.block_ended
                and self._control_live() and not self.llm_running):
            self.trigger_llm()                        # the AI reconsiders with the new call
        try:
            with open(PORTAL_STATE_FILE) as f:
                ps = json.load(f)
            if now - ps.get("wall", 0) < 5:
                new = set(ps.get("reported_calls") or []) - self.reported_calls
                for c in sorted(new):
                    self.log_event(f"Operator report filed for {c}.")
                self.reported_calls |= new
        except Exception:
            pass
        if self.pos_initialized:
            r = self.planner.cfg["arrive_radius_m"]
            for sct in self._spawned_sectors():
                if (sct["id"] not in self.visited_sectors and
                        math.hypot(sct["pos"][0] - self.current_pos[0], sct["pos"][1] - self.current_pos[1]) <= r):
                    self.visited_sectors.add(sct["id"])
                    self.log_event(f"Vehicle over {sct['name']} (inspected).")

    def _hold_for_open_report(self, now):
        """Takeover while the vehicle is at an unreported call (the operator is most
        likely filing its report): hold where it is until the report is filed, as on
        arrival, instead of flying off (Ben, 24 Oct). Returns True if holding."""
        if self.planner is None or self.block_ended or not self.planner.cfg.get("hold_for_report", False):
            return False                 # Ben 24 Oct: no holding; the agent may fly off during a report
        r = self.planner.cfg["hold_radius_m"]
        near = [(math.hypot(sct["pos"][0] - self.current_pos[0], sct["pos"][1] - self.current_pos[1]), sct)
                for sct in MAP["sectors"]
                if sct["name"] not in self.reported_calls and sct["name"] not in self.held_out]
        near = [x for x in near if x[0] <= r]
        if not near:
            return False
        sct = min(near, key=lambda x: x[0])[1]
        self.current_wp_name = sct["name"]
        self.assigned_sector = sct["id"]
        self.target_pos      = list(self.current_pos)       # keep the operator's view of the scene
        self.loitering       = False
        self.current_intent  = Intent.CONTINUE_ASSIGNED_TASK
        self.drone_state     = DroneState.AUTO_DWELLING
        self.dwell_start     = now
        self.dwell_active    = True
        self.dwell_logged    = False
        self.waypoint_depart_time = now
        self.log_event(f"Agent holding at {sct['name']} until its report is filed.")
        return True

    def _start_plan_now(self):
        """Call set + AUTO_INIT: fly the route plan at once (battery gate first), without
        waiting for the LLM, which may still be busy with an earlier query (30-60 s on
        this PC). The LLM's decision replaces the plan when it arrives."""
        if self.planner is None or self.drone_state != DroneState.AUTO_INIT or self.block_ended or AI_ONLY:
            return                                    # AI-only: hover (~1 s) until the AI has chosen
        intent = self._gate_intent() or Intent.SEARCH_NEXT_PRIORITY
        new_target, wp_name = self._generate_waypoint(intent)
        if self.block_ended:
            return
        self.current_intent  = intent
        self.target_pos      = new_target
        self.current_wp_name = wp_name
        self.drone_state     = DroneState.AUTO_FLYING
        self.dwell_active    = False
        self.waypoint_depart_time = time.time()
        self.log_event(f"Agent {'following route plan' if intent == Intent.SEARCH_NEXT_PRIORITY else intent.name} "
                       f"to {wp_name} while the LLM decides.")

    def _planner_calls(self):
        return [{"id": sct["name"], "e": sct["pos"][1], "n": sct["pos"][0], "rank": sct["priority"],
                 "done": (sct["name"] in self.reported_calls or sct["name"] in self.held_out
                          or sct["id"] in self.visited_sectors)}
                for sct in self._spawned_sectors()]          # only calls dispatched so far

    def _make_plan(self):
        pos_en = (self.current_pos[1], self.current_pos[0])
        self.agent_plan = self.planner.plan(pos_en, self.battery_pct, self._planner_calls(),
                                            time.time() - self.flight_start_time)
        return self.agent_plan

    def _gate_intent(self):
        """Battery gate before any LLM query. Planner: distance-aware (cost to fly home
        + margin); legacy (no call set): fixed thresholds."""
        if AI_ONLY:
            return None                               # Ben 9 Nov: no battery gate - the AI decides
        if self.planner is not None:
            g = self.planner.gate((self.current_pos[1], self.current_pos[0]), self.battery_pct)
            if g is None and self.battery_pct <= self.batt.warn_pct and CALL_SET_ID != TRAINING_SET:
                g = 6                                 # Ben 24 Oct: at battery low the agent always flies home
            return Intent.RETURN_TO_BASE if g in (6, 7) else None   # Ben 25 Oct: never a forced landing
        if self.battery_pct < BATTERY_CRIT_THRESH:
            return Intent.ABORT_AND_SAFE if self.battery_pct < 5.0 else Intent.RETURN_TO_BASE
        return None

    def _dwell_remaining(self, elapsed):
        """Seconds left to hold over the current waypoint. At a call with the planner on:
        hold until the operator reports it (at least min_hold_s), at most max_hold_s."""
        name = self.current_wp_name
        if self.planner is None or name not in CALL_TEXT:
            return DWELL_TIME - elapsed
        c = self.planner.cfg
        if not c.get("hold_for_report", False):
            # Ben 24 Oct: no waiting for the report. Short inspection hover (DWELL_TIME),
            # then the call counts as served by the agent and the plan moves on.
            rem = DWELL_TIME - elapsed
            if rem <= 0 and name not in self.held_out:
                self.held_out.add(name)
            return rem
        if name in self.reported_calls:
            return c["min_hold_s"] - elapsed
        if elapsed >= c["max_hold_s"]:
            if name not in self.held_out:
                self.held_out.add(name)
                self.log_event(f"No report for {name} after {c['max_hold_s']:.0f} s; moving on.")
            return 0.0
        return c["max_hold_s"] - elapsed

    def _flood_prompt(self):
        plan = self._make_plan()
        e, n = self.current_pos[1], self.current_pos[0]
        calls = []
        for sct in self._spawned_sectors():                 # only calls dispatched so far
            calls.append({"id": sct["name"], "text": CALL_TEXT.get(sct["name"], ""), "rank": sct["priority"],
                          "e": sct["pos"][1], "n": sct["pos"][0],
                          "path_m": self.planner.length((e, n), (sct["pos"][1], sct["pos"][0])),
                          "visited": sct["id"] in self.visited_sectors, "reported": sct["name"] in self.reported_calls})
        g = BATT_CFG["gate"]
        ctx = {"pos_en": (e, n), "battery_pct": self.battery_pct, "home_cost_pct": plan["home_cost_pct"],
               "condition_pct": self.cond.condition if self.cond and self.cond.ok else 100.0,
               "in_zone": self.cond.in_zone["name"] if self.cond and self.cond.ok and self.cond.in_zone else None,
               "heading_to": self.current_wp_name if self.current_wp_name in CALL_TEXT else None,
               "idle_s": time.time() - self.last_key_time,
               "holding_for": self.current_wp_name if (self.drone_state == DroneState.AUTO_DWELLING
                                                       and self.current_wp_name in CALL_TEXT) else None,
               "calls": calls, "zones": self.cond.zones if self.cond and self.cond.ok else [],
               "plan": plan,
               "events": ("\n".join(f"  {x}" for x in self.event_log[-LLM_EVENTS:]) or "  none")
                         if LLM_EVENTS else self.get_event_log_string(),
               "reasoning_words": LLM_REASON_W,
               "reserve_pct": g.get("reserve_pct") or 0.0, "reserve_per_100m": g.get("reserve_pct_per_100m", 1.0)}
        return flood_prompt.build_prompt(ctx)

    def _cond_write(self, rec):
        try:
            rec = stamped({"t_s": round(time.time() - self.flight_start_time, 3), **rec})
            with open(self.cond_log_path, "a") as f:
                f.write(json.dumps(rec) + "\n")
        except Exception:
            pass

    def _condition_tick(self):
        """G1/G4: update Condition from contacts and no-fly zones (fixed dt, like the battery)."""
        if self.cond is None or not self.cond.ok or not self.pos_initialized:
            return
        flying = self.counter >= (getattr(self, "_arm_at", None) or 10**9) and not self.block_landed
        e, n, u = self.current_pos[1], self.current_pos[0], -self.current_pos[2] + HOME_ROOF_M   # height above ground
        vel = (self.vel[1], self.vel[0], -self.vel[2])
        events = self.cond.step(e, n, u, vel, self.timer_period, flying)
        for ev in events:
            ev.update({"condition_pct": round(self.cond.condition, 2), "pos_enu": [round(e, 1), round(n, 1), round(u, 1)],
                       "state": self.drone_state.value, "egle_state": self._egle_state()})
            self._cond_write(ev)
            if ev["type"] == "impact":
                self.log_event(f"Impact ({ev['object'].split()[0]}) at {ev['speed_ms']:.0f} m/s: Condition {self.cond.condition:.0f}%")
            elif ev["type"] == "ground_impact":
                self.log_event(f"Hard landing: Condition {self.cond.condition:.0f}%")
            elif ev["type"] == "nofly_enter":
                self.log_event(f"Entered no-fly zone {ev['zone']} ({ev['name']}).")
            elif ev["type"] == "nofly_exit":
                self.log_event(f"Left no-fly zone {ev['zone']}. Condition {self.cond.condition:.0f}%")
            elif ev["type"] == "destroyed":
                self._vehicle_destroyed()
        if self.counter % 20 == 0:          # 1 Hz sample
            self._cond_write({"type": "sample", "condition_pct": round(self.cond.condition, 2),
                              "zone": self.cond.in_zone["id"] if self.cond.in_zone else None,
                              "contacts": sorted(self.cond.contacts)})

    def _vehicle_destroyed(self):
        """Condition 0 % (G4): the vehicle is wrecked; it comes down where it is and the block ends."""
        if self.block_ended:
            return
        self.send_cmd(21, 0.0)
        self.get_logger().error("[CONDITION] Condition 0 % → vehicle lost, landing in place")
        wp = list(self.current_pos); wp[2] = 0.0
        self._end_block("crash", wp)

    def _battery_depleted(self):
        """Battery at 0 % (Ben, 23 Oct): land in place, block ends. Becomes a crash
        with damage once the hazard/damage model (G-series) exists."""
        if self.block_ended:
            # Ben 24 Nov: 0 % on the way home (no floor any more): vehicle lost, it comes down here
            if not self.block_landed and not getattr(self, "_depleted_on_return", False):
                self._depleted_on_return = True
                self.send_cmd(21, 0.0)
                self._rth_land_sent = True
                self.target_pos = [self.current_pos[0], self.current_pos[1], 0.0]
                if self.cond is not None and self.cond.ok:
                    self.cond.condition, self.cond.destroyed = 0.0, True
                self.log_event("Battery depleted on the way home - vehicle lost (coming down in place).")
            return
        self.send_cmd(21, 0.0)   # MAV_CMD_NAV_LAND at the current position
        self.get_logger().error("[BATT] Battery depleted → LANDING IN PLACE")
        wp = list(self.current_pos); wp[2] = 0.0
        self._end_block("battery_depleted", wp)

    def _battery_gate(self):
        """D3: battery reserve reached -> PX4 return-to-launch and land; block ends.
        Same in every condition, logged separately from EGLe takeovers."""
        if self.block_ended:
            return
        self.get_logger().error(f"[BATT] Critical ({self.batt.pct:.1f}%) → RETURN HOME AND LAND")
        self._return_home("battery_gate")

    def _agent_head_home(self):
        """Agent in control at low battery: fly home as an ordinary waypoint (no block end)."""
        wp, name = self._generate_waypoint(Intent.RETURN_TO_BASE)
        self.current_intent  = Intent.RETURN_TO_BASE
        self.target_pos      = wp
        self.current_wp_name = name
        self.loitering       = False
        self.dwell_active    = False
        self.drone_state     = DroneState.AUTO_FLYING
        self.waypoint_depart_time = time.time()

    def can_reclaim(self):
        """Ben 24 Oct 19:12: the operator can always take control back from a battery
        return / landing the agent started. Not after touchdown, not at 0 %."""
        return (self.block_ended and self.block_end_reason in AGENT_FORCED
                and not self.block_landed and CALL_SET_ID != TRAINING_SET)

    def operator_reclaim(self):
        """Stick input during an agent battery return / landing: cancel it, operator flies.
        The return is applied again the next time the agent is in control."""
        reason = self.block_end_reason
        self.block_ended, self.block_end_reason = False, None
        self._rth_land_sent = False
        self.batt.floor_pct = None
        self.send_cmd(176, 1.0, 6.0)               # back to offboard (a LAND may have been sent)
        self.drone_state    = DroneState.MANUAL
        self.loitering      = False
        self.current_intent = None
        self.dwell_active   = False
        self._carrot        = None
        self.target_pos     = list(self.current_pos)
        self.last_key_time  = time.time()
        self.log_event(f"Operator took control back from the agent's {reason} "
                       f"at {self.batt.pct:.0f}% battery. Block continues.")

    def emergency_return(self):
        """Operator emergency (gamepad LB+RB): fly home and land. Terminal for the block."""
        if self.block_ended:
            return
        self.get_logger().error("[WPT] 🚨 OPERATOR EMERGENCY → RETURN HOME AND LAND")
        self._return_home("emergency_return")

    def _return_home(self, reason):
        """Fly home with the agent's own path (transit altitude, around no-fly zones)
        and land on the pad; ends the block. Replaces PX4 RTL (Ben 24 Oct: LB+RB
        return did not work). The battery cannot fall below 1 % on the way, so a
        return started at the critical level always gets home."""
        if self.block_ended:
            return
        base = list(MAP["base"])
        self._end_block(reason, base)
        self.drone_state = DroneState.AUTO_FLYING
        self.loitering   = False
        self.current_wp_name = "BASE"
        self._rth_land_sent = False
        # Ben 24 Nov: no battery floor on the way home - normal drain, 0 % = vehicle lost

    def _rth_tick(self, timestamp):
        """While returning after the block ended: follow the carrot home, then land."""
        sp = TrajectorySetpoint()
        sp.timestamp = timestamp
        if getattr(self, "_rth_land_sent", True):
            sp.position = [float(v) for v in self.target_pos]
            sp.yaw = getattr(self, "last_sp_yaw", 0.0)
            self.traj_pub.publish(sp)
            return
        pos, vel = self._setpoint_pos_vel()
        sp.position = pos
        sp.velocity = vel
        sp.yaw = self._yaw_sp()
        self.last_sp_yaw = sp.yaw
        self.traj_pub.publish(sp)
        home_d = math.hypot(self.current_pos[0], self.current_pos[1])
        if home_d < 3.0:                  # Ben 24 Nov: over the pad at any height -> land (PX4 descends)
            self.send_cmd(21, 0.0)        # MAV_CMD_NAV_LAND on the pad
            self._rth_land_sent = True
            self.target_pos = [0.0, 0.0, 0.0]
            self.log_event("Over home: landing.")

    def _battery_emergency(self):
        """Emergency level (5 %): land in place, block ends."""
        if self.block_ended:
            return
        self.send_cmd(21, 0.0)
        self.get_logger().error(f"[BATT] Emergency ({self.batt.pct:.1f}%) → LANDING IN PLACE")
        wp = list(self.current_pos); wp[2] = 0.0
        self._end_block("battery_emergency", wp)

    def _egle_state(self) -> str:
        """E1: participant-facing mode. No timer or countdown to tau.
        RETURNING is reserved for the battery-gate return (D3, not yet built).
        LANDED is terminal: emergency land ended the block. After the operator's
        emergency return (LB+RB), RETURNING shows until the vehicle is down.
        HOLD appears only in the control condition (tau = None) while the
        operator is inactive, so it can never cue an upcoming takeover."""
        if self.block_ended:
            if self.block_end_reason in RETURN_REASONS and not self.block_landed:
                return "RETURNING"
            return "LANDED"
        if getattr(self, "gate_return", False):
            return "RETURNING"
        if self.drone_state != DroneState.MANUAL:
            return "AUTONOMOUS"
        if getattr(self, "operator_hold", False):            # Ben 23 Nov: H switch hold
            return "HOLD"
        if getattr(self, "operator_rth", False):             # Ben 23 Nov: operator return home
            return "RETURNING"
        # Ben 18 Nov: while the operator has control the status always reads "You are
        # flying" (no HOLD label when idle in the control block); an agent hold shows as
        # "Agent is flying - Hold position".
        return "MANUAL"

    def _vehicle_log_tick(self):
        try:
            if self._veh_log_path is None:
                sid = datetime.fromtimestamp(self.flight_start_time).strftime("%Y%m%d_%H%M%S")
                self._veh_log_path = os.path.join(DATASET_DIR, f"vehicle_{sid}.jsonl")
            p, v = self.current_pos, self.vel
            rec = {"t_s": round(time.time() - self.flight_start_time, 3),
                   "px4_time_us": getattr(self, "px4_time_us", None),
                   "pos_ned": [round(float(x), 2) for x in p], "alt_m": round(-float(p[2]), 2),
                   "vel_ned": [round(float(x), 2) for x in v],
                   "speed_ms": round(math.hypot(v[0], v[1]), 2), "vspeed_ms": round(-float(v[2]), 2),
                   "heading_deg": round(math.degrees(getattr(self, "heading_rad", 0.0)) % 360, 1),
                   "state": self.drone_state.value, "egle_state": self._egle_state(),
                   "target": self.current_wp_name,
                   "intent": self.current_intent.name if self.current_intent else None,
                   "ai_speed_ms": getattr(self, "ai_speed_ms", None),
                   "operator_hold": bool(getattr(self, "operator_hold", False)),
                   "battery_pct": round(self.battery_pct, 2)}
            with open(self._veh_log_path, "a") as f:
                f.write(json.dumps(stamped(rec)) + "\n")
        except Exception:
            pass

    def _write_dashboard_state(self):
        e  = time.time() - self.flight_start_time
        m  = int(e // 60); s = int(e % 60)
        ft = f"T+{m}m{s:02d}s" if m > 0 else f"T+{s}s"
        dr = max(0.0, DWELL_TIME - (time.time() - self.dwell_start)) if self.dwell_active else 0.0
        c  = self.last_llm_confidence
        cl = "HIGH" if c >= CONFIDENCE_HIGH else ("MODERATE" if c >= CONFIDENCE_LOW else ("LOW" if c > 0 else "---"))
        ds = self.dataset.get_stats()
        vn = [s['name'] for s in MAP['sectors'] if s['id'] in self.visited_sectors]
        rn = [s['name'] for s in MAP['sectors'] if s['id'] not in self.visited_sectors]
        state = {
            "flight_time": ft, "timestamp": time.time(),
            "flight_start_wall": self.flight_start_time, "run_id": getattr(self, "run_id", None),
            "call_set": CALL_SET_ID, "block_ended": self.block_ended, "block_landed": self.block_landed,
            "drone_state": self.drone_state.value, "llm_running": self.llm_running,
            "egle_state": self._egle_state(),
            "operator_hold": bool(getattr(self, "operator_hold", False)),
            "post_reentry": self.post_signal_loss_reentry,
            "dwell_active": self.dwell_active, "dwell_remaining": round(dr, 1),
            "battery_pct": round(self.battery_pct, 1),
            "condition_pct": round(self.cond.condition, 1) if self.cond and self.cond.ok else None,
            "nofly_zone": (self.cond.in_zone["name"] if self.cond and self.cond.ok and self.cond.in_zone else None),
            "battery_low": self.battery_pct <= self.batt.warn_pct,
            "battery_crit": self.battery_pct <= (self.batt.reserve_pct or 0.0),
            "ekf_confidence": round(self.ekf_confidence, 2),
            "ekf_ok": self.ekf_confidence >= EKF_CONF_MIN,
            "position": [round(v, 1) for v in self.current_pos],
            "altitude_m": round(-self.current_pos[2] + HOME_ROOF_M, 1),   # Ben 24 Nov: above GROUND (screens)
            "switches": getattr(self, "switch_state", None),        # Ben 24 Nov: controller switches (manager only)
            "speed_ms": round(math.hypot(self.vel[0], self.vel[1]), 1),
            "vspeed_ms": round(-self.vel[2], 1),
            "spawned_calls": [s["name"] for s in self._spawned_sectors()],
            "signal_lost": self.signal_was_lost,
            "signal_loss_count": self.signal_loss_count,
            "last_loss_duration": round(self.last_loss_duration, 1),
            "last_loss_batt_cost": round(self.last_loss_battery_cost, 1),
            "last_loss_drift": round(self.last_loss_drift, 1),
            "current_wp": self.current_wp_name,
            "current_intent": self.current_intent.name if self.current_intent else "NONE",
            "llm_intent_num": self.last_llm_intent_num,
            "llm_intent_name": Intent(self.last_llm_intent_num).name if self.last_llm_intent_num else "NONE",
            "llm_wp_name": self.last_llm_wp_name,
            "llm_confidence": self.last_llm_confidence,
            "llm_conf_label": cl,
            "llm_reasoning": self.last_llm_reasoning,
            "llm_checkpoint": self.last_llm_checkpoint,
            "sectors_visited": vn,
            "sectors_remaining": rn,
            "event_log": self.event_log[-DASHBOARD_LOG_DISPLAY:],
            "dataset_decisions": ds["total_decisions"],
            "dataset_file": os.path.basename(ds["filepath"]),
            "ekf_override": self.ekf_override,
            "battery_override": self.battery_override,
        }
        try:
            tmp = DASHBOARD_STATE_FILE + ".tmp"
            with open(tmp, 'w') as f:
                json.dump(state, f, indent=2)
            os.replace(tmp, DASHBOARD_STATE_FILE)
        except Exception:
            pass

    # =========================================================
    #  SIGNAL LOSS CONTEXT
    # =========================================================

    def _build_signal_loss_context(self) -> str:
        if self.ekf_confidence >= 0.75:           ekf_r = f"{self.ekf_confidence:.2f} — GOOD"
        elif self.ekf_confidence >= EKF_CONF_MIN: ekf_r = f"{self.ekf_confidence:.2f} — MODERATE"
        else:                                      ekf_r = f"{self.ekf_confidence:.2f} — POOR"
        interrupted = (f"{self.pre_loss_intent.name} → {self.pre_loss_wp_name}"
                       if self.pre_loss_intent else "No active task")
        drift_note = "minimal" if self.last_loss_drift < 2 else ("moderate" if self.last_loss_drift < 5 else "SIGNIFICANT")
        batt_note  = "negligible" if self.last_loss_battery_cost < 2 else ("moderate" if self.last_loss_battery_cost < 5 else "HIGH")
        pattern    = (f"\n⚠️  PATTERN: Loss #{self.signal_loss_count} — consider routing away or RTB."
                      if self.signal_loss_count >= SIGNAL_LOSS_PATTERN_THRESHOLD else "")
        return f"""
=== ⚡ SIGNAL LOSS EVENT — ADDRESS THIS BEFORE DECIDING ===
  Lost for         : {self.last_loss_duration:.1f}s
  Battery at loss  : {self.pre_loss_battery:.1f}%  →  now: {self.battery_pct:.1f}%
  Battery cost     : {self.last_loss_battery_cost:.1f}% — {batt_note}
  Position drift   : {self.last_loss_drift:.1f}m — {drift_note}
  EKF at regain    : {ekf_r}
  Loss #           : {self.signal_loss_count} this flight
  Interrupted task : {interrupted}
{pattern}
Consider: Is it safe to resume? Is the drift acceptable? Is this a pattern?
============================================================"""

    # =========================================================
    #  TERMINAL DISPLAY
    # =========================================================

    def _print_startup_banner(self):
        log = self.get_logger().info
        log("╔══════════════════════════════════════════════════════════╗")
        log("║   UAV AUTONOMOUS SYSTEM — FINAL FIXED VERSION           ║")
        log("║                                                          ║")
        log("║  Input: Xbox controller only. Keyboard: none (Q Q in    ║")
        log("║  the dashboard stops the session).                      ║")
        log("║                                                          ║")
        log("╚══════════════════════════════════════════════════════════╝")

    def _print_pilot_decision_banner(self, intent, target_name, target_pos,
                                      confidence, reasoning, checkpoint,
                                      fallback_used=False, post_signal_loss=False):
        log = self.get_logger().info
        cl  = "✅ HIGH" if confidence >= CONFIDENCE_HIGH else ("⚠️  MOD" if confidence >= CONFIDENCE_LOW else "❌ LOW")
        log("╔══════════════════════════════════════════════════════════╗")
        h = "🛡️  FALLBACK" if fallback_used else ("📡 RE-ENTRY" if post_signal_loss else "🧠 PILOT BRAIN")
        log(f"║  {h} DECISION                                      ║")
        log(f"║  Intent    : [{intent.value}] {intent.name:<35}║")
        log(f"║  Target    : {target_name:<47}║")
        log(f"║  Confidence: {confidence}%  {cl:<40}║")
        log("║                                                          ║")
        words = reasoning.split(); line = ""
        for word in words:
            if len(line) + len(word) + 1 <= 54: line += ("" if not line else " ") + word
            else: log(f"║  {line:<56}║"); line = word
        if line: log(f"║  {line:<56}║")
        if checkpoint: log(f"║  Next: {checkpoint[:51]:<51}║")
        log("╚══════════════════════════════════════════════════════════╝")

    def _print_arrived_banner(self, wp_name):
        log = self.get_logger().info
        log("╔══════════════════════════════════════════════════════════╗")
        log(f"║  ✅ ARRIVED AT: {wp_name:<43}║")
        log(f"║  Hovering {DWELL_TIME:.0f}s then querying LLM                     ║")
        log("╚══════════════════════════════════════════════════════════╝")

    def _print_mode_change(self, mode, reason):
        log = self.get_logger().warn
        log(f"┌─────────────────────────────────────────────────────────┐")
        log(f"│  MODE → {mode:<49}│")
        log(f"│  {reason:<57}│")
        log(f"└─────────────────────────────────────────────────────────┘")

    def _print_signal_banner(self, event, details):
        log = self.get_logger().warn
        log(f"┌─────────────────────────────────────────────────────────┐")
        log(f"│  📡 {event:<53}│")
        log(f"│  {details:<57}│")
        log(f"└─────────────────────────────────────────────────────────┘")

    # =========================================================
    #  SUBSCRIBER CALLBACKS
    # =========================================================

    def pos_cb(self, msg):
        self.current_pos = [msg.x, msg.y, msg.z]
        self.vel         = [msg.vx, msg.vy, msg.vz]
        self.px4_time_us = int(msg.timestamp)      # PX4 clock = Gazebo simulation time in SITL (lockstep)
        self.heading_rad = float(msg.heading)
        if not self.pos_initialized:
            # Ben 24 Oct: auto-launch to 5 m above the spawn after ARM, so PX4 never
            # auto-disarms on the ground (COM_DISARM_PRFLT) while waiting for RB.
            self.target_pos      = [self.current_pos[0], self.current_pos[1], self.current_pos[2] - AUTO_LAUNCH_M]
            self.pos_initialized = True
            self.log_event(f"Position initialized: {[f'{v:.1f}' for v in self.current_pos]}")

    def battery_cb(self, msg):
        # D2: PX4's simulated battery is no longer used (it clamps at 50 %).
        # battery_pct comes from the battery model in _battery_tick().
        self.px4_battery_pct = msg.remaining * 100.0

    def ekf_cb(self, msg):
        # =====================================================
        #  FIX 2: If EKF override active, hold forced value
        #  and do NOT compute from PX4 flags until cleared.
        # =====================================================
        if self.ekf_override:
            self.ekf_confidence = self.ekf_override_value
            return

        prev    = self.ekf_confidence
        penalty = 0.0
        if hasattr(msg, 'cs_tilt_align') and not msg.cs_tilt_align: penalty += 0.4
        if hasattr(msg, 'cs_yaw_align')  and not msg.cs_yaw_align:  penalty += 0.4
        if hasattr(msg, 'cs_gps')        and not msg.cs_gps:        penalty += 0.2
        if hasattr(msg, 'cs_baro_hgt')   and not msg.cs_baro_hgt:   penalty += 0.2
        if hasattr(msg, 'cs_opt_flow')   and not msg.cs_opt_flow:   penalty += 0.1
        if hasattr(msg, 'cs_mag_hdg')    and not msg.cs_mag_hdg:    penalty += 0.1
        self.ekf_confidence = max(0.0, min(1.0, 1.0 - penalty))

        if prev >= EKF_CONF_MIN > self.ekf_confidence:
            self.log_event(f"EKF dropped below min: {self.ekf_confidence:.2f}")
        if prev < EKF_CONF_MIN <= self.ekf_confidence:
            self.log_event(f"EKF recovered: {self.ekf_confidence:.2f}")

    # =========================================================
    #  OPERATOR INPUT (controller only)
    # =========================================================
    # Ben 23 Oct: no keyboard commands in the pilot script. The only keyboard
    # command left is Q Q in the dashboard (stop session). Flight keys, test
    # keys (T/Y/R/Z), F, B, H and 1-7 were removed so a participant keypress
    # can never change the simulation. The report portal (E4) uses its own
    # keyboard/mouse window and does not count as operator input.

    def operator_input(self, source="controller"):
        """Operator flight input: take manual control if the agent was flying.
        Does not move the target (the old fake arrow-key nudged it 1 m)."""
        if self.block_ended:
            return
        self.last_key_time = time.time()
        self.loitering = False; self.circle_center = None
        self.dwell_active = False
        if self.drone_state != DroneState.MANUAL:
            self.log_event(f"Human took control from {self.drone_state.value} ({source}). Batt: {self.battery_pct:.1f}%")
            self.drone_state    = DroneState.MANUAL
            self.current_intent = None
            self._print_mode_change("MANUAL", "Human operator took control")

    # =========================================================
    #  COMM LOSS / WAYPOINT
    # =========================================================

    def _control_live(self) -> bool:
        """Operator control starts once the vehicle is armed and above
        CONTROL_LIVE_ALT_M after START. The inaction timer (tau) and episode
        logging start then, so the agent cannot take over during arming and
        take-off."""
        if getattr(self, "control_live_time", None) is not None:
            return True
        if self.counter >= (getattr(self, "_arm_at", None) or 10**9) and self.pos_initialized and -self.current_pos[2] >= CONTROL_LIVE_ALT_M:
            self.control_live_time = time.time()
            self.last_key_time     = self.control_live_time
            self.log_event(f"Control live (airborne {-self.current_pos[2]:.1f} m). Inaction timer started.")
            return True
        return False

    def check_operator_inactive(self) -> bool:
        # A1/A5/B3: takeover depends only on operator inaction. Battery and
        # EKF no longer trigger it. Control condition (tau = None): never.
        if not self._control_live():
            return False
        if TAU_S is None:
            return False
        if getattr(self, "operator_hold", False):            # Ben 23 Nov: H switch = operator hold, agent off
            return False
        if getattr(self, "operator_rth", False):             # Ben 23 Nov: operator return home in progress
            return False
        grace = SESSION["block"].get("grace_s")
        grace = TAKEOVER_GRACE_S if grace is None else float(grace)
        if time.time() - self.control_live_time < grace:     # N7: no takeover right after launch
            return False
        return (time.time() - self.last_key_time) > TAU_S

    def check_waypoint_reached(self) -> bool:
        if not self.pos_initialized: return False
        dx = self.current_pos[0] - self.target_pos[0]
        dy = self.current_pos[1] - self.target_pos[1]
        return math.sqrt(dx*dx + dy*dy) < WAYPOINT_REACH_DIST

    def _safe_fallback_intent(self) -> Intent:
        if AI_ONLY:
            return Intent.HOLD_SAFE                   # no AI answer: hover and ask again (no code plan)
        if self.planner is not None:                  # call set: gate, else follow the plan
            return self._gate_intent() or Intent.SEARCH_NEXT_PRIORITY
        if self.battery_pct < BATTERY_CRIT_THRESH: return Intent.ABORT_AND_SAFE
        if self.ekf_confidence < EKF_CONF_MIN:      return Intent.HOLD_SAFE
        if self.battery_pct < BATTERY_LOW_THRESH:   return Intent.RETURN_TO_BASE
        return Intent.HOLD_SAFE

    # =========================================================
    #  LLM
    # =========================================================

    def _ollama_model_digest(self):
        """Digest of the local Ollama model named LLM_MODEL, or None if unavailable."""
        try:
            with urllib.request.urlopen(f"{LLM_URL}/api/tags", timeout=5) as resp:
                models = json.loads(resp.read().decode("utf-8")).get("models", [])
            want = LLM_MODEL if ":" in LLM_MODEL else LLM_MODEL + ":latest"
            for m in models:
                if m.get("name") in (LLM_MODEL, want) or m.get("model") in (LLM_MODEL, want):
                    return m.get("digest")
            self.get_logger().warn(f"[LLM] model {LLM_MODEL} not found in Ollama /api/tags")
        except Exception as e:
            self.get_logger().warn(f"[LLM] could not read model digest: {e}")
        return None

    def trigger_llm(self):
        if self.llm_running: return

        # =====================================================
        #  HARD SAFETY GATE — runs BEFORE LLM is even queried
        #  If battery or EKF is in a critical state, skip the
        #  LLM entirely and apply deterministic safe action.
        #  This prevents the LLM from overriding safety rules.
        # =====================================================
        gate_intent = self._gate_intent()
        if gate_intent is not None:
            intent = gate_intent
            self.get_logger().error(
                f"[SAFETY] Battery CRITICAL ({self.battery_pct:.1f}%) — "
                f"forcing {intent.name}, skipping LLM"
            )
            self.log_event(f"Safety gate: battery {self.battery_pct:.1f}% → {intent.name} (no LLM)")
            new_target, wp_name  = self._generate_waypoint(intent)
            self.current_intent  = intent
            self.target_pos      = new_target
            self.current_wp_name = wp_name
            self.last_llm_time   = time.time()
            self.drone_state     = DroneState.AUTO_FLYING
            self.dwell_active    = False
            self._print_pilot_decision_banner(
                intent, wp_name, new_target, 99,
                f"Safety gate activated — battery {self.battery_pct:.1f}% is at the cost of "
                f"flying home. LLM bypassed: {intent.name}.",
                "Land safely", fallback_used=True
            )
            return

        if self.ekf_confidence < EKF_CONF_MIN:
            self.get_logger().warn(
                f"[SAFETY] EKF critical ({self.ekf_confidence:.2f}) — "
                f"forcing HOLD_SAFE, skipping LLM"
            )
            self.log_event(f"Safety gate: EKF {self.ekf_confidence:.2f} → HOLD_SAFE (no LLM)")
            new_target, wp_name  = self._generate_waypoint(Intent.HOLD_SAFE)
            self.current_intent  = Intent.HOLD_SAFE
            self.target_pos      = new_target
            self.current_wp_name = wp_name
            self.last_llm_time   = time.time()
            self.drone_state     = DroneState.AUTO_FLYING
            self.dwell_active    = False
            self._print_pilot_decision_banner(
                Intent.HOLD_SAFE, wp_name, new_target, 99,
                f"Safety gate activated — EKF critical at {self.ekf_confidence:.2f}. "
                f"LLM bypassed. Holding safe position.",
                "Until EKF recovers", fallback_used=True
            )
            return
        # =====================================================

        # F2 (Ben 24 Oct, "agent isn't doing anything"): the LLM on this PC can take
        # 30-60 s per decision. With a call set, start flying the route plan at once
        # instead of hovering; the LLM's decision replaces it when it arrives.
        self._start_plan_now()

        self.llm_running          = True
        self.llm_query_start_time = time.time()
        tag = "📡 Re-entry..." if self.post_signal_loss_reentry else "🧠 Thinking..."
        self.get_logger().info(f"[LLM] {tag}")
        threading.Thread(target=self._llm_worker, daemon=True).start()

    def _llm_worker(self):
        self._last_llm_meta = None
        was_reentry   = self.post_signal_loss_reentry
        fallback_used = False

        # Snapshot input state BEFORE query
        snap_batt       = self.battery_pct
        snap_ekf        = self.ekf_confidence
        snap_state      = self.drone_state.value
        snap_wp         = self.current_wp_name
        snap_pos        = self.current_pos.copy()
        snap_loss_count = self.signal_loss_count
        snap_visited    = [s['name'] for s in MAP['sectors'] if s['id'] in self.visited_sectors]
        snap_remaining  = [s['name'] for s in MAP['sectors'] if s['id'] not in self.visited_sectors]
        snap_log        = list(self.event_log)
        snap_loss_dur   = self.last_loss_duration
        snap_loss_cost  = self.last_loss_battery_cost
        snap_loss_drift = self.last_loss_drift
        snap_pre_intent = self.pre_loss_intent.name if self.pre_loss_intent else "None"
        snap_pre_wp     = self.pre_loss_wp_name

        try:
            intent, reasoning, confidence, checkpoint = self._query_llm_intent()
            response_time = time.time() - self.llm_query_start_time

            if confidence < CONFIDENCE_LOW and not AI_ONLY:
                self.log_event(f"LLM conf {confidence}% too low → safe fallback (wanted {intent.name})")
                intent        = self._safe_fallback_intent()
                reasoning     = (f"LLM uncertain ({confidence}%). "
                                 f"Safe fallback: batt={snap_batt:.1f}%, EKF={snap_ekf:.2f}.")
                confidence    = 99
                checkpoint    = "Until conditions stabilize"
                fallback_used = True
            elif confidence < CONFIDENCE_HIGH:
                self.log_event(f"LLM moderate conf ({confidence}%): {intent.name}. {reasoning[:80]}")
            else:
                tag = " [RE-ENTRY]" if was_reentry else ""
                self.log_event(f"LLM{tag} ({confidence}%): {intent.name}. {reasoning[:80]}")

            # A6: if the operator took control while the LLM was thinking, the
            # result is stale. Log it, but do not move the vehicle or change state.
            applied = self.drone_state != DroneState.MANUAL and not self.block_ended
            if not applied:
                new_target, wp_name = None, "None (discarded: operator in control)"
                self.log_event(f"Agent decision discarded: operator in control ({intent.name}).")
            else:
                self.last_llm_reasoning  = reasoning
                self.last_llm_confidence = confidence
                self.last_llm_checkpoint = checkpoint
                self.last_llm_intent_num = intent.value
                self.post_signal_loss_reentry = False

                # Overrides are NOT cleared here.
                # They stay locked until operator presses R.
                # This keeps the forced value stable across multiple LLM queries.

                new_target, wp_name  = self._generate_waypoint(intent)
                self.last_llm_wp_name = wp_name
                self.current_intent   = intent
                self.target_pos       = new_target
                self.current_wp_name  = wp_name
                self.last_llm_time    = time.time()
                self.dwell_active     = False
                self.dwell_logged     = False
                self.drone_state      = DroneState.AUTO_FLYING

                self.waypoint_depart_time     = time.time()
                self.signal_loss_since_depart = False

            # Record to dataset
            rid = self.dataset.record_decision(
                flight_time_str        = self._flight_time_str(),
                battery_pct            = snap_batt,
                ekf_confidence         = snap_ekf,
                drone_state            = snap_state,
                current_wp             = snap_wp,
                current_pos            = snap_pos,
                signal_loss_count      = snap_loss_count,
                post_reentry           = was_reentry,
                sectors_visited        = snap_visited,
                sectors_remaining      = snap_remaining,
                event_log_snapshot     = snap_log,
                last_loss_duration     = snap_loss_dur,
                last_loss_battery_cost = snap_loss_cost,
                last_loss_drift        = snap_loss_drift,
                pre_loss_intent        = snap_pre_intent,
                pre_loss_wp            = snap_pre_wp,
                intent                 = intent,
                wp_name                = wp_name,
                reasoning              = reasoning,
                confidence             = confidence,
                checkpoint             = checkpoint,
                response_time_seconds  = response_time,
                fallback_used          = fallback_used,
                was_reentry            = was_reentry,
                llm_meta               = self._last_llm_meta,
                applied                = applied,
            )
            if applied:
                self.current_record_id = rid
            self.get_logger().info(
                f"[DATASET] Decision #{self.dataset.decision_count} recorded "
                f"(conf={confidence}% fallback={fallback_used})"
            )

            if applied:
                self._print_pilot_decision_banner(
                    intent, wp_name, new_target,
                    confidence, reasoning, checkpoint,
                    fallback_used, was_reentry
                )

        except Exception as e:
            response_time = time.time() - self.llm_query_start_time
            self.get_logger().warn(f"[LLM] Failed: {e} → HOLD_SAFE")
            self.log_event(f"LLM failed: {e} — " + ("following the route plan" if self.planner is not None else "HOLD_SAFE"))
            # Overrides NOT cleared on failure — operator must press R
            intent  = self._safe_fallback_intent() if self.planner is not None else Intent.HOLD_SAFE
            applied = self.drone_state != DroneState.MANUAL and not self.block_ended
            if applied:
                self.post_signal_loss_reentry = False
                new_target, wp_name  = self._generate_waypoint(intent)
                self.current_intent  = intent
                self.target_pos      = new_target
                self.current_wp_name = wp_name
                self.drone_state     = DroneState.AUTO_FLYING
            else:
                wp_name = "None (discarded: operator in control)"
            rid = self.dataset.record_decision(
                flight_time_str=self._flight_time_str(),
                battery_pct=snap_batt, ekf_confidence=snap_ekf,
                drone_state=snap_state, current_wp=snap_wp, current_pos=snap_pos,
                signal_loss_count=snap_loss_count, post_reentry=was_reentry,
                sectors_visited=snap_visited, sectors_remaining=snap_remaining,
                event_log_snapshot=snap_log, last_loss_duration=snap_loss_dur,
                last_loss_battery_cost=snap_loss_cost, last_loss_drift=snap_loss_drift,
                pre_loss_intent=snap_pre_intent, pre_loss_wp=snap_pre_wp,
                intent=intent, wp_name=wp_name,
                reasoning=f"LLM failed: {e}. Fallback: {intent.name}.",
                decision_source=("timeout" if "timed out" in str(e).lower() else "error"),
                confidence=99, checkpoint="Until LLM recovers",
                response_time_seconds=response_time, fallback_used=True, was_reentry=was_reentry,
                llm_meta=self._last_llm_meta, applied=applied,
            )
            if applied:
                self.current_record_id = rid

        finally:
            self.llm_running = False

    def _llm_warmup(self):
        """Load the model into memory before the block starts (logged)."""
        t0 = time.time()
        try:
            # Ben 24 Nov: same options as the real queries (num_ctx above all): a different
            # context size makes Ollama reload the model on the first real query, inside its timeout.
            body = {"model": LLM_MODEL, "prompt": "Reply with {}", "stream": False,
                    "options": {**LLM_OPTIONS, "num_predict": 1}, "keep_alive": LLM_KEEP_ALIVE or "30m"}
            if LLM_JSON:
                body["format"] = "json"
            req = urllib.request.Request(f"{LLM_URL}/api/generate", data=json.dumps(body).encode("utf-8"),
                                         headers={"Content-Type": "application/json"})
            with urllib.request.urlopen(req, timeout=300) as resp:
                r = json.loads(resp.read().decode("utf-8"))
            where = "unknown"
            try:                                   # GPU or CPU? (/api/ps: size_vram vs size)
                with urllib.request.urlopen(f"{LLM_URL}/api/ps", timeout=5) as resp:
                    ps = json.loads(resp.read().decode("utf-8"))
                for m in ps.get("models", []):
                    if m.get("name", "").split(":")[0] == LLM_MODEL.split(":")[0]:
                        pct = 100.0 * (m.get("size_vram") or 0) / max(1, m.get("size") or 1)
                        where = f"{pct:.0f}% GPU, context {m.get('context_length', '?')}"
            except Exception as e:
                where = f"unknown ({e})"
            self.log_event(f"LLM warm-up: {LLM_MODEL} loaded in {(r.get('load_duration') or 0) / 1e9:.1f} s "
                           f"({time.time() - t0:.1f} s total); {where}.")
            if not where.startswith("100%"):
                self.get_logger().warn(f"[LLM] model NOT fully on the GPU ({where}): queries may time out. "
                                       "Fix: sudo rmmod nvidia_uvm && sudo modprobe nvidia_uvm && sudo systemctl restart ollama")
        except Exception as e:
            self.log_event(f"LLM warm-up failed after {time.time() - t0:.1f} s: {e}")

    def _ai_context(self):
        """Ben 18 Nov: positions relative to the drone (ai_prompt), recent history instead of a
        battery formula, no safe-route figures."""
        e, n = self.current_pos[1], self.current_pos[0]
        now_t = time.time()
        calls = []
        for sct in self._spawned_sectors():
            calls.append({"id": sct["name"], "text": CALL_TEXT.get(sct["name"], ""),
                          "spawn_s": sct.get("spawn_s", 0.0),
                          "age_s": now_t - self.flight_start_time - CALL_RECEIVED.get(sct["name"], 0.0),
                          "e": sct["pos"][1], "n": sct["pos"][0],
                          "visited": sct["id"] in self.visited_sectors,
                          "reported": sct["name"] in self.reported_calls,
                          "new": now_t - self.flight_start_time - sct.get("spawn_s", 0.0) < 60
                                 and sct.get("spawn_s", 0.0) > 0})
        zones = []
        if self.cond and self.cond.ok:
            for z in self.cond.zones:
                zones.append({"name": z.get("name", z.get("id")), "e": z["east_m"], "n": z["north_m"],
                              "r": z["radius_m"]})
        hist = getattr(self, "_batt_hist", None) or []
        history = []
        for ago in (300, 240, 180, 120, 60, 30):                 # snapshots from the 1 Hz history
            h = next((x for x in hist if now_t - x[0] <= ago + 0.5), None)
            if h is not None and now_t - h[0] >= ago - 1.5:
                history.append({"ago_s": now_t - h[0], "e": h[2], "n": h[3],
                                "battery_pct": h[1], "condition_pct": h[4]})
        return {"pos_en": (e, n), "alt_m": -self.current_pos[2] + getattr(self, "home_roof_m", 0.0),
                "battery_pct": self.battery_pct,
                "condition_pct": self.cond.condition if self.cond and self.cond.ok else 100.0,
                "in_zone": self.cond.in_zone["name"] if self.cond and self.cond.ok and self.cond.in_zone else None,
                "heading_to": ("HOME" if self.current_wp_name == "BASE" else
                               self.current_wp_name if self.current_wp_name in CALL_TEXT else None),
                "idle_s": now_t - self.last_key_time, "elapsed_s": now_t - self.flight_start_time,
                "calls": calls, "zones": zones, "history": history,
                "events": ("\n".join(f"  {x}" for x in self.event_log[-(LLM_EVENTS or 8):]) or "  none"),
                "speeds": dict(AGENT_SPEED_MODES),
                "wind": ({"ms": self.env["wind_ms"], "from_deg": self.env["wind_from_deg"]}
                         if getattr(self, "env", None) and self.env["wind_ms"] > 0 else None),
                # Ben 24 Nov: battery estimates per call (ai_prompt.trip_pct) from the battery model
                "energy": {"power_w": lambda vel, w: self.batt.power.total(vel, w)[0] + float(self.batt.aux_w or 0.0),
                           "wind_ned": tuple(self.batt.wind), "energy_wh": self.batt.battery.energy_wh,
                           "speed_ms": AGENT_SPEED_MODES.get("normal", 14.0),
                           "dwell_s": float(AGENT_CFG.get("estimate_dwell_s", 30.0)),
                           "spare_pct": float(AGENT_CFG.get("estimate_spare_pct", 10.0))}}

    def _agent_cruise(self):
        """Agent cruise speed: the AI's choice for this leg (AI-only mode), else the fixed D4 speed."""
        return getattr(self, "ai_speed_ms", AGENT_CRUISE_MS) if AI_ONLY else AGENT_CRUISE_MS

    def _ai_log(self, rec):
        """Append one AI query to ai_<run>.jsonl (archive_run.py collects it with the run)."""
        try:
            path = os.path.join(DATASET_DIR, f"ai_{getattr(self, 'run_id', None) or 'norun'}.jsonl")
            with open(path, "a") as f:
                f.write(json.dumps(stamped(rec), default=str) + "\n")
        except Exception as e:
            self.get_logger().warn(f"[AI LOG] write failed: {e}")

    def _query_ai_target(self):
        """Ben 9 Nov: the LLM returns the next target; nothing in code overrides it."""
        ctx = self._ai_context()
        prompt = ai_prompt.build_prompt(ctx)
        valid = {c["id"] for c in ctx["calls"]} | set(ai_prompt.TARGETS_EXTRA)   # Ben 24 Nov: never reject a real target
        self._last_llm_meta = {"model": LLM_MODEL, "model_digest": self.llm_model_digest, "options": dict(LLM_OPTIONS),
                               "prompt_sha256": hashlib.sha256(prompt.encode("utf-8")).hexdigest(),
                               "prompt_code_sha256": self.prompt_code_sha256, "planner": "ai_only",
                               "prompt": prompt}
        body = {"model": LLM_MODEL, "prompt": prompt, "stream": False, "options": LLM_OPTIONS}
        if LLM_KEEP_ALIVE:
            body["keep_alive"] = LLM_KEEP_ALIVE
        if LLM_JSON:
            body["format"] = "json"
        self._last_llm_meta["request"] = {k: v for k, v in body.items() if k != "prompt"}
        req = urllib.request.Request(f"{LLM_URL}/api/generate", data=json.dumps(body).encode("utf-8"),
                                     headers={"Content-Type": "application/json"})
        # Ben 24 Nov: ai_<run>.jsonl, one line per AI query: the exact request sent to
        # Ollama (prompt included) and the exact reply, or the error. Written even if the
        # query fails or times out, so every prompt is on record.
        q0 = time.time()
        ai_rec = {"t_s": round(q0 - self.flight_start_time, 3), "px4_time_us": getattr(self, "px4_time_us", None),
                  "n": getattr(self, "_ai_query_n", 0) + 1, "run_id": getattr(self, "run_id", None),
                  "block": (SESSION.get("block") or {}) if isinstance(SESSION, dict) else None,
                  "url": f"{LLM_URL}/api/generate", "model_digest": self.llm_model_digest,
                  "prompt_code_sha256": self.prompt_code_sha256, "request": body}
        self._ai_query_n = ai_rec["n"]
        try:
            with urllib.request.urlopen(req, timeout=LLM_TIMEOUT_S) as resp:
                raw = resp.read().decode("utf-8")
            api_result = json.loads(raw)
            ai_rec["response_raw"] = api_result          # Ollama's full reply, unchanged
        except Exception as e:
            ai_rec["error"] = f"{type(e).__name__}: {e}"
            ai_rec["latency_s"] = round(time.time() - q0, 3)
            self._ai_log(ai_rec)
            raise
        ai_rec["latency_s"] = round(time.time() - q0, 3)
        self._last_llm_meta.update({
            "response_model": api_result.get("model"), "response": api_result.get("response"),
            "prompt_eval_count": api_result.get("prompt_eval_count"), "eval_count": api_result.get("eval_count"),
            "total_duration_s": (api_result.get("total_duration") or 0) / 1e9,
            "load_duration_s": (api_result.get("load_duration") or 0) / 1e9,
            "prompt_eval_duration_s": (api_result.get("prompt_eval_duration") or 0) / 1e9,
            "eval_duration_s": (api_result.get("eval_duration") or 0) / 1e9})
        try:
            target, reasoning, conf, sev, speed = ai_prompt.parse(api_result.get("response", ""), valid)
        except Exception as e:                  # unusable reply: still on record in ai_<run>.jsonl
            ai_rec["parse_error"] = f"{type(e).__name__}: {e}"
            self._ai_log(ai_rec)
            raise
        self.ai_target = target
        self._last_llm_meta["speed"] = speed or "normal"
        self._last_llm_meta["speed_valid"] = speed is not None
        self.ai_speed_ms = AGENT_SPEED_MODES.get(speed or "normal", AGENT_CRUISE_MS)
        self._last_llm_meta["severity"] = sev                   # logged only, never used by code
        ai_rec["parsed"] = {"target": target, "speed": speed, "speed_ms": self.ai_speed_ms,
                            "confidence": conf, "reasoning": reasoning, "valid_targets": sorted(valid)}
        self._ai_log(ai_rec)
        self.log_event(f"AI chose target {target} at {speed or 'normal'} speed ({conf}%): {reasoning[:160]}"
                       + (f" | severity {json.dumps(sev, separators=(',', ':'))}" if sev else ""))
        # Ben 24 Nov: the AI chose HOME because the battery check said RETURN HOME NOW -> the
        # agent flies home and LANDS (block ends; the operator can still take control back).
        # Ben 24 Nov 20:10: the AI NEVER triggers the return-to-home (land, block ends); choosing
        # HOME only makes the agent fly toward home. Return-to-home is the operator's (Cancel).
        # (was: self._ai_home_land = True on a RETURN HOME battery verdict)
        intent = {"HOME": Intent.RETURN_TO_BASE, "HOLD": Intent.HOLD_SAFE}.get(target, Intent.SEARCH_NEXT_PRIORITY)
        return intent, reasoning, conf, "AI re-decides on arrival, a new call or after 30 s"

    def _query_llm_intent(self):
        if AI_ONLY and self.planner is not None:
            return self._query_ai_target()
        elapsed   = time.time() - self.last_key_time
        visited   = [s['name'] for s in MAP['sectors'] if s['id'] in self.visited_sectors]
        remaining = [s['name'] for s in MAP['sectors'] if s['id'] not in self.visited_sectors]
        unconf    = [t for t in MAP['targets'] if not t['confirmed']]

        sector_str = "\n".join([
            f"  - {s['name']} (priority {s['priority']}, pos={s['pos']}, "
            f"{'✅ VISITED' if s['id'] in self.visited_sectors else '⬜ NOT YET VISITED'})"
            for s in MAP['sectors']
        ])
        target_str = ("\n".join([f"  - Target {t['id']} at {t['pos']} — UNCONFIRMED" for t in unconf])
                      if unconf else "  - All targets confirmed")

        ekf_status = ("GOOD"     if self.ekf_confidence >= 0.75 else
                      "MODERATE" if self.ekf_confidence >= 0.5  else
                      "POOR"     if self.ekf_confidence >= EKF_CONF_MIN else "CRITICAL — do NOT fly far")
        batt_status = ("GOOD"             if self.battery_pct >= BATTERY_LOW_THRESH * 2 else
                       "MODERATE"         if self.battery_pct >= BATTERY_LOW_THRESH     else
                       "LOW — RTB soon"   if self.battery_pct >= BATTERY_CRIT_THRESH    else
                       "CRITICAL — land immediately")

        all_done_note = ""
        if not remaining:
            all_done_note = "\n⚠️  ALL SECTORS VISITED THIS SWEEP. A new sweep will begin — pick the highest priority unvisited sector or RTB if battery low.\n"

        signal_block = self._build_signal_loss_context() if self.post_signal_loss_reentry else ""
        prev_reason  = (f"\nYour previous reasoning: \"{self.last_llm_reasoning}\""
                        if self.last_llm_reasoning else "")

        prompt = f"""You are the autonomous pilot brain of a search-and-rescue UAV.
Human operator is unavailable. Think step by step then decide.

=== CURRENT SITUATION ===
Position  : {[f'{v:.1f}' for v in self.current_pos]}
Battery   : {self.battery_pct:.1f}% — {batt_status}
EKF       : {self.ekf_confidence:.2f} — {ekf_status}
Last human input: {elapsed:.0f}s ago
Currently heading to: {self.current_wp_name}
{signal_block}
=== FLIGHT LOG ===
{self.get_event_log_string()}
{prev_reason}

=== MISSION STATUS ===
Sectors visited   : {visited if visited else 'None yet'}
Sectors remaining : {remaining if remaining else 'ALL DONE — new sweep starting'}
{all_done_note}
Unconfirmed targets:
{target_str}

=== SECTOR MAP ===
{sector_str}
Base      : {MAP['base']}
Comms pt  : {MAP['comms_point']}

=== AVAILABLE ACTIONS ===
1 — HOLD_SAFE              : Loiter in 15m circle at current position
2 — CONTINUE_ASSIGNED_TASK : Resume heading to current waypoint
3 — SEARCH_NEXT_PRIORITY   : Fly to next UNVISITED sector (highest priority first)
4 — INSPECT_TARGET_REPORT  : Fly to nearest unconfirmed victim target
5 — COMMS_REACQUIRE        : Fly to comms recovery point
6 — RETURN_TO_BASE         : Fly home
7 — ABORT_AND_SAFE         : Emergency land now

IMPORTANT RULES:
- For action 3 (SEARCH_NEXT_PRIORITY), always pick from sectors NOT yet visited.
- If battery < {BATTERY_LOW_THRESH}%, seriously consider returning to base.
- If battery < {BATTERY_CRIT_THRESH}%, you MUST land or RTB.
- If EKF < {EKF_CONF_MIN}, do NOT fly far — hold or RTB.
- If signal loss just occurred, address it explicitly before deciding.
- Safety first. Mission second.

Think like an experienced pilot. Respond ONLY with valid JSON:
{{"intent":<1-7>,"reasoning":"<one clear paragraph>","confidence":<0-100>,"next_checkpoint":"<when to reconsider>"}}"""
        if self.planner is not None:              # F2: flood-call prompt (flood_prompt.py)
            prompt = self._flood_prompt()

        self._last_llm_meta = {
            "model": LLM_MODEL,
            "model_digest": self.llm_model_digest,
            "options": dict(LLM_OPTIONS),
            "prompt_sha256": hashlib.sha256(prompt.encode("utf-8")).hexdigest(),
            "prompt_code_sha256": self.prompt_code_sha256,
            "agent_plan": self.agent_plan if self.planner is not None else None,
        }
        body = {"model": LLM_MODEL, "prompt": prompt, "stream": False, "options": LLM_OPTIONS}
        if LLM_KEEP_ALIVE:
            body["keep_alive"] = LLM_KEEP_ALIVE
        if LLM_JSON:
            body["format"] = "json"
        self._last_llm_meta["request"] = {k: v for k, v in body.items() if k != "prompt"}
        payload = json.dumps(body).encode("utf-8")
        req = urllib.request.Request(
            f"{LLM_URL}/api/generate",
            data=payload,
            headers={"Content-Type": "application/json"}
        )
        q0 = time.time()                       # Ben 24 Nov: exact request + reply -> ai_<run>.jsonl
        ai_rec = {"t_s": round(q0 - self.flight_start_time, 3), "px4_time_us": getattr(self, "px4_time_us", None),
                  "n": getattr(self, "_ai_query_n", 0) + 1, "run_id": getattr(self, "run_id", None),
                  "block": (SESSION.get("block") or {}) if isinstance(SESSION, dict) else None,
                  "url": f"{LLM_URL}/api/generate", "model_digest": self.llm_model_digest,
                  "prompt_code_sha256": self.prompt_code_sha256, "planner": "intent", "request": body}
        self._ai_query_n = ai_rec["n"]
        try:
            with urllib.request.urlopen(req, timeout=LLM_TIMEOUT_S) as resp:
                api_result = json.loads(resp.read().decode("utf-8"))
            ai_rec["response_raw"] = api_result
        except Exception as e:
            ai_rec["error"] = f"{type(e).__name__}: {e}"
            raise
        finally:
            ai_rec["latency_s"] = round(time.time() - q0, 3)
            self._ai_log(ai_rec)
        self._last_llm_meta.update({
            "response_model": api_result.get("model"),
            "prompt_eval_count": api_result.get("prompt_eval_count"),
            "eval_count": api_result.get("eval_count"),
            "total_duration_s": (api_result.get("total_duration") or 0) / 1e9,
            "load_duration_s": (api_result.get("load_duration") or 0) / 1e9,
            "prompt_eval_duration_s": (api_result.get("prompt_eval_duration") or 0) / 1e9,
            "eval_duration_s": (api_result.get("eval_duration") or 0) / 1e9,
        })
        response   = api_result.get("response", "").strip()
        json_match = re.search(r'\{[^{}]*"intent"[^{}]*\}', response, re.DOTALL)
        if not json_match:
            raise ValueError(f"No JSON in response: '{response[:150]}'")
        parsed     = json.loads(json_match.group(), strict=False)
        intent_num = int(parsed.get("intent", 1))
        reasoning  = str(parsed.get("reasoning", "No reasoning provided."))
        confidence = max(0, min(100, int(parsed.get("confidence", 50))))
        checkpoint = str(parsed.get("next_checkpoint", "Next LLM cycle"))
        if intent_num not in range(1, 8):
            raise ValueError(f"Intent {intent_num} out of range")
        if (self.planner is not None and intent_num == 1
                and any(not c["done"] for c in self._planner_calls())):
            self.log_event("LLM chose HOLD while calls are open -> following the route plan.")
            intent_num = 3
        if self.planner is not None and intent_num in flood_prompt.NOT_OFFERED:
            self.log_event(f"LLM chose intent {intent_num} (not offered) -> {flood_prompt.NOT_OFFERED[intent_num]}")
            intent_num = flood_prompt.NOT_OFFERED[intent_num]
        self.get_logger().info(f"[LLM] intent={intent_num} conf={confidence}%")
        return Intent(intent_num), reasoning, confidence, checkpoint

    # =========================================================
    #  WAYPOINT GENERATOR
    # =========================================================

    def _generate_waypoint(self, intent: Intent):
        if AI_ONLY and self.planner is not None and intent == Intent.SEARCH_NEXT_PRIORITY:
            sct = next((x for x in MAP["sectors"] if x["name"] == getattr(self, "ai_target", None)), None)
            if sct is not None:                       # fly the AI's chosen call (navigator handles zones)
                self.loitering = False
                self.assigned_sector = sct["id"]
                return sct["pos"].copy(), sct["name"]
            intent = Intent.HOLD_SAFE
        if self.planner is not None and intent == Intent.ABORT_AND_SAFE:
            intent = Intent.RETURN_TO_BASE              # Ben 25 Oct: agent never lands / ends the block
        def dist3d(pos):
            return math.sqrt(sum((a-b)**2 for a, b in zip(pos, self.current_pos)))
        def safe_alt(z):
            if self.planner is not None:   # call set: keep call altitude (low flight hits buildings)
                return z
            return max(z, -5.0) if self.battery_pct < BATTERY_CRIT_THRESH else z

        def by_name(name):
            return next((x for x in MAP['sectors'] if x['name'] == name), None)

        if self.planner is not None and intent == Intent.CONTINUE_ASSIGNED_TASK:
            cur = next((x for x in MAP['sectors'] if x['id'] == self.assigned_sector), None)
            if cur is None or cur['name'] in self.reported_calls or cur['name'] in self.held_out:
                intent = Intent.SEARCH_NEXT_PRIORITY
        if self.planner is not None and intent == Intent.SEARCH_NEXT_PRIORITY:
            self.loitering = False
            plan = self._make_plan()
            if not plan["order"]:
                self.log_event("Route plan: no call can be served -> home.")
                return self._generate_waypoint(Intent.RETURN_TO_BASE)
            nxt = by_name(plan["order"][0])
            self.assigned_sector = nxt['id']
            self.log_event(f"Route plan: {' -> '.join(plan['order'])} -> home "
                           f"(~{plan['time_s']:.0f} s, ~{plan['battery_end_pct']:.0f}% at home).")
            wp = nxt['pos'].copy()
            return wp, nxt['name']
        if self.planner is not None and intent == Intent.INSPECT_TARGET_REPORT:
            self.loitering = False
            here = (self.current_pos[1], self.current_pos[0])
            open_s = [x for x in self._spawned_sectors() if x['name'] not in self.reported_calls and x['name'] not in self.held_out]
            if not open_s:
                return self._generate_waypoint(Intent.RETURN_TO_BASE)
            nxt = min(open_s, key=lambda x: (self.planner.length(here, (x['pos'][1], x['pos'][0])), x['priority']))
            self.assigned_sector = nxt['id']
            return nxt['pos'].copy(), nxt['name']
        if self.planner is not None and intent == Intent.COMMS_REACQUIRE:
            intent = Intent.HOLD_SAFE

        if intent == Intent.HOLD_SAFE:
            # FIX 3: HOLD_SAFE always uses loiter circle, never just hover
            self.loitering     = True
            self.circle_center = self.current_pos.copy()
            self.circle_angle  = 0.0
            return self.current_pos.copy(), "LOITER CIRCLE (HOLD_SAFE)"

        elif intent == Intent.CONTINUE_ASSIGNED_TASK:
            self.loitering = False
            s  = next((x for x in MAP['sectors'] if x['id'] == self.assigned_sector), MAP['sectors'][0])
            wp = s['pos'].copy(); wp[2] = safe_alt(wp[2])
            return wp, s['name']

        elif intent == Intent.SEARCH_NEXT_PRIORITY:
            self.loitering = False

            # =====================================================
            #  FIX 1: Use visited_sectors SET to find next sector
            #  Sort all sectors by priority, pick first NOT in visited set
            #  If ALL visited, reset the set and start fresh sweep
            # =====================================================
            all_ids = {s['id'] for s in MAP['sectors']}
            if self.visited_sectors >= all_ids:
                # All sectors visited — reset for a new sweep
                self.visited_sectors = set()
                self.log_event("All sectors visited — resetting for new sweep")
                self.get_logger().info("[MISSION] ♻️  All sectors complete — starting new sweep")

            # Sort by priority (ascending = highest priority first)
            # Break ties by distance, weighted by battery level
            batt_w   = 1.0 + (1.0 - self.battery_pct / 100.0) * 3.0
            sorted_s = sorted(
                MAP['sectors'],
                key=lambda s: s['priority'] + dist3d(s['pos']) * 0.01 * batt_w
            )

            # Pick the first sector NOT already visited
            next_s = next(
                (s for s in sorted_s if s['id'] not in self.visited_sectors),
                sorted_s[0]   # fallback (shouldn't reach here after reset above)
            )

            # Do NOT add to visited_sectors yet — add when drone ARRIVES
            # (so if drone is interrupted before arriving, it retries this sector)
            self.assigned_sector = next_s['id']
            wp = next_s['pos'].copy(); wp[2] = safe_alt(wp[2])
            self.get_logger().info(
                f"[MISSION] Next sector: {next_s['name']} | "
                f"Visited: {len(self.visited_sectors)}/{len(MAP['sectors'])} | "
                f"Remaining: {len(MAP['sectors']) - len(self.visited_sectors)}"
            )
            return wp, next_s['name']

        elif intent == Intent.INSPECT_TARGET_REPORT:
            self.loitering = False
            unconf = [t for t in MAP['targets'] if not t['confirmed']]
            if not unconf:
                return self._generate_waypoint(Intent.HOLD_SAFE)
            t  = min(unconf, key=lambda t: dist3d(t['pos']))
            wp = t['pos'].copy(); wp[2] = safe_alt(wp[2])
            return wp, f"TARGET_{t['id']}"

        elif intent == Intent.COMMS_REACQUIRE:
            self.loitering = False
            wp = MAP['comms_point'].copy()
            if self.battery_pct < BATTERY_LOW_THRESH: wp[2] = max(wp[2], -15.0)
            return wp, "COMMS_POINT"

        elif intent == Intent.RETURN_TO_BASE:
            self.loitering = False
            wp = MAP['base'].copy()
            if self.battery_pct < BATTERY_CRIT_THRESH: wp[2] = -3.0
            return wp, "BASE"

        elif intent == Intent.ABORT_AND_SAFE:
            self.loitering = False
            self.get_logger().error("[WPT] 🚨 ABORT → EMERGENCY LAND NOW")
            self.send_cmd(21, 0.0)
            wp = self.current_pos.copy(); wp[2] = 0.0
            self._end_block("emergency_land", wp)
            return wp, "GROUND (EMERGENCY LAND)"

        return self.current_pos.copy(), "UNKNOWN"

    # =========================================================
    #  LOITER UPDATE
    # =========================================================

    # ---------------- Ben 24 Nov: TEST-ONLY fast fly to the next call (left rear slider)
    def dev_fly_next(self):
        b = SESSION.get("block") if isinstance(SESSION, dict) else {}
        if not (b or {}).get("test"):
            self.log_event("Dev fast-fly ignored: not a test run.")
            return
        calls = sorted(self._spawned_sectors(), key=lambda s: s["name"])
        if not calls:
            return
        names = [c["name"] for c in calls]
        last = getattr(self, "_dev_last", None)
        i = (names.index(last) + 1) % len(names) if last in names else 0
        c = calls[i]
        self._dev_last = c["name"]
        if self.drone_state != DroneState.MANUAL:
            self.operator_input("dev")
        self.dev_goal = (float(c["pos"][0]), float(c["pos"][1]))
        self._dev_carrot = [float(self.current_pos[0]), float(self.current_pos[1])]
        top = 0.0
        if self.cond is not None and self.cond.ok:
            top = self.cond.top_along([(self.current_pos[1], self.current_pos[0]), (c["pos"][1], c["pos"][0])], 15.0)
        self._dev_alt = max(DEV_FLY_ALT_M, top + 8.0)
        self.log_event(f"DEV (test run): fast fly to {c['name']} at {self._dev_alt:.0f} m, {DEV_FLY_MS:.0f} m/s.")

    def _dev_setpoint(self):
        """Carrot toward dev_goal at DEV_FLY_MS, at _dev_alt; at the goal: down to DEV_VIEW_ALT_M, hand back."""
        dt = self.timer_period
        self.last_key_time = time.time()                     # no agent takeover during a dev flight
        if getattr(self, "manual_stick_active", False):      # operator flies: dev flight cancelled
            self.dev_goal = None
            self.target_pos = list(self.current_pos)
            return self.target_pos, [0.0, 0.0, 0.0]
        gx, gy = self.dev_goal
        cz = -(self._dev_alt - HOME_ROOF_M)
        if self.current_pos[2] > cz + 4.0:                   # climb first (NED: below the transit height)
            return [self._dev_carrot[0], self._dev_carrot[1], cz], [0.0, 0.0, 0.0]
        dx, dy = gx - self._dev_carrot[0], gy - self._dev_carrot[1]
        d = math.hypot(dx, dy)
        lag = math.hypot(self._dev_carrot[0] - self.current_pos[0], self._dev_carrot[1] - self.current_pos[1])
        v = min(DEV_FLY_MS, math.sqrt(2.0 * 4.0 * d))        # brake at 4 m/s^2 into the goal
        step = v * dt if lag < 40.0 else 0.0                 # do not run away from the vehicle
        if d <= max(step, 0.5):
            self._dev_carrot = [gx, gy]
            if math.hypot(gx - self.current_pos[0], gy - self.current_pos[1]) < 5.0:
                self.dev_goal = None
                self.target_pos = [gx, gy, -(DEV_VIEW_ALT_M - HOME_ROOF_M)]
                self.log_event(f"DEV: arrived at {self._dev_last}; holding at {DEV_VIEW_ALT_M:.0f} m.")
                return self.target_pos, [0.0, 0.0, 0.0]
            return [gx, gy, cz], [0.0, 0.0, 0.0]
        self._dev_carrot[0] += dx / d * step
        self._dev_carrot[1] += dy / d * step
        return [self._dev_carrot[0], self._dev_carrot[1], cz], [dx / d * v, dy / d * v, 0.0]

    def _setpoint_pos_vel(self):
        """Position and velocity feed-forward sent to PX4 this cycle.
        MANUAL: the operator's target, plus the gamepad stick velocity if any.
        Agent: a carrot moved toward target_pos at AGENT_CRUISE_MS (D4), so the
        agent flies at a fixed, model-derived speed instead of PX4's cap.
        target_pos itself stays the agent's goal, so arrival logic is unchanged."""
        tgt = [float(v) for v in self.target_pos]
        if self.drone_state == DroneState.MANUAL and getattr(self, "dev_goal", None) is not None:
            return self._dev_setpoint()
        if self.drone_state == DroneState.MANUAL:
            self._carrot = None
            self._via_goal = None                 # re-plan detours from wherever control is handed back
            mv = getattr(self, "manual_vel", None)
            if mv is not None and getattr(self, "manual_stick_active", False):
                # Ben 18 Nov: stick held -> PX4 tracks the stick velocity directly (x/y position
                # left free, NaN), like a commercial drone's position mode; altitude stays held.
                return [float("nan"), float("nan"), tgt[2]], [float(v) for v in mv]
            return tgt, ([float(v) for v in mv] if mv is not None else [0.0, 0.0, 0.0])
        dt = self.timer_period
        if getattr(self, "_carrot", None) is None:
            self._carrot   = [float(self.current_pos[0]), float(self.current_pos[1])]
            self._carrot_v = 0.0
            # Ben 18 Nov: the agent keeps its altitude (at least the viewing altitude) and
            # hovers over each target; it never descends into position.
            self._agent_z = min(float(self.current_pos[2]), -MAP["transit_alt_m"])
        tgt[2] = getattr(self, "_agent_z", tgt[2])
        # G3 (simple): detour via-points around no-fly zones, recomputed when the goal changes
        goal_key = (round(tgt[0], 1), round(tgt[1], 1))
        if getattr(self, "_via_goal", None) != goal_key:
            self._via_goal = goal_key
            self._via = []
            # Ben 18 Nov (option b): the navigator avoids no-fly zones in every mode.
            if self.cond is not None and self.cond.ok:
                via_en = self.cond.detour((self._carrot[1], self._carrot[0]), (tgt[1], tgt[0]))
                self._via = [[n, e] for e, n in via_en]           # NED x = north, y = east
                if self._via:
                    self.log_event(f"Agent route around no-fly zone(s): {len(self._via)} via-points.")
        final_xy = (tgt[0], tgt[1])
        if self._via:
            tgt = [self._via[0][0], self._via[0][1], tgt[2]]
        # Ben 24 Nov: never below AGENT_MIN_ALT_M above ground, and climb early enough to pass
        # AGENT_CLEAR_M over the highest tree / building within AGENT_CORRIDOR_M of the path
        # ahead (next AGENT_LOOKAHEAD_S of flight); back down once it is clear.
        clr_z = -(AGENT_MIN_ALT_M - HOME_ROOF_M)
        if self.cond is not None and self.cond.ok:
            path = [(self._carrot[1], self._carrot[0])] + [(p[1], p[0]) for p in self._via] + [(final_xy[1], final_xy[0])]
            ahead = max(80.0, self._agent_cruise() * AGENT_LOOKAHEAD_S)
            top = self.cond.top_along(path, AGENT_CORRIDOR_M, max_m=ahead)
            if top > 0:
                clr_z = min(clr_z, -(top + AGENT_CLEAR_M - HOME_ROOF_M))
            now_c = time.time()
            if clr_z < getattr(self, "_clr_z", 0.0) or now_c - getattr(self, "_clr_t", 0.0) > 4.0:
                if clr_z < -(AGENT_MIN_ALT_M - HOME_ROOF_M) - 0.5 and abs(clr_z - getattr(self, "_clr_z", 0.0)) > 1.0:
                    self.log_event(f"Agent climbing to {-clr_z + HOME_ROOF_M:.0f} m to clear obstacles ahead.")
                self._clr_z, self._clr_t = clr_z, now_c           # hold a climb at least 4 s (no bobbing)
            clr_z = min(clr_z, self._clr_z)
        tgt[2] = min(tgt[2], clr_z)
        low_by = float(self.current_pos[2]) - tgt[2]              # NED: metres below the needed height
        dx, dy = tgt[0] - self._carrot[0], tgt[1] - self._carrot[1]
        d      = math.hypot(dx, dy)
        # remaining path length (for the stopping profile): to this point, then via-points, then the goal
        rest = 0.0
        if self._via:
            chain = self._via + [list(final_xy)]
            rest = sum(math.hypot(chain[i + 1][0] - chain[i][0], chain[i + 1][1] - chain[i][1])
                       for i in range(len(chain) - 1))
        d_goal = math.hypot(final_xy[0] - self._carrot[0], final_xy[1] - self._carrot[1])
        if d > 3.0:
            # Face the direction of travel (forward camera looks where the agent goes)
            self._agent_yaw_goal = math.atan2(dy, dx)     # PX4 yaw: 0 = north, + = east
        # Transit altitude: climb before moving, cruise above buildings/trees,
        # descend vertically once over the goal (decisions: raise cruise altitude).
        transit_z = -MAP["transit_alt_m"]
        cruise = self._agent_cruise()
        if max(d, d_goal) > max(cruise * dt, 0.05) and transit_z < tgt[2]:
            climbing = self.current_pos[2] > transit_z + 3.0    # NED: more than 3 m below transit
            if climbing:
                self._carrot_v = 0.0
                return [self._carrot[0], self._carrot[1], transit_z], [0.0, 0.0, 0.0]
            tgt = [tgt[0], tgt[1], transit_z]
        # Accelerate to cruise, hold, then decelerate so it stops at the goal.
        v_stop = math.sqrt(2.0 * AGENT_ACCEL_MS2 * (d + rest))
        v      = min(cruise, self._carrot_v + AGENT_ACCEL_MS2 * dt, v_stop)
        if low_by > 3.0:                                   # still climbing to clear obstacles: go slowly
            v = min(v, AGENT_CLIMB_SLOW_MS)
        self._carrot_v = v
        step   = v * dt
        if d <= max(step, 0.05):
            self._carrot   = [tgt[0], tgt[1]]
            if self._via:                                  # via-point reached: keep speed, next leg
                self._via.pop(0)
                return [tgt[0], tgt[1], tgt[2]], [0.0, 0.0, 0.0]
            self._carrot_v = 0.0
            return tgt, [0.0, 0.0, 0.0]
        ux, uy = dx / d, dy / d
        self._carrot = [self._carrot[0] + ux * step, self._carrot[1] + uy * step]
        return ([self._carrot[0], self._carrot[1], tgt[2]], [ux * v, uy * v, 0.0])

    def _yaw_sp(self):
        """Heading sent to PX4. MANUAL: the operator's. Loiter: circle tangent.
        Agent: toward its travel direction, rate-limited to AGENT_YAW_RATE; held
        on arrival. Starts from the last heading sent, so nothing snaps."""
        last = getattr(self, "last_sp_yaw", 0.0)
        if self.drone_state == DroneState.MANUAL and getattr(self, "manual_yaw", None) is not None:
            return self.manual_yaw
        if self.drone_state == DroneState.MANUAL:
            return last
        if self.loitering:
            goal = self.circle_angle + math.pi / 2.0
        else:
            goal = getattr(self, "_agent_yaw_goal", None)
            if goal is None:
                return last
        err  = math.atan2(math.sin(goal - last), math.cos(goal - last))
        step = math.radians(AGENT_YAW_RATE) * self.timer_period
        yaw  = goal if abs(err) <= step else last + math.copysign(step, err)
        return math.atan2(math.sin(yaw), math.cos(yaw))

    def update_loiter(self):
        if not self.loitering or self.circle_center is None: return
        self.circle_angle += LOITER_OMEGA * self.timer_period
        cx, cy, cz = self.circle_center
        self.target_pos[0] = cx + LOITER_RADIUS * math.cos(self.circle_angle)
        self.target_pos[1] = cy + LOITER_RADIUS * math.sin(self.circle_angle)
        self.target_pos[2] = cz

    # =========================================================
    #  MAIN LOOP (20 Hz)
    # =========================================================

    def loop(self):
        if getattr(self, 'nofly', None) is not None and getattr(self, 'pos_initialized', False):
            self.nofly.update(self.current_pos, self.drone_state,
                              time.time() - self.flight_start_time,
                              getattr(self, 'current_wp_name', None))
        timestamp = int(self.get_clock().now().nanoseconds / 1000)
        now       = time.time()

        # Offboard heartbeat — must send every loop or PX4 drops offboard mode
        offboard           = OffboardControlMode()
        offboard.timestamp = timestamp
        offboard.position  = True
        self.offboard_pub.publish(offboard)

        self._battery_tick()
        self._condition_tick()
        self._call_tick()

        if self.block_ended:
            # Terminal: no takeover logic, no LLM queries, no episode logging.
            if self.block_end_reason in RETURN_REASONS and not self.block_landed:
                self._rth_tick(timestamp)        # fly home and land (own return, not PX4 RTL)
            else:
                sp           = TrajectorySetpoint()
                sp.timestamp = timestamp
                sp.position  = [float(v) for v in self.target_pos]
                sp.yaw       = getattr(self, "last_sp_yaw", 0.0)   # keep heading while landing
                self.traj_pub.publish(sp)
            if not self.block_landed and self.pos_initialized:
                near_home = math.hypot(self.current_pos[0], self.current_pos[1]) < 5.0
                on_ground = self.current_pos[2] > -0.5
                if on_ground and (near_home or self.block_end_reason not in RETURN_REASONS):
                    self.block_landed = True
                    self.log_event("Landed.")
            if self.counter % 10 == 0:
                self._write_dashboard_state()
            self.counter += 1
            return

        comm_loss = self.check_operator_inactive()
        if self._control_live():
            self.inaction.update(now, self.last_key_time, self.drone_state.value)

        # ---- Signal loss / regain detection ----
        if comm_loss and not self.signal_was_lost:
            self.inaction.mark_takeover(now)
            player = play_takeover_tone()
            self.log_event(f"Takeover tone {'played (' + player + ')' if player else 'NOT played'} at "
                           f"{now - self.flight_start_time:.2f} s.")
            self.signal_was_lost      = True
            self.signal_lost_time     = now
            self.signal_lost_battery  = self.battery_pct
            self.signal_lost_position = self.current_pos.copy()
            self.pre_loss_intent      = self.current_intent
            self.pre_loss_wp_name     = self.current_wp_name
            self.pre_loss_battery     = self.battery_pct
            self.pre_loss_position    = self.current_pos.copy()
            self.signal_loss_count   += 1
            self.signal_loss_since_depart = True
            self.log_event(
                f"Agent takeover #{self.signal_loss_count}. "
                f"Battery: {self.battery_pct:.1f}%. Was heading: {self.pre_loss_wp_name}"
            )
            self._print_signal_banner(
                "AGENT TAKEOVER",
                f"Loss #{self.signal_loss_count} | Batt: {self.battery_pct:.1f}% | Was: {self.pre_loss_wp_name}"
            )

        elif not comm_loss and self.signal_was_lost:
            duration = now - self.signal_lost_time
            self.last_loss_duration     = duration
            self.last_loss_battery_cost = self.signal_lost_battery - self.battery_pct
            if self.signal_lost_position:
                dx = self.current_pos[0] - self.signal_lost_position[0]
                dy = self.current_pos[1] - self.signal_lost_position[1]
                self.last_loss_drift = math.sqrt(dx*dx + dy*dy)
            else:
                self.last_loss_drift = 0.0
            self.signal_was_lost         = False
            self.post_signal_loss_reentry = True
            self.log_event(
                f"Control returned to operator. Agent time: {duration:.1f}s. "
                f"Battery cost: {self.last_loss_battery_cost:.1f}%. Drift: {self.last_loss_drift:.1f}m"
            )
            self._print_signal_banner(
                "CONTROL RETURNED",
                f"Duration: {duration:.1f}s | Cost: {self.last_loss_battery_cost:.1f}% | Drift: {self.last_loss_drift:.1f}m"
            )
            # A6 handback: operator input returns control immediately. Previously
            # this set AUTO_INIT, which left the state non-MANUAL while the
            # operator flew with the gamepad (only a burst's first sample calls
            # on_key_press), so manual yaw was ignored and logs showed AUTO_INIT.
            # post_signal_loss_reentry stays True so the next takeover prompt
            # still includes this episode (EGLe-I mission memory).
            self.last_llm_time  = 0.0
            self.drone_state    = DroneState.MANUAL
            self.loitering      = False
            self.current_intent = None
            self.dwell_active   = False
            # Hold at the current position on handback. Without this, an input
            # that does not move the target (e.g. a gamepad button) left the
            # vehicle flying on to the agent's waypoint while showing MANUAL.
            self.target_pos     = list(self.current_pos)

        # ---- State machine ----
        if not comm_loss:
            if self.drone_state != DroneState.MANUAL and not self.post_signal_loss_reentry:
                self.drone_state    = DroneState.MANUAL
                self.loitering      = False
                self.current_intent = None
                self.dwell_active   = False
        else:
            if self.drone_state == DroneState.MANUAL:
                self.drone_state   = DroneState.AUTO_INIT
                self.last_llm_time = 0.0
                # No idle duration in these messages: the event log is shown on
                # the dashboard and would reveal tau (A3).
                self.log_event(
                    f"Switched to AUTONOMOUS (operator inactive). "
                    f"Battery: {self.battery_pct:.1f}%. EKF: {self.ekf_confidence:.2f}"
                )
                self._print_mode_change("AUTONOMOUS", "Operator inactive")

            if self.drone_state == DroneState.AUTO_INIT:
                held = self._hold_for_open_report(now)
                if not held:
                    self._start_plan_now()       # do not wait for a busy LLM
                if not held and not self.llm_running:
                    self.trigger_llm()

            elif self.drone_state == DroneState.AUTO_FLYING:
                if not self.loitering and self.check_waypoint_reached():
                    # =====================================================
                    #  FIX 1: Mark sector as VISITED when drone ARRIVES
                    #  This is the correct place — not when decision is made.
                    #  If drone is interrupted on the way, sector stays unvisited.
                    # =====================================================
                    arrived_sector = next(
                        (s for s in MAP['sectors'] if s['name'] == self.current_wp_name), None
                    )
                    if arrived_sector and arrived_sector['id'] not in self.visited_sectors:
                        self.visited_sectors.add(arrived_sector['id'])
                        visited_count = len(self.visited_sectors)
                        self.log_event(
                            f"Arrived and marked {self.current_wp_name} as visited. "
                            f"({visited_count}/{len(MAP['sectors'])} sectors done)"
                        )
                        self.get_logger().info(
                            f"[MISSION] ✅ {self.current_wp_name} visited "
                            f"({visited_count}/{len(MAP['sectors'])}) | "
                            f"Remaining: {[s['name'] for s in MAP['sectors'] if s['id'] not in self.visited_sectors]}"
                        )
                    # =====================================================

                    # Ben 24 Oct: once the agent has reached a call it is served; after any
                    # operator takeover the agent's next plan goes to the NEXT call, not back here
                    if (self.planner is not None and not self.planner.cfg.get("hold_for_report", False)
                            and self.current_wp_name in CALL_TEXT):
                        self.held_out.add(self.current_wp_name)
                    self.drone_state  = DroneState.AUTO_DWELLING
                    self.dwell_start  = now
                    self.dwell_active = True
                    self.dwell_logged = False
                    time_to_arrive    = now - self.waypoint_depart_time
                    self.log_event(
                        f"Arrived at {self.current_wp_name}. "
                        f"Battery: {self.battery_pct:.1f}%. Time: {time_to_arrive:.0f}s."
                    )
                    self._print_arrived_banner(self.current_wp_name)

                    if self.current_record_id:
                        self.dataset.update_outcome(
                            rid                 = self.current_record_id,
                            waypoint_reached    = True,
                            battery_at_arrival  = self.battery_pct,
                            ekf_at_arrival      = self.ekf_confidence,
                            time_to_arrive      = time_to_arrive,
                            another_signal_loss = self.signal_loss_since_depart,
                            dwell_completed     = False,
                        )

                elif (not AI_ONLY and not self.llm_running            # Ben 18 Nov: AI-only decides on events only
                      and (now - self.last_llm_time) > INTENT_REQUERY_INTERVAL):  # (arrival, new call, takeover), no 30 s flip-flop
                    self.log_event(f"LLM re-query (30s). Still heading to {self.current_wp_name}.")
                    if self.current_record_id:
                        self.dataset.update_outcome(
                            rid                 = self.current_record_id,
                            waypoint_reached    = False,
                            battery_at_arrival  = self.battery_pct,
                            ekf_at_arrival      = self.ekf_confidence,
                            time_to_arrive      = now - self.waypoint_depart_time,
                            another_signal_loss = self.signal_loss_since_depart,
                            dwell_completed     = False,
                        )
                    self.trigger_llm()

            elif self.drone_state == DroneState.AUTO_DWELLING:
                elapsed_dwell = now - self.dwell_start
                remaining     = self._dwell_remaining(elapsed_dwell)
                self.dwell_remaining = max(0.0, remaining)

                if int(elapsed_dwell) % 5 == 0 and not self.dwell_logged:
                    self.dwell_logged = True
                    self.get_logger().info(f"[DWELL] ⏳ {self.current_wp_name} | {remaining:.0f}s remaining")
                elif int(elapsed_dwell) % 5 != 0:
                    self.dwell_logged = False

                if (remaining <= 0 and self.planner is not None and self.current_wp_name == "BASE" and not AI_ONLY
                        and self.battery_pct <= self.batt.warn_pct and CALL_SET_ID != TRAINING_SET):
                    if not getattr(self, "_base_hold_logged", False):
                        self._base_hold_logged = True
                        self.log_event(f"Agent holding over home base at {self.battery_pct:.0f}% battery "
                                       f"(no landing; operator can take control).")
                    self.dwell_start = now                  # keep hovering over the pad
                    remaining = 1.0
                if remaining <= 0:
                    self.log_event(f"Dwell complete at {self.current_wp_name}. Battery: {self.battery_pct:.1f}%")
                    if self.current_record_id:
                        self.dataset.update_outcome(
                            rid                 = self.current_record_id,
                            waypoint_reached    = True,
                            battery_at_arrival  = self.battery_pct,
                            ekf_at_arrival      = self.ekf_confidence,
                            time_to_arrive      = now - self.waypoint_depart_time,
                            another_signal_loss = self.signal_loss_since_depart,
                            dwell_completed     = True,
                        )
                    self.drone_state   = DroneState.AUTO_INIT
                    self.dwell_active  = False
                    self.last_llm_time = 0.0
                    self.trigger_llm()

            self.update_loiter()

        # ---- Send trajectory setpoint ----
        sp           = TrajectorySetpoint()
        sp.timestamp = timestamp
        pos, vel     = self._setpoint_pos_vel()
        sp.position  = pos
        sp.velocity  = vel
        sp.yaw       = self._yaw_sp()
        self.last_sp_yaw = sp.yaw
        self.traj_pub.publish(sp)

        # ---- Arm sequence ----
        # Ben 18 Nov: ~9 s from start to control was too long. Offboard once setpoints have
        # streamed for 1 s and the position is known (was a fixed 5 s), ARM 0.5 s later (was 6 s).
        if getattr(self, "_offb_at", None) is None and self.counter >= 20 and self.pos_initialized:
            self._offb_at = self.counter
            self.send_cmd(176, 1.0, 6.0)   # enable offboard
            self.log_event("Offboard mode command sent.")
        if getattr(self, "_arm_at", None) is None and getattr(self, "_offb_at", None) is not None \
                and self.counter >= self._offb_at + 10:
            self._arm_at = self.counter
            self.send_cmd(400, 1.0)         # ARM
            self.log_event("ARM command sent.")

        # ---- Dashboard ----
        if self.counter % 10 == 0:
            self._write_dashboard_state()

        # ---- Status print ----
        if self.counter % 50 == 0:
            ds        = self.dataset.get_stats()
            intent_s  = self.current_intent.name if self.current_intent else "NONE"
            visited_n = [s['name'] for s in MAP['sectors'] if s['id'] in self.visited_sectors]
            remain_n  = [s['name'] for s in MAP['sectors'] if s['id'] not in self.visited_sectors]
            ovr_tag   = ""
            if self.ekf_override:     ovr_tag += " [EKF_OVR]"
            if self.battery_override: ovr_tag += " [BATT_OVR]"
            self.get_logger().info(
                f"[STATUS] {self.drone_state.value}{ovr_tag} | "
                f"Intent={intent_s} conf={self.last_llm_confidence}% | "
                f"WP={self.current_wp_name} | "
                f"Batt={self.battery_pct:.1f}% | EKF={self.ekf_confidence:.2f} | "
                f"Visited={visited_n} Remaining={remain_n} | "
                f"Dataset={ds['total_decisions']}"
            )

        self.counter += 1

    # =========================================================
    #  COMMAND SENDER
    # =========================================================

    def send_cmd(self, command, p1=0.0, p2=0.0):
        msg               = VehicleCommand()
        msg.timestamp     = int(self.get_clock().now().nanoseconds / 1000)
        msg.command       = command
        msg.param1        = float(p1)
        msg.param2        = float(p2)
        msg.target_system = 1; msg.target_component = 1
        msg.source_system = 1; msg.source_component = 1
        msg.from_external = True
        self.cmd_pub.publish(msg)


# ============================================================
#  ENTRY POINT
# ============================================================
def wait_for_start():
    """The pilot script is started before START so everything is loaded. It
    waits here until start_gate.py (Start on the controller) creates
    START_SIGNAL_FILE. No keyboard start (Ben, 23 Oct). Researcher fallback
    without the launcher: touch the file from a terminal."""
    print(f"[SYS] Loaded. Waiting for START on the controller "
          f"(manual runs: touch {START_SIGNAL_FILE})", flush=True)
    while not os.path.exists(START_SIGNAL_FILE):
        time.sleep(0.1)
    print("[SYS] START", flush=True)


def main():
    rclpy.init()
    try:
        wait_for_start()
    except KeyboardInterrupt:
        os._exit(0)          # stopped before START: nothing to close
    node = UAVAutonomousNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("[SYS] Shutting down...")
        ds = node.dataset.get_stats()
        node.get_logger().info(
            f"[DATASET] Session done. Decisions={ds['total_decisions']} "
            f"Fallbacks={ds['fallback_count']} File={ds['filepath']}"
        )
    finally:
        node.inaction.close(time.time(), node.drone_state.value, "shutdown")
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception as e:
            print(f"[SYS] shutdown: {e}")
        # Every log is written with open/append/close, so nothing is pending here.
        # Exit without running C++ destructors: background threads (gamepad,
        # keyboard listener, QGC battery sync) are still alive and tearing the
        # ROS context down under them aborted the process (SIGABRT, 23 Oct).
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(0)


if __name__ == '__main__':
    main()


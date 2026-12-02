"""
Deterministic battery model (requirements D2, D3, D6).

Power: Zeng, Xu & Zhang (2019) Eq. 6 rotary-wing model, applied per rotor
(four rotors, W/4 each) plus a fuselage parasite term, calibrated to the
DJI Matrice 30T (decisions log 3.3-3.4). With the parameters in
battery.json the curve gives hover 434 W, minimum 384 W at 8.1 m/s,
505 W at 15 m/s, 1024 W at 23 m/s, maximum-range speed 14.4 m/s.
    https://arxiv.org/abs/1804.02238
Extensions (decisions log 4.4-4.5): airspeed = ground velocity - wind;
climb power m*g*v_climb added when climbing (no regeneration on descent).
Wind (Ben 24 Nov): flying into the wind raises the airspeed and so the power, flying with
it lowers it (the airspeed term above). Holding position in wind costs MORE than a calm
hover: below hold_ms ground speed the airspeed benefit of the rotor model (translational
lift) is not credited, and a station-keeping term gust_coeff * hover power * (wind /
gust_ref_ms)^2 is added (gust and attitude corrections; an assumption, not from Zeng). The
hold terms fade out between hold_ms and 2 x hold_ms ground speed; in transit only the
airspeed effect applies.
Below the reserve threshold the per-distance drain is scaled by the same wind factor.

Drain: time-stepped as in Traub (2016): current = P / V, charge += i*dt.
    https://www.mdpi.com/2313-0105/2/2/17
Voltage model: "constant" only (V = nominal), so displayed % equals remaining
energy and drain follows the power profile. A discharge curve (Tremblay &
Dessaint 2009, decisions log 4.6) plugs into Battery.voltage() once sourced
datasheet points are chosen; with it, current rises as voltage sags and the
late-flight acceleration of the % appears.

Identical inputs give identical outputs: no randomness, fixed step.
"""
import json
import math
import os

DEFAULT_PATH = os.path.expanduser("~/UAV-Triage/battery.json")
G = 9.81


def load_config(path=None):
    if path is None and "UAV_BATTERY" not in os.environ:
        import study_config                         # Ben 18 Nov: central study.json, section "battery"
        d = study_config.load().get("battery")
        if isinstance(d, dict):
            return d, study_config.PATH + "#battery"
    path = path or os.environ.get("UAV_BATTERY", DEFAULT_PATH)
    with open(path) as f:
        return json.load(f), path


class PowerModel:
    def __init__(self, v):
        self.rho = v["air_density"]
        self.R = v["rotor_radius_m"]
        self.n = v["rotors"]
        self.m = v["mass_kg"]
        self.k = v["induced_correction_k"]
        self.delta = v["profile_drag_coeff"]
        self.Ut = v["tip_speed_ms"]
        self.s = v["rotor_solidity"]
        self.Sfp = v["flat_plate_area_m2"]
        A = math.pi * self.R ** 2
        w = self.m * G / self.n
        self.P0 = self.delta / 8 * self.rho * self.s * A * self.Ut ** 3
        self.Pi = (1 + self.k) * w ** 1.5 / math.sqrt(2 * self.rho * A)
        self.v0 = math.sqrt(w / (2 * self.rho * A))
        self.gust_coeff = float(v.get("gust_coeff", 0.25))      # +25 % of hover power at gust_ref_ms wind
        self.gust_ref = float(v.get("gust_ref_ms", 10.0))
        self.hold_ms = float(v.get("hold_ms", 2.0))
        self.hover_w = self.level(0.0)

    def level(self, V):
        """Zeng Eq. 6 level-flight power (W) at airspeed V (m/s), all rotors + fuselage."""
        rotor = (self.P0 * (1 + 3 * V ** 2 / self.Ut ** 2)
                 + self.Pi * math.sqrt(math.sqrt(1 + V ** 4 / (4 * self.v0 ** 4))
                                       - V ** 2 / (2 * self.v0 ** 2)))
        return self.n * rotor + 0.5 * self.rho * self.Sfp * V ** 3

    def total(self, vel_ned, wind_ned=(0.0, 0.0)):
        vx = vel_ned[0] - wind_ned[0]
        vy = vel_ned[1] - wind_ned[1]
        V = math.hypot(vx, vy)
        climb = max(0.0, -vel_ned[2])          # NED: negative z velocity = climbing
        wind = math.hypot(wind_ned[0], wind_ned[1])
        p = self.level(V)
        g = math.hypot(vel_ned[0], vel_ned[1])
        if wind > 0.0 and g < 2.0 * self.hold_ms:
            # holding (or creeping) in wind: no translational-lift saving, plus station keeping;
            # full below hold_ms, fading out by 2 x hold_ms so there is no jump
            f = 1.0 if g <= self.hold_ms else (2.0 * self.hold_ms - g) / self.hold_ms
            p = max(p, f * self.hover_w + (1.0 - f) * p)
            p += f * self.gust_coeff * self.hover_w * (wind / self.gust_ref) ** 2
        return p + self.m * G * climb, V

    def wind_factor(self, vel_ned, wind_ned):
        """Power in this wind / power at the same ground velocity in calm air (reserve drain)."""
        calm = self.total(vel_ned, (0.0, 0.0))[0]
        return max(0.5, min(3.0, self.total(vel_ned, wind_ned)[0] / max(calm, 1e-6)))


def drain_scale(cfg):
    """battery.json battery.drain_scale: multiplier on the drain rate (default 1.0)."""
    try:
        return max(0.05, float(cfg["battery"].get("drain_scale", 1.0)))
    except Exception:
        return 1.0


class Battery:
    def __init__(self, cfg):
        b = cfg["battery"]
        # Ben 18 Nov: drain_scale (battery.json) scales how fast the battery empties:
        # 1.0 = model rate, 0.75 = 25 % slower (energy budget / 0.75). Same for the reserve rate.
        self.energy_wh = b["usable_energy_wh"] / drain_scale(cfg)
        self.v_nom = b["nominal_voltage_v"]
        self.q_ah = self.energy_wh / self.v_nom
        self.model = b.get("voltage_model", "constant")
        self.drawn_ah = 0.0
        self.drawn_wh = 0.0
        if self.model != "constant":
            raise ValueError("battery.json: only voltage_model 'constant' is implemented; a "
                             "discharge-curve model needs sourced datasheet points first")

    def voltage(self, current):
        return self.v_nom

    def step(self, power_w, dt):
        v = self.voltage(power_w / self.v_nom)
        current = power_w / max(v, 1e-3)
        self.drawn_ah += current * dt / 3600.0
        self.drawn_wh += power_w * dt / 3600.0
        return v, current

    def drain_pct(self, pct):
        """Remove a percentage of capacity directly (reserve mode)."""
        self.drawn_ah += self.q_ah * pct / 100.0
        self.drawn_wh += self.energy_wh * pct / 100.0

    @property
    def pct(self):
        return max(0.0, 100.0 * (1.0 - self.drawn_ah / self.q_ah))


class BatterySystem:
    """Power model + battery + gate logic. Call step() at a fixed dt."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.power = PowerModel(cfg["vehicle"])
        self.battery = Battery(cfg)
        g = cfg["gate"]
        self.warn_pct = g["warn_pct"]
        self.return_pct = g.get("return_pct")              # critical: forced return home (Ben, 24 Oct: 10 %)
        self.emergency_pct = g.get("emergency_pct")        # emergency: land in place (Ben, 24 Oct: 5 %)
        self.emergency_reached = False
        self.floor_pct = None                              # set during a forced return: never below this
        # Reserve (Ben, 23 Oct): below reserve_pct the battery drains by distance,
        # reserve_pct_per_100m per 100 m flown; below reserve_slow_ms (hover, slow
        # flight) it keeps draining at the power-model rate. 0 % -> 'depleted'.
        self.reserve_pct = g.get("reserve_pct")
        self.reserve_per_100m = float(g.get("reserve_pct_per_100m", 1.0)) * drain_scale(cfg)
        self.reserve_slow_ms = float(g.get("reserve_slow_ms", 2.0))
        self.in_reserve = False
        self.depleted = False
        self.wind = tuple(cfg.get("wind_ned_ms", [0.0, 0.0]))
        self.aux_w = 0.0          # Ben 24 Nov: payload power drawn while flying (spotlight), set by the pilot
        self.warned = False
        self.gate_reached = False
        self.last = {"power_w": 0.0, "airspeed_ms": 0.0, "voltage_v": self.battery.v_nom, "current_a": 0.0}

    def step(self, vel_ned, dt, flying=True):
        """Advance one step. Returns events: list of 'warn' / 'gate'."""
        if flying:
            p, V = self.power.total(vel_ned, self.wind)
            p += float(self.aux_w or 0.0)
        else:
            p, V = 0.0, 0.0
        ground = math.hypot(vel_ned[0], vel_ned[1]) if flying else 0.0
        if self.in_reserve and flying and ground >= self.reserve_slow_ms:
            v = self.battery.voltage(p / self.battery.v_nom)
            i = p / max(v, 1e-3)
            self.battery.drain_pct(self.reserve_per_100m * ground * dt / 100.0
                                   * self.power.wind_factor(vel_ned, self.wind))
            if self.aux_w:                                   # payload draw on top of the distance rule
                self.battery.step(float(self.aux_w), dt)
        else:
            v, i = self.battery.step(p, dt)
        self.last = {"power_w": p, "airspeed_ms": V, "voltage_v": v, "current_a": i,
                     "reserve": self.in_reserve}
        if self.floor_pct is not None and self.battery.pct < self.floor_pct:
            b = self.battery                                # forced return home: keep the floor
            b.drawn_ah = b.q_ah * (1.0 - self.floor_pct / 100.0)
            b.drawn_wh = b.energy_wh * (1.0 - self.floor_pct / 100.0)
        events = []
        pct = self.battery.pct
        if not self.warned and pct <= self.warn_pct:
            self.warned = True
            events.append("warn")
        if self.reserve_pct is not None and not self.in_reserve and pct <= self.reserve_pct:
            self.in_reserve = True
            events.append("reserve")
        if self.return_pct is not None and not self.gate_reached and pct <= self.return_pct:
            self.gate_reached = True
            events.append("gate")
        if self.emergency_pct is not None and not self.emergency_reached and pct <= self.emergency_pct:
            self.emergency_reached = True
            events.append("emergency")
        if not self.depleted and pct <= 0.0:
            self.depleted = True
            events.append("depleted")
        return events

    @property
    def pct(self):
        return self.battery.pct

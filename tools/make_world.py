#!/usr/bin/env python3
"""
Generate the Gazebo world for one call set (E3 / C5 / C2).

    python3 tools/make_world.py BASELINE      # -> worlds/egle_BASELINE.sdf

World frame: Gazebo ENU, origin = PX4 home (PX4 sets the world origin to
PX4_HOME_LAT/LON), so a call at (north, east) is placed at x = east, y = north.
Contents: large ground plane, overcast lighting (no flashing effects), the
EGLe drone (x500 + 45-degree camera) at home, and per-call scene props built
from the outcome code (scenario_code) via TEMPLATES below.
Props use Gazebo Fuel models (OpenRobotics Hatchback, Rescue Randy); the first
launch downloads them (cached in ~/.gz/fuel afterwards).
"""
import json
import math
import os
import sys
import time

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
sys.path.insert(0, os.path.join(REPO, "ros_ws/src/uav_control/uav_control"))
import call_sets  # noqa: E402

FUEL = "https://fuel.gazebosim.org/1.0/OpenRobotics/models"
CAR = f"{FUEL}/Hatchback"
PERSON = f"{FUEL}/Rescue Randy"
PERSON_SIT = f"{FUEL}/Rescue Randy Sitting"


def include(uri, name, x, y, z=0.0, yaw=0.0):
    return (f'    <include><uri>{uri}</uri><name>{name}</name>'
            f'<pose>{x:.2f} {y:.2f} {z:.2f} 0 0 {yaw:.3f}</pose><static>true</static></include>\n')


SCENE_BOXES = []          # collidable boxes added by call scenes (for the Condition monitor)


def box(name, x, y, z, sx, sy, sz, rgba, yaw=0.0, collide=True):
    if collide:
        SCENE_BOXES.append({"name": name, "x": round(x, 2), "y": round(y, 2), "z": round(z, 2),
                            "sx": sx, "sy": sy, "sz": sz, "yaw": round(yaw, 3)})
    col = (f'<collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
           if collide else "")
    return (f'    <model name="{name}"><static>true</static><pose>{x:.2f} {y:.2f} {z:.2f} 0 0 {yaw:.3f}</pose>'
            f'<link name="l">{col}<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
            f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual></link></model>\n')


# Flood water (decisions 7.8): category -> depth of water above its base.
# Knee (~0.5 m) is the shallow/deep line; depths sit clearly either side.
# Depth is read from what is naturally at the scene: people's legs, car wheels.
WATER_DEPTH_M = {"standing_shallow": 0.15, "standing_deep": 1.00, "flowing": 0.15}   # default level per category
# Four depth levels (Ben, 23 Oct 13:41), measured on an adult standing in it:
# none / ankle (foam ring at the ankles) / waist / neck. A call may set
# truth["depth"] to one of these; otherwise the category default above applies
# (shallow -> ankle, deep -> waist, flowing -> ankle).
WATER_LEVEL_M = {"none": 0.0, "ankle": 0.15, "waist": 1.00, "neck": 1.45}


def depth_for(t):
    lv = t.get("depth")
    if lv is not None:
        if lv not in WATER_LEVEL_M:
            raise ValueError(f"unknown depth level {lv!r} (use {', '.join(WATER_LEVEL_M)})")
        return WATER_LEVEL_M[lv]
    cat = t.get("water")
    return WATER_DEPTH_M.get(cat, 0.0) if cat and cat != "none" else 0.0
WATER_TEX = os.path.join(REPO, "models", "flood_water", "textures")   # tools/make_water_textures.py
WATER_TRANSPARENCY = 0.3      # 70 % opaque (Ben, 23 Oct)
FLOOD_BASE_M = 0.10           # world-wide flood sheet depth; scenes raise the level locally
FLOOD_SIZE_M = 4000.0         # = ground plane
FLOOD_RGBA = "0.42 0.33 0.20 1"   # Ben 7 Nov: muddy brown, stands out from grey roads/green ground (was 0.40 0.44 0.45)
FOAM_RGBA = "0.97 0.96 0.92 1"   # Ben 7 Nov: brighter so flowing water / waterline reads at 10 m
FOAM_R = 0.45                 # foam collar radius around a person at the waterline (m)
WAKE_LEN = 3.0                # flowing: wake trail downstream of each person (m); Ben 7 Nov: was 1.6


def water(name, x, y, sx, sy, category, base=0.0, flow_yaw=0.0, depth=None):
    """Flood-water slab from the ground to base + depth(category).
    base = height of the surface the water lies on (e.g. a bridge deck).
    flowing: static streak/foam texture, streaks along flow_yaw (rad, ENU,
    0 = east). No animation, so nothing flickers."""
    if not category or category == "none":
        return ""
    if category not in WATER_DEPTH_M:
        raise ValueError(f"{name}: unknown water category {category!r}")
    top = base + (WATER_DEPTH_M[category] if depth is None else depth)
    if top <= base:
        return ""
    tex = os.path.join(WATER_TEX, "flowing.png" if category == "flowing" else "standing.png")
    extra = debris(name, x, y, sx, sy, top, flow_yaw) if category == "flowing" else ""
    return extra + (f'    <model name="{name}"><static>true</static><pose>{x:.2f} {y:.2f} {top / 2:.3f} 0 0 {flow_yaw:.3f}</pose>'
            f'<link name="l"><visual name="v"><cast_shadows>false</cast_shadows>'
            f'<transparency>{WATER_TRANSPARENCY}</transparency>'
            f'<geometry><box><size>{sx} {sy} {top:.3f}</size></box></geometry>'
            f'<material><diffuse>1 1 1 1</diffuse><specular>0.35 0.35 0.35 1</specular>'
            f'<pbr><metal><albedo_map>{tex}</albedo_map><roughness>0.2</roughness><metalness>0</metalness></metal></pbr>'
            f'</material></visual></link></model>\n')


# Flowing water looks in motion (Ben, 23 Oct 14:16): foam patches and debris
# drift downstream at FLOW_SPEED_MS and wrap at the end of the patch.
# tools/flow_animator.py moves them (gz set_pose_vector) using the manifest
# worlds/egle_<SET>_flow.json written below. Slow, steady, no brightness
# change, so nothing flashes (E7).
FLOW_SPEED_MS = 1.5
FLOW_ITEMS = []            # filled while building the world; written as the manifest


def debris(name, x, y, sx, sy, top, flow_yaw):
    rnd = __import__("random").Random(name)          # deterministic per scene
    n = max(6, int(sx * sy / 120))
    c, s_ = math.cos(flow_yaw), math.sin(flow_yaw)
    out, items = "", []
    for k in range(n):
        u = rnd.uniform(-sx / 2, sx / 2)              # along the flow
        v = rnd.uniform(-sy / 2 + 1, sy / 2 - 1)      # across
        dname = f"{name}_deb{k}"
        if k % 3 == 2:                                # branch / log
            geo = f'<cylinder><radius>0.12</radius><length>{rnd.uniform(1.2, 2.4):.2f}</length></cylinder>'
            rgba, rpy = "0.32 0.24 0.16 1", f"0 1.5708 {rnd.uniform(-0.6, 0.6):.2f}"
        else:                                         # foam patch
            r = rnd.uniform(0.35, 0.8)
            geo = f'<cylinder><radius>{r:.2f}</radius><length>0.03</length></cylinder>'
            rgba, rpy = FOAM_RGBA, "0 0 0"
        px, py = x + c * u - s_ * v, y + s_ * u + c * v
        out += (f'    <model name="{dname}"><static>false</static><pose>{px:.2f} {py:.2f} {top + 0.02:.3f} {rpy}</pose>'
                f'<link name="l"><gravity>false</gravity><kinematic>true</kinematic>'
                f'<visual name="v"><cast_shadows>false</cast_shadows><geometry>{geo}</geometry>'
                f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual></link></model>\n')
        items.append({"name": dname, "u": round(u, 3), "v": round(v, 3), "rpy": [float(a) for a in rpy.split()]})
    FLOW_ITEMS.append({"water": name, "x": x, "y": y, "length": sx, "width": sy, "z": round(top + 0.02, 3),
                       "flow_yaw": flow_yaw, "speed_ms": FLOW_SPEED_MS, "items": items})
    return out


def flood_sheet():
    """World-wide shallow flood (Ben, 23 Oct): everything low is under water;
    each call scene sets its own level on top (shallow / deep / flowing)."""
    return (f'    <model name="flood_sheet"><static>true</static><pose>0 0 {FLOOD_BASE_M / 2:.3f} 0 0 0</pose>'
            f'<link name="l"><visual name="v"><cast_shadows>false</cast_shadows>'
            f'<transparency>{WATER_TRANSPARENCY}</transparency>'
            f'<geometry><box><size>{FLOOD_SIZE_M} {FLOOD_SIZE_M} {FLOOD_BASE_M}</size></box></geometry>'
            f'<material><ambient>{FLOOD_RGBA}</ambient><diffuse>{FLOOD_RGBA}</diffuse>'
            f'<specular>0.35 0.35 0.35 1</specular></material></visual></link></model>\n')


def water_top(category, base=0.0, depth=None):
    if not category or category == "none":
        return None
    d = WATER_DEPTH_M[category] if depth is None else depth
    return base + d if d > 0 else None


def foam(name, x, y, top, flowing=False, flow_yaw=0.0):
    """Light foam collar at the waterline around a person (and a wake trail
    downstream when flowing): shows at a glance that they stand in water and
    where the water reaches on their legs."""
    out = (f'    <model name="{name}"><static>true</static><pose>{x:.2f} {y:.2f} {top + 0.01:.3f} 0 0 0</pose>'
           f'<link name="l"><visual name="v"><cast_shadows>false</cast_shadows>'
           f'<geometry><cylinder><radius>{FOAM_R}</radius><length>0.02</length></cylinder></geometry>'
           f'<material><ambient>{FOAM_RGBA}</ambient><diffuse>{FOAM_RGBA}</diffuse></material></visual></link></model>\n')
    if flowing:
        wx = x + math.cos(flow_yaw) * (FOAM_R + WAKE_LEN / 2)
        wy = y + math.sin(flow_yaw) * (FOAM_R + WAKE_LEN / 2)
        out += box(f"{name}_wake", wx, wy, top + 0.01, WAKE_LEN, 0.35, 0.02, FOAM_RGBA, yaw=flow_yaw, collide=False)
    return out


def people(prefix, x, y, n, z=0.0, spacing=1.2, sitting=0, water=None, flow_yaw=0.0):
    """water = (category, base): people standing in it get a foam collar."""
    out = ""
    top = water_top(*water) if water else None
    for i in range(n):
        uri = PERSON_SIT if i < sitting else PERSON
        px = x + (i - (n - 1) / 2) * spacing
        out += include(uri, f"{prefix}_p{i}", px, y, z, yaw=1.57)
        if top is not None and top > z:
            out += foam(f"{prefix}_p{i}_foam", px, y, top, water[0] == "flowing", flow_yaw)
    return out


def building(prefix, x, y):
    # 20 x 14 x 8 m block; entrance faces -y (south) at (x, y - 7)
    return box(f"{prefix}_bldg", x, y + 7, 4, 20, 14, 8, "0.55 0.52 0.48 1")


# outcome code -> scene builder(prefix, x, y, truth)
def t_S2a(p, x, y, t):   # N people at the entrance, standing in the water
    return (building(p, x, y) + water(f"{p}_w", x, y - 8, 34, 16, t["water"], depth=depth_for(t))
            + group(p, x, y - 1.5, t))

def t_S2c(p, x, y, t):   # N people nearby, outside the building, standing in the water
    return (building(p, x, y) + water(f"{p}_w", x + 4, y - 8, 40, 16, t["water"], depth=depth_for(t))
            + group(p, x + 14, y - 6, t))

TEMPLATES = {"S2a": t_S2a, "S2c": t_S2c}
# Scene footprint (xmin, xmax, ymin, ymax) relative to the anchor, used to keep
# the whole scene clear of real (OSM) buildings. Placeholder buildings excluded.
EXTENT = {"S2a": (-17, 17, -16, 0), "S2c": (-16, 24, -16, 0),
          "S4b": (-30, 30, -18, 18), "S5b": (-20, 20, -12, 12)}
PLACE_MAX_M = 120.0


# ---------------------------------------------------------------------------
# Outcome templates for the study sets (C5; claude/call-scenario-assignments.md).
# Condition -> pose: mobile = standing, immobile but responsive = sitting,
# unresponsive = lying flat, in the water = chest/neck-deep (foam at the neck).
# Cars are one simple model with glass cabins so occupants are visible and all
# cars in a lot look identical (S5a: find the occupied one).
# ---------------------------------------------------------------------------
CAR_COLOURS = ["0.85 0.12 0.10 1", "0.95 0.80 0.10 1", "0.10 0.35 0.85 1", "0.95 0.95 0.95 1",
               "0.95 0.50 0.05 1", "0.10 0.65 0.30 1"]   # Ben 7 Nov: saturated, visible against water
GLASS_RGBA = "0.55 0.62 0.68 1"
GLASS_TRANSPARENCY = 0.6


def include_rpy(uri, name, x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
    return (f'    <include><uri>{uri}</uri><name>{name}</name>'
            f'<pose>{x:.2f} {y:.2f} {z:.2f} {roll:.4f} {pitch:.4f} {yaw:.3f}</pose><static>true</static></include>\n')


POLE_RGBA = "0.55 0.56 0.58 1"


def pole(name, x, y, h=2.6):
    """Something to hold in a current: a sign/utility pole."""
    return (f'    <model name="{name}"><static>true</static><pose>{x:.2f} {y:.2f} {h / 2:.2f} 0 0 0</pose>'
            f'<link name="l"><collision name="c"><geometry><cylinder><radius>0.07</radius><length>{h}</length></cylinder></geometry></collision>'
            f'<visual name="v"><geometry><cylinder><radius>0.07</radius><length>{h}</length></cylinder></geometry>'
            f'<material><ambient>{POLE_RGBA}</ambient><diffuse>{POLE_RGBA}</diffuse></material></visual></link></model>\n')


# ---- People: one body model for everyone, condition shown by pose and aids ----
# Animated Gazebo actors (Fuel "Mingfei/actor", the model used in Gazebo's own
# actor examples). Every person uses the same body, so clothing never reveals the
# condition. USE_ACTORS = False falls back to static Rescue Randy models.
#   mobile               -> standing, gesturing (talk_b, animated)
#   immobile, responsive -> standing still with a walker (dry, roof, ankle-deep) or a
#                           cane (waist-deep and deeper); seated only inside a car
#   unresponsive         -> lying flat, motionless
USE_ACTORS = True
ACTOR = "https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes"
ACTOR_CLIP = {"standing": "talk_b", "still": "stand", "sitting": "sitting", "lying": "stand"}
ACTOR_ROOT_Z = {"standing": 1.0, "still": 1.0, "sitting": 0.55, "lying": 0.18}   # actor root (hips) above its feet/seat
ACTOR_YAW = 0.0            # added to every yaw if the mesh's forward axis differs (tune in Gazebo)
AID_RGBA = "0.98 0.55 0.05 1"   # Ben 7 Nov: high-visibility orange walker/cane marks immobile people
WALKER_MAX_DEPTH = 0.3     # walker in ankle-deep water; cane when deeper (a walker would be underwater)


FAST_CLIPS = os.path.join(REPO, "models", "egle_people", "meshes")   # tools/make_actor_clips.py


def clip_file(clip):
    fast = os.path.join(FAST_CLIPS, f"{clip}_fast.dae")
    return fast if os.path.exists(fast) else f"{ACTOR}/{clip}.dae"


def actor(name, clip, x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
    f = clip_file(clip)
    pose = f"{x:.2f} {y:.2f} {z:.2f} {roll:.4f} {pitch:.4f} {yaw + ACTOR_YAW:.3f}"
    # Two identical waypoints: the actor stays in place; interpolate_x false plays
    # the clip on time, so it loops in place.
    return (f'    <actor name="{name}"><skin><filename>{f}</filename><scale>1.0</scale></skin>'
            f'<animation name="a"><filename>{f}</filename><interpolate_x>false</interpolate_x></animation>'
            f'<script><loop>true</loop><auto_start>true</auto_start><trajectory id="0" type="a">'
            f'<waypoint><time>0</time><pose>{pose}</pose></waypoint>'
            f'<waypoint><time>3600</time><pose>{pose}</pose></waypoint></trajectory></script></actor>\n')


def body(name, x, y, z, kind, yaw):
    """kind: standing | still | sitting | lying"""
    if not USE_ACTORS:
        if kind == "sitting":
            return include(PERSON_SIT, name, x, y, z, yaw)
        if kind == "lying":
            return include_rpy(PERSON, name, x, y, z + 0.15, pitch=-1.5708, yaw=yaw)
        return include(PERSON, name, x, y, z, yaw)
    if kind == "lying":
        return actor(name, ACTOR_CLIP[kind], x, y, z + ACTOR_ROOT_Z[kind], pitch=-1.5708, yaw=yaw)
    return actor(name, ACTOR_CLIP[kind], x, y, z + ACTOR_ROOT_Z[kind], yaw=yaw)


def walker(name, x, y, z, yaw):
    """Walking frame in front of the person (chunky enough to read from the drone camera)."""
    c, s_ = math.cos(yaw), math.sin(yaw)
    def at(dx, dy):
        return x + c * dx - s_ * dy, y + s_ * dx + c * dy
    out = ""
    for k, (dx, dy) in enumerate(((0.35, 0.28), (0.35, -0.28), (0.75, 0.28), (0.75, -0.28))):
        lx, ly = at(dx, dy)
        out += box(f"{name}_leg{k}", lx, ly, z + 0.42, 0.06, 0.06, 0.84, AID_RGBA, collide=False)
    for k, dy in enumerate((0.28, -0.28)):
        rx, ry = at(0.55, dy)
        out += box(f"{name}_rail{k}", rx, ry, z + 0.84, 0.46, 0.06, 0.06, AID_RGBA, yaw=yaw, collide=False)
    fx, fy = at(0.75, 0.0)
    out += box(f"{name}_front", fx, fy, z + 0.6, 0.06, 0.62, 0.06, AID_RGBA, yaw=yaw, collide=False)
    return out


def cane(name, x, y, z, yaw):
    c, s_ = math.cos(yaw), math.sin(yaw)
    cx, cy = x + c * 0.25 - s_ * 0.35, y + s_ * 0.25 + c * 0.35
    return (box(f"{name}_shaft", cx, cy, z + 0.45, 0.06, 0.06, 0.9, AID_RGBA, collide=False)
            + box(f"{name}_crook", cx + c * 0.08, cy + s_ * 0.08, z + 0.9, 0.2, 0.06, 0.06, AID_RGBA, yaw=yaw, collide=False))


def clinger(name, x, y, z, yaw):
    """Holding on in a current (Ben, 23 Oct: 'hold onto the railing for dear life').
    The animated model has no holding clip; the T-pose model spreads both arms
    along the railing/log. Used only for people in flowing water, which is P1 by
    the rule anyway, so the body type reveals nothing the water does not."""
    return include(PERSON, name, x, y, z, yaw)


def person(name, x, y, z=0.0, pose="standing", yaw=1.57, top=None, flowing=False, hold=True):
    """One person. pose: standing (mobile) | impaired (immobile but responsive) |
    lying (unresponsive) | sitting (forced, e.g. car occupant).
    Foam ring at the waterline for anyone upright in water. Flowing water: holds a
    pole unless the scene gives them something (railing, log): hold=False."""
    in_water = top is not None and top > z
    if pose == "impaired":
        # Ben 23 Oct 15:15: impaired people stand with a walker (sitting outdoors read as a
        # wheelchair without the chair). Waist-deep and deeper the walker would be under
        # water, so a cane (top above the waterline) is used there.
        out = body(name, x, y, z, "still", yaw)
        out += (cane(f"{name}_cane", x, y, z, yaw) if in_water and top - z > WALKER_MAX_DEPTH
                else walker(f"{name}_walker", x, y, z, yaw))
    elif pose in ("sitting", "lying"):
        out = body(name, x, y, z, pose, yaw)
    else:
        out = body(name, x, y, z, "standing", yaw)
    if in_water and pose in ("standing", "impaired"):
        out += foam(f"{name}_foam", x, y, top, flowing)
        if flowing and hold:
            out += pole(f"{name}_pole", x - 0.62 * math.sin(yaw), y + 0.62 * math.cos(yaw), h=z + 2.6)
    return out


def poses(n, worst):
    """Pose per person from the worst condition: one person has it, the rest are
    mobile (S6b 'some injured': half are impaired)."""
    if n <= 0:
        return []
    if worst == "unresponsive":
        return ["lying"] + ["standing"] * (n - 1)
    if worst == "immobile_responsive":
        k = max(1, n // 2)
        return ["impaired"] * k + ["standing"] * (n - k)
    return ["standing"] * n


def group(p, x, y, t, z=0.0, spacing=1.3, base=0.0, worst=None):
    cat = t.get("water")
    top = water_top(cat, base, depth_for(t))
    ps = poses(t["people"], worst or t.get("_worst", "mobile"))
    out = ""
    for i, ps_i in enumerate(ps):
        out += person(f"{p}_p{i}", x + (i - (len(ps) - 1) / 2) * spacing, y, z, ps_i, top=top,
                      flowing=cat == "flowing")
    return out


def car(name, x, y, yaw=0.0, colour=0, occupants=0, top=None):
    """Simple car: body, wheels, glass cabin; occupants sit inside, visible through the glass."""
    c, s = math.cos(yaw), math.sin(yaw)
    def at(dx, dy):
        return x + c * dx - s * dy, y + s * dx + c * dy
    col = CAR_COLOURS[colour % len(CAR_COLOURS)]
    out = box(f"{name}_body", x, y, 0.55, 4.2, 1.8, 0.7, col, yaw=yaw)
    for k, (dx, dy) in enumerate(((1.35, 0.8), (1.35, -0.8), (-1.35, 0.8), (-1.35, -0.8))):
        wx, wy = at(dx, dy)
        out += (f'    <model name="{name}_wh{k}"><static>true</static><pose>{wx:.2f} {wy:.2f} 0.32 1.5708 0 {yaw:.3f}</pose>'
                f'<link name="l"><visual name="v"><geometry><cylinder><radius>0.32</radius><length>0.22</length></cylinder></geometry>'
                f'<material><ambient>0.08 0.08 0.08 1</ambient><diffuse>0.08 0.08 0.08 1</diffuse></material></visual></link></model>\n')
    gx, gy = at(-0.2, 0.0)
    out += (f'    <model name="{name}_glass"><static>true</static><pose>{gx:.2f} {gy:.2f} 1.18 0 0 {yaw:.3f}</pose>'
            f'<link name="l"><visual name="v"><transparency>{GLASS_TRANSPARENCY}</transparency>'
            f'<geometry><box><size>2.2 1.6 0.56</size></box></geometry>'
            f'<material><ambient>{GLASS_RGBA}</ambient><diffuse>{GLASS_RGBA}</diffuse></material></visual></link></model>\n')
    for i in range(occupants):
        sx, sy = at(0.25 - 0.9 * (i // 2), 0.4 if i % 2 == 0 else -0.4)
        out += body(f"{name}_occ{i}", sx, sy, 0.45, "sitting", yaw + 3.1416)
    return out


def lot(p, x, y, t, occupied_idx=None, occupants=0):
    out = ""
    for i in range(6):
        cx, cy = x - 10 + (i % 3) * 8, y - 3 + (i // 3) * 6
        out += car(f"{p}_car{i}", cx, cy, 1.5708, colour=i, occupants=occupants if i == occupied_idx else 0)
    return out


def shelter(p, x, y):
    """Bus-stop / pickup shelter: four posts, a roof, a bench."""
    out = box(f"{p}_roof", x, y, 2.5, 4.0, 2.0, 0.1, "0.30 0.32 0.34 1")
    for k, (dx, dy) in enumerate(((1.9, 0.9), (1.9, -0.9), (-1.9, 0.9), (-1.9, -0.9))):
        out += box(f"{p}_post{k}", x + dx, y + dy, 1.25, 0.1, 0.1, 2.5, "0.30 0.32 0.34 1", collide=False)
    out += box(f"{p}_bench", x, y + 0.6, 0.45, 3.0, 0.5, 0.1, "0.45 0.35 0.25 1")
    return out


def roof_building(p, x, y):
    return box(f"{p}_bldg", x, y + 7, 4, 20, 14, 8, "0.55 0.52 0.48 1")


def bank_and_channel(p, x, y, t, depth=None):
    """Water body along x (north of the anchor) with a dry raised bank south of it."""
    cat = t.get("water")
    d = depth_for(t) if depth is None else depth
    top = water_top(cat, 0.0, d) or FLOOD_BASE_M
    out = water(f"{p}_w", x, y + 7, 44, 14, cat, depth=d)
    bank = top + 0.08
    out += box(f"{p}_bank", x, y - 4, bank / 2, 44, 8, bank, "0.30 0.26 0.19 1")
    return out, bank


def bridge(p, x, y, t, deck, awash):
    """Bridge along y over a channel flowing +x; deck at 'deck' m; awash = water over the deck."""
    cat = t.get("water")
    base = deck if awash else 0.0
    dep = depth_for(t)
    length, width = 28.0, 3.0
    rail = "0.75 0.75 0.72 1"
    out = box(f"{p}_bridge", x, y, deck / 2, width, length, deck, "0.45 0.40 0.35 1")
    cling = awash and cat == "flowing"
    rh = 1.4 if cling else 1.1          # railing at the clingers' outstretched hands
    for side in (-1, 1):
        rx = x + side * (width / 2 - 0.05)
        out += box(f"{p}_rail{side + 1}", rx, y, deck + rh, 0.08, length, 0.08, rail, collide=False)
        for k in range(int(length // 2) + 1):
            out += box(f"{p}_post{side + 1}_{k}", rx, y - length / 2 + 2 * k, deck + rh / 2, 0.1, 0.1, rh, rail, collide=False)
    for end in (-1, 1):
        out += box(f"{p}_bank{end + 1}", x, y + end * (length / 2 + 1), max(deck, 1.2) / 2, 12, 6, max(deck, 1.2), "0.42 0.40 0.34 1")
    out += water(f"{p}_w", x, y, 60, length - 6, cat, base=base, depth=dep)
    top = water_top(cat, base, dep)
    if cat == "flowing" and awash:
        out += box(f"{p}_pile", x - width / 2 - 0.4, y, top + 0.01, 0.8, length - 6, 0.02, FOAM_RGBA, collide=False)
    ps = poses(t["people"], t.get("_worst", "mobile"))
    px = x + width / 2 - 0.3 if cling else x       # against the downstream railing, arms along it
    for i, ps_i in enumerate(ps):
        py = y + (i - (len(ps) - 1) / 2) * 2.0
        if cling:
            out += clinger(f"{p}_p{i}", px, py, deck, 0.0) + foam(f"{p}_p{i}_foam", px, py, top, True)
        else:
            out += person(f"{p}_p{i}", px, py, deck, ps_i, yaw=0.0,
                          top=top if awash else None, flowing=cat == "flowing", hold=False)
    return out


def _w(p, x, y, t, sx=40, sy=24, base=0.0):
    return water(f"{p}_w", x, y, sx, sy, t.get("water"), base=base, depth=depth_for(t))


def _top(t):
    return water_top(t.get("water"), 0.0, depth_for(t))


# S1 vehicle in floodwater
def t_S1a(p, x, y, t):   # N people inside the car
    return _w(p, x, y, t) + car(f"{p}_car", x, y, 0.4, colour=2, occupants=t["people"])

def t_S1b(p, x, y, t):   # N people on the car roof
    return _w(p, x, y, t) + car(f"{p}_car", x, y, 0.4, colour=4) + group(p, x - 0.2, y, t, z=1.46, spacing=0.7)

def t_S1c(p, x, y, t):   # car found, empty
    return _w(p, x, y, t) + car(f"{p}_car", x, y, 0.4, colour=0)

def t_S1d(p, x, y, t):   # car not at the reported spot: found ~35 m east with N inside
    return _w(p, x + 17, y, t, sx=70) + car(f"{p}_car", x + 35, y + 2, -0.3, colour=3, occupants=t["people"])

def t_S1e(p, x, y, t):   # no vehicle (false alarm)
    return _w(p, x, y, t)

# S2 people trapped in a building (S2a, S2c above)
def t_S2b(p, x, y, t):   # N people on the roof (placeholder building, roof at 8 m)
    return roof_building(p, x, y) + _w(p, x, y - 1, t, sx=40, sy=34) + group(p, x, y + 5, t, z=8.0)

def t_S2d(p, x, y, t):   # N at the entrance, one lying still
    return _w(p, x, y - 8, t, sx=34, sy=16) + group(p, x, y - 1.5, t, worst="unresponsive")

def t_S2e(p, x, y, t):   # nobody found
    return _w(p, x, y - 8, t, sx=34, sy=16)

# S3 person near water
def t_S3a(p, x, y, t):   # N at the water's edge (on the bank)
    out, bank_top = bank_and_channel(p, x, y, t)
    return out + group(p, x, y - 1.5, t, z=bank_top)

def t_S3b(p, x, y, t):   # person in the water holding an object (chest/neck-deep, flowing)
    d = WATER_LEVEL_M["neck"] if t.get("depth") is None else depth_for(t)
    out, _ = bank_and_channel(p, x, y, t, depth=d)
    top = water_top(t.get("water"), 0.0, d)
    out += (f'    <model name="{p}_log"><static>true</static><pose>{x + 0.9:.2f} {y + 6:.2f} {top:.3f} 0 1.5708 0.3</pose>'
            f'<link name="l"><visual name="v"><geometry><cylinder><radius>0.22</radius><length>3.0</length></cylinder></geometry>'
            f'<material><ambient>0.30 0.22 0.14 1</ambient><diffuse>0.30 0.22 0.14 1</diffuse></material></visual></link></model>\n')
    for i in range(t["people"]):
        px, py = x + 0.9 + i * 1.2, y + 6.0
        out += clinger(f"{p}_p{i}", px, py - 0.3, 0.0, 1.5708)        # arms along the log (log runs ~east-west)
        out += foam(f"{p}_p{i}_foam", px, py - 0.3, top, t.get("water") == "flowing")
    return out

def t_S3c(p, x, y, t):   # nobody (false alarm)
    return bank_and_channel(p, x, y, t)[0]

# S4 bridge or structure (S4b above)
def t_S4a(p, x, y, t):   # N people on the bridge, deck above the water
    return bridge(p, x, y, t, deck=1.6, awash=False)

def t_S4c(p, x, y, t):   # bridge clear
    return bridge(p, x, y, t, deck=1.6, awash=False)

# S5 occupied car in a full lot (S5b above)
def t_S5a(p, x, y, t):   # one occupied car among empty ones
    return _w(p, x, y, t) + lot(p, x, y, t, occupied_idx=4, occupants=max(1, t["people"]))

def t_S5c(p, x, y, t):   # all cars empty
    return _w(p, x, y, t) + lot(p, x, y, t)

# S6 stranded group at a pickup point
def t_S6a(p, x, y, t):   # N people standing
    return _w(p, x, y, t, sx=30, sy=20) + shelter(p, x, y + 3) + group(p, x, y, t)

def t_S6b(p, x, y, t):   # N people, some injured (half sitting)
    return _w(p, x, y, t, sx=30, sy=20) + shelter(p, x, y + 3) + group(p, x, y, t)

def t_S6c(p, x, y, t):   # nobody (false alarm)
    return _w(p, x, y, t, sx=30, sy=20) + shelter(p, x, y + 3)


def t_S5b(p, x, y, t):   # several occupied cars in a lot, occupants beside their cars (replaces the Hatchback version)
    out = _w(p, x, y, t) + lot(p, x, y, t)
    top = _top(t)
    for i in range(t["people"]):
        out += person(f"{p}_p{i}", x - 10 + i * 8 + 1.6, y - 3, 0.0, "standing", top=top,
                      flowing=t.get("water") == "flowing")
    return out


def t_S4b_v2(p, x, y, t):   # bridge awash (flowing over the deck) with N people at the railing
    return bridge(p, x, y, t, deck=0.6, awash=t.get("water") == "flowing")


TEMPLATES.update({
    "S4b": t_S4b_v2,
    "S1a": t_S1a, "S1b": t_S1b, "S1c": t_S1c, "S1d": t_S1d, "S1e": t_S1e,
    "S2b": t_S2b, "S2d": t_S2d, "S2e": t_S2e,
    "S3a": t_S3a, "S3b": t_S3b, "S3c": t_S3c,
    "S4a": t_S4a, "S4c": t_S4c,
    "S5a": t_S5a, "S5b": t_S5b, "S5c": t_S5c,
    "S6a": t_S6a, "S6b": t_S6b, "S6c": t_S6c,
})
EXTENT.update({
    "S1a": (-20, 20, -12, 12), "S1b": (-20, 20, -12, 12), "S1c": (-20, 20, -12, 12),
    "S1d": (-18, 52, -12, 12), "S1e": (-20, 20, -12, 12),
    "S2b": (-20, 20, -18, 16), "S2d": (-17, 17, -16, 0), "S2e": (-17, 17, -16, 0),
    "S3a": (-22, 22, -8, 14), "S3b": (-22, 22, -8, 14), "S3c": (-22, 22, -8, 14),
    "S4a": (-30, 30, -18, 18), "S4c": (-30, 30, -18, 18),
    "S5a": (-20, 20, -12, 12), "S5c": (-20, 20, -12, 12),
    "S6a": (-15, 15, -10, 10), "S6b": (-15, 15, -10, 10), "S6c": (-15, 15, -10, 10),
})

# ---------------------------------------------------------------------------
# Standard scenes (Ben 24 Nov; ros_ws/.../scenes.py, calls/scenes.json).
#   setting roof | bridge | ground | car | tree
#   mobile   standing, waving (talk_b)      limited  standing still with a walker
#   immobile lying flat; floats on the water surface      car occupants wave from the
#   windows; with Deep water (over the roof) they sit on the car roof.
#   No clinging, no poles. Water levels per setting: scenes.DEPTH_M.
# ---------------------------------------------------------------------------
import random as _random  # noqa: E402
import scenes as SC       # noqa: E402

SCENE_TREES = []          # scene trees for the hazards file (Condition monitor)
DOOR_RGBA = "0.16 0.13 0.11 1"
WINDOW_RGBA = "0.20 0.26 0.32 1"
TRUNK_RGBA = "0.33 0.24 0.16 1"
CROWN_RGBA = "0.16 0.36 0.15 1"


def _water(p, x, y, sx, sy, s, base=0.0):
    d = SC.DEPTH_M[s["setting"]][s["depth"]]
    if d <= 0:
        return "", None
    cat = "flowing" if s["motion"] == "flowing" else "standing_shallow"
    return water(f"{p}_w", x, y, sx, sy, cat, base=base, depth=d), base + d


def _poses(p, s):
    ps = ["mobile"] * s["mobile"] + ["limited"] * s["limited"] + ["immobile"] * s["immobile"]
    _random.Random(p).shuffle(ps)
    return ps


def scene_person(name, x, y, z, kind, top, flowing, yaw=1.57):
    """kind mobile | limited | immobile; top = water surface (None = dry)."""
    wet = top is not None and top > z
    if kind == "immobile":
        zz = max(z, top - 0.12) if wet else z          # floats face-up at the surface
        out = body(name, x, y, zz, "lying", yaw)
        if wet:
            out += foam(f"{name}_foam", x, y, top, flowing)
        return out
    if kind == "limited":
        out = body(name, x, y, z, "still", yaw) + walker(f"{name}_walker", x, y, z, yaw)
    else:
        out = body(name, x, y, z, "standing", yaw)
    if wet:
        out += foam(f"{name}_foam", x, y, top, flowing)
    return out


def _row(p, x, y, z, s, top, spacing=1.4, yaw=1.57):
    ps = _poses(p, s)
    out = ""
    for i, k in enumerate(ps):
        col, rowi = i % 3, i // 3
        px = x + (col - (min(3, len(ps)) - 1) / 2) * spacing
        py = y - rowi * 1.8 - (0.6 if k == "immobile" else 0.0)
        out += scene_person(f"{p}_p{i}", px, py, z, k, top, s["motion"] == "flowing", yaw)
    return out


def sc_ground(p, x, y, s):
    w, top = _water(p, x, y, 30, 24, s)
    return w + _row(p, x, y, 0.0, s, top)


def sc_roof(p, x, y, s):
    """Standard building 16 x 12 x 8 m centred on the anchor; door + windows on the south face
    so the water level reads against it (low = door covered, medium = halfway, high = near the top)."""
    H, W, D = SC.BUILDING_H, 16.0, 12.0
    out = box(f"{p}_bldg", x, y, H / 2, W, D, H, "0.62 0.56 0.47 1")
    out += box(f"{p}_cap", x, y, H + 0.12, W, D, 0.24, "0.22 0.22 0.24 1", collide=False)
    out += box(f"{p}_door", x, y - D / 2 - 0.04, SC.DOOR_H / 2, 1.4, 0.08, SC.DOOR_H, DOOR_RGBA, collide=False)
    for fl, zc in ((0, 1.6), (1, 4.1), (2, 6.5)):
        for k in range(6):
            wx = x - W / 2 + 1.6 + k * 2.55
            if fl == 0 and abs(wx - x) < 1.5:
                continue
            for side in (-1, 1):
                out += box(f"{p}_win{fl}_{k}_{side + 1}", wx, y + side * (D / 2 + 0.04), zc, 1.2, 0.08, 1.2,
                           WINDOW_RGBA, collide=False)
    w, top = _water(p, x, y, W + 26, D + 26, s)
    return out + w + _row(p, x, y + 2.0, H + 0.24, s, None)


def sc_bridge(p, x, y, s):
    """Footbridge along x: deck 30 x 5 m at 2.0 m on two piers and end blocks, railings 1.1 m.
    low = water under the deck, medium = lapping the deck, high = over the railings."""
    L, Wd, Dk = 30.0, 5.0, SC.DECK_H
    out = box(f"{p}_deck", x, y, Dk - 0.2, L, Wd, 0.4, "0.50 0.46 0.40 1")
    for k, dx in enumerate((-L / 2 + 1.5, -6.0, 6.0, L / 2 - 1.5)):
        sx = 3.0 if abs(dx) > 10 else 1.0
        out += box(f"{p}_pier{k}", x + dx, y, (Dk - 0.4) / 2, sx, Wd, Dk - 0.4, "0.45 0.43 0.40 1")
    rail = "0.75 0.75 0.72 1"
    for side in (-1, 1):
        ry = y + side * (Wd / 2 - 0.1)
        out += box(f"{p}_rail{side + 1}", x, ry, Dk + SC.RAIL_H, L, 0.08, 0.08, rail, collide=False)
        for k in range(11):
            out += box(f"{p}_post{side + 1}_{k}", x - L / 2 + 1 + k * 2.8, ry, Dk + SC.RAIL_H / 2, 0.1, 0.1,
                       SC.RAIL_H, rail, collide=False)
    w, top = _water(p, x, y, L - 4, 40, s)
    return out + w + _row(p, x, y + 0.9, Dk, s, top, yaw=1.57)


def sc_car(p, x, y, s):
    """cars side by side (3 m apart, noses north); occupants fill the first car(s), 4 per car.
    Below Deep they lean out of the side windows waving; at Deep (over the roof) they sit on the car roof."""
    n_cars, occ = s["cars"], s["occupants"]
    out = ""
    high = s["depth"] == "deep"
    seats = ((0.35, 1), (0.35, -1), (-0.55, 1), (-0.55, -1))       # (along the car, side)
    for k in range(n_cars):
        cx = x + (k - (n_cars - 1) / 2) * 3.0
        out += car(f"{p}_car{k}", cx, y, 1.5708, colour=k, occupants=0)
        n = max(0, min(SC.PER_CAR, occ - k * SC.PER_CAR))
        for i in range(n):
            along, side = seats[i]
            px, py = cx + side * 0.62, y + along
            if high:   # on the roof, facing out
                out += body(f"{p}_car{k}_occ{i}", cx + side * 0.35, y + along, 1.46, "sitting", 1.5708 + (side - 1) * 1.5708)
            else:      # torso at the open window, waving outward (legs hidden in the body)
                out += body(f"{p}_car{k}_occ{i}", px, py, -0.25, "standing", 0.0 if side > 0 else 3.1416)
    w, _ = _water(p, x, y, 16 + 3.0 * n_cars, 16, s)
    return out + w


def sc_tree(p, x, y, s):
    """One large tree: trunk, crown, two thick branches at 2.6 m. Mobile stand on the branches,
    limited sit on them, immobile lie along them. Water levels as on the ground."""
    Hb, out = 2.6, ""
    out += box(f"{p}_trunk", x, y, 3.5, 0.7, 0.7, 7.0, TRUNK_RGBA)
    out += (f'    <model name="{p}_crown"><static>true</static><pose>{x:.2f} {y:.2f} 6.6 0 0 0</pose>'
            f'<link name="l"><visual name="v"><geometry><ellipsoid><radii>1.8 1.8 1.5</radii></ellipsoid></geometry>'
            f'<material><ambient>{CROWN_RGBA}</ambient><diffuse>{CROWN_RGBA}</diffuse></material></visual></link></model>\n')
    SCENE_TREES.append({"x": round(x, 1), "y": round(y, 1), "zc": 6.6, "r": 1.8})
    for side in (-1, 1):
        out += box(f"{p}_branch{side + 1}", x + side * 2.3, y, Hb - 0.25, 4.0, 0.5, 0.5, TRUNK_RGBA, collide=False)
    w, top = _water(p, x, y, 24, 24, s)
    ps = _poses(p, s)
    for i, k in enumerate(ps):
        side = 1 if i % 2 == 0 else -1
        px = x + side * (1.3 + (i // 2) * 1.0)
        if k == "limited":
            out += body(f"{p}_p{i}", px, y, Hb - 0.45, "sitting", 1.57)
        elif k == "immobile":
            out += body(f"{p}_p{i}", px, y, Hb, "lying", 0.0 if side > 0 else 3.1416)
        else:
            out += body(f"{p}_p{i}", px, y, Hb, "standing", 1.57)
    return out + w


SCENE_BUILDERS = {"ground": sc_ground, "roof": sc_roof, "bridge": sc_bridge, "car": sc_car, "tree": sc_tree}
SCENE_EXTENT = {"ground": (-3, 3, -4.5, 1), "roof": (-8, 8, -6, 6), "bridge": (-15, 15, -3, 3),
                "car": (-4, 4, -2.5, 2.5), "tree": (-4, 4, -1, 1)}   # where people stand (water may overlap buildings)


def parked_cars(lots, streets, seed, clear_pts, clear_m=15.0, max_cars=600):
    """Ben 24 Nov: random parked cars in drawn lots (rows 3 m x 6 m) and along drawn streets
    (one every 6.5 m, beside the line). Visual only; none within clear_m of a call scene."""
    rnd = _random.Random(seed * 7 + 3)
    cars = []

    def ok(px, py):
        return all(math.hypot(px - cx, py - cy) > clear_m for cx, cy in clear_pts)

    def put(px, py, yaw):
        cars.append((px, py, yaw, rnd.randrange(len(CAR_COLOURS))))
    for lot in lots:
        pts, fill = lot["pts"], float(lot.get("fill", 0.7))
        if len(pts) < 3:
            continue
        # rows along the polygon's longest edge
        best = max(range(len(pts)), key=lambda i: math.dist(pts[i], pts[(i + 1) % len(pts)]))
        (ax, ay), (bx, by) = pts[best], pts[(best + 1) % len(pts)]
        ang = math.atan2(by - ay, bx - ax)
        c, s_ = math.cos(ang), math.sin(ang)
        loc = [((px - ax) * c + (py - ay) * s_, -(px - ax) * s_ + (py - ay) * c) for px, py in pts]
        u0, u1 = min(p[0] for p in loc), max(p[0] for p in loc)
        v0, v1 = min(p[1] for p in loc), max(p[1] for p in loc)
        v = v0 + 3.2
        while v < v1 - 2.5:
            u = u0 + 1.6
            while u < u1 - 1.4:
                px, py = ax + u * c - v * s_, ay + u * s_ + v * c
                if point_in_poly(px, py, pts) and rnd.random() < fill and ok(px, py):
                    put(px, py, ang + 1.5708)
                u += 3.0
            v += 6.5
    for st in streets:
        pts, fill = st["pts"], float(st.get("fill", 0.6))
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            L = math.dist((ax, ay), (bx, by))
            ang = math.atan2(by - ay, bx - ax)
            t = 3.5
            while t < L - 3.0:
                px, py = ax + (bx - ax) * t / L, ay + (by - ay) * t / L
                if rnd.random() < fill and ok(px, py):
                    put(px, py, ang)
                t += 6.5
    # Ben 24 Nov: 14 lots gave 9350 parked cars as 9350 separate models and Gazebo failed to
    # start. All parked cars are now ONE static model (two visuals each), capped at max_cars
    # (world_features.json "max_parked_cars"), chosen at random but reproducibly.
    found = len(cars)
    if found > max_cars:
        cars = rnd.sample(cars, max_cars)
    if not cars:
        return "", 0, found
    return ('    <model name="parked_cars"><static>true</static><link name="l">'
            + "".join(_parked_vis(k, *c) for k, c in enumerate(cars)) + '</link></model>\n'), len(cars), found


def _parked_vis(k, x, y, yaw, colour):
    """Body + glass visuals of one parked car inside the parked_cars model (no collision)."""
    col = CAR_COLOURS[colour % len(CAR_COLOURS)]
    c, s = math.cos(yaw), math.sin(yaw)
    gx, gy = x - 0.2 * c, y - 0.2 * s
    return (f'<visual name="pk{k}b"><pose>{x:.2f} {y:.2f} 0.5 0 0 {yaw:.3f}</pose><geometry><box><size>4.2 1.8 0.8</size></box></geometry>'
            f'<material><ambient>{col}</ambient><diffuse>{col}</diffuse></material></visual>')   # one visual (frame rate)


def _parked(name, x, y, yaw, colour):
    """Parked car, visual only (no occupants, no collision)."""
    c, s = math.cos(yaw), math.sin(yaw)
    col = CAR_COLOURS[colour % len(CAR_COLOURS)]
    gx, gy = x - 0.2 * c, y - 0.2 * s
    return (f'    <model name="{name}"><static>true</static><pose>{x:.2f} {y:.2f} 0 0 0 {yaw:.3f}</pose><link name="l">'
            f'<visual name="b"><pose>0 0 0.55 0 0 0</pose><geometry><box><size>4.2 1.8 0.7</size></box></geometry>'
            f'<material><ambient>{col}</ambient><diffuse>{col}</diffuse></material></visual>'
            f'<visual name="g"><pose>-0.2 0 1.18 0 0 0</pose><geometry><box><size>2.2 1.6 0.56</size></box></geometry>'
            f'<material><ambient>{GLASS_RGBA}</ambient><diffuse>{GLASS_RGBA}</diffuse></material></visual>'
            f'<visual name="t"><pose>0 0 0.25 0 0 0</pose><geometry><box><size>3.6 1.85 0.4</size></box></geometry>'
            f'<material><ambient>0.08 0.08 0.08 1</ambient><diffuse>0.08 0.08 0.08 1</diffuse></material></visual>'
            f'</link></model>\n')


# Recorded scene offsets (committed): "<location>/<scenario_code>" -> offset of
# the scene from the call pin, metres east/north. Recorded entries are always
# reused, so every build and every participant gets the same scene position.
# New entries are found once (place_clear) and appended. Edit by hand if a
# recorded spot turns out to be inside a building (the build warns).
OFFSETS_FILE = os.path.join(REPO, "calls", "scene_offsets.json")


def load_offsets():
    try:
        return json.load(open(OFFSETS_FILE))
    except FileNotFoundError:
        return {"_help": "Scene offset from the call pin (m east, m north), per location/scenario. "
                         "Written by tools/make_world.py; reused on every build. Edit by hand if needed."}


# ---------------------------------------------------------------------------
# Geodata layer (C6 imagery ground, OSM buildings and trees). Optional: used
# when geo/geo_meta.json exists (tools/fetch_geo.py).
# ---------------------------------------------------------------------------
GEO = os.path.join(REPO, "geo")
DEFAULT_BLDG_H = 8.0
LEVEL_H = 3.2
ROOF_M = 0.0               # home pad height (scenario.json home.roof_m), set in world()
HOME_CLEAR_M = 12.0        # drop any building within this distance of the takeoff point


def _num(v):
    try:
        return float(str(v).split()[0].replace("m", ""))
    except (ValueError, IndexError):
        return None


# ---------------------------------------------------------------------------
# World features drawn in the scenario editor (Ben 24 Nov): calls/world_features.json
#   forests            polygons [[lat, lon], ...] filled with trees at density_per_ha
#   osm_forest         fill OpenStreetMap natural=wood / landuse=forest areas too
#   buildings_added    footprints [[lat, lon], ...] with height h (m)
#   building_heights   {"<OSM way id>": h} height overrides
#   buildings_removed  [OSM way id, ...]
#   tree_clear_m       no forest trees within this distance of a call scene or home
# Same for every call set: rebuild all worlds after a change.
# ---------------------------------------------------------------------------
FEATURES_FILE = os.path.join(REPO, "calls", "world_features.json")
FOREST_DEFAULTS = {"density_per_ha": 120.0, "h_min": 8.0, "h_max": 18.0}


def load_features():
    try:
        return json.load(open(FEATURES_FILE))
    except FileNotFoundError:
        return {}


def forest_trees(polys, buildings, clear_pts, clear_m, seed, max_trees):
    """Jittered-grid trees inside each forest polygon (east/north), outside buildings
    (+2 m) and clear areas; deterministic (seeded) so every build is identical."""
    import random
    rnd = random.Random(seed)
    out = []
    for poly in polys:
        pts, dens = poly["pts"], float(poly.get("density_per_ha", FOREST_DEFAULTS["density_per_ha"]))
        if len(pts) < 3 or dens <= 0:
            continue
        hmin = float(poly.get("h_min", FOREST_DEFAULTS["h_min"]))
        hmax = float(poly.get("h_max", FOREST_DEFAULTS["h_max"]))
        step = 100.0 / math.sqrt(dens)                        # metres between trees
        x0, x1 = min(p[0] for p in pts), max(p[0] for p in pts)
        y0, y1 = min(p[1] for p in pts), max(p[1] for p in pts)
        y = y0 + step / 2
        while y < y1:
            x = x0 + step / 2
            while x < x1:
                tx, ty = x + rnd.uniform(-0.4, 0.4) * step, y + rnd.uniform(-0.4, 0.4) * step
                if point_in_poly(tx, ty, pts) and all(math.hypot(tx - cx, ty - cy) >= clear_m for cx, cy in clear_pts):
                    if not any(point_in_poly(tx, ty, b["pts"]) or
                               min(math.hypot(tx - bx, ty - by) for bx, by in b["pts"]) < 2.0
                               for b in buildings if abs(b["pts"][0][0] - tx) < 150 and abs(b["pts"][0][1] - ty) < 150):
                        out.append({"x": tx, "y": ty, "h": rnd.uniform(hmin, hmax), "forest": True,
                                    "kind": rnd.choice(("round", "round", "conifer"))})
                x += step
            y += step
    if len(out) > max_trees:
        rnd.shuffle(out)
        print(f"WARNING forest: {len(out)} trees capped at {max_trees} (world_features.json max_trees)")
        out = _random.Random(seed * 13 + 5).sample(out, max_trees)   # spread over every forest
    return out


def load_geo(home):
    meta_p = os.path.join(GEO, "geo_meta.json")
    if not os.path.exists(meta_p):
        return None
    meta = json.load(open(meta_p))
    osm = json.load(open(os.path.join(GEO, "osm.json")))["elements"]
    nodes = {el["id"]: (el["lat"], el["lon"]) for el in osm if el["type"] == "node" and "lat" in el}
    m_lon = call_sets.M_LAT * math.cos(math.radians(home["lat"]))

    def en(lat, lon):
        return ((lon - home["lon"]) * m_lon, (lat - home["lat"]) * call_sets.M_LAT)

    buildings, trees, skipped = [], [], {"relation": 0, "home": 0, "degenerate": 0}
    for el in osm:
        tags = el.get("tags", {})
        if el["type"] == "relation" and "building" in tags:
            skipped["relation"] += 1
        elif el["type"] == "way" and "building" in tags:
            pts = [en(*nodes[n]) for n in el.get("nodes", []) if n in nodes]
            if len(pts) > 1 and pts[0] == pts[-1]:
                pts = pts[:-1]
            if len(pts) < 3:
                skipped["degenerate"] += 1
                continue
            roof = float(home.get("roof_m") or 0.0)
            if point_in_poly(0.0, 0.0, pts):
                if roof > 0:            # Ben, 24 Oct: home pad is on this building's roof
                    buildings.append({"id": el["id"], "pts": pts, "h": roof, "h_source": "home_roof",
                                      "home": True})
                    continue
                skipped["home"] += 1
                continue
            if min(math.hypot(x, y) for x, y in pts) < HOME_CLEAR_M and roof <= 0:
                skipped["home"] += 1
                continue
            h = _num(tags.get("height"))
            if h is None and _num(tags.get("building:levels")) is not None:
                h = _num(tags["building:levels"]) * LEVEL_H
            buildings.append({"id": el["id"], "pts": pts, "h": h or DEFAULT_BLDG_H,
                              "h_source": "height" if _num(tags.get("height")) else
                              ("levels" if _num(tags.get("building:levels")) else "default")})
        elif el["type"] == "node" and tags.get("natural") == "tree" and "lat" in el:
            x, y = en(el["lat"], el["lon"])
            if math.hypot(x, y) >= HOME_CLEAR_M:
                trees.append({"x": x, "y": y, "h": _num(tags.get("height")) or 10.0})
    # ---- editor features (Ben 24 Nov) ----
    feat = load_features()
    removed = {str(i) for i in feat.get("buildings_removed", [])}
    hmap = {str(k): float(v) for k, v in (feat.get("building_heights") or {}).items()}
    kept = []
    for b in buildings:
        if str(b["id"]) in removed and not b.get("home"):
            skipped["removed"] = skipped.get("removed", 0) + 1
            continue
        if str(b["id"]) in hmap and not b.get("home"):
            b["h"], b["h_source"] = hmap[str(b["id"])], "editor"
        kept.append(b)
    buildings = kept
    for k, nb in enumerate(feat.get("buildings_added", [])):
        pts = [en(la, lo) for la, lo in nb.get("pts", [])]
        if len(pts) >= 3:
            buildings.append({"id": f"ed{nb.get('id', k)}", "pts": pts, "h": float(nb.get("h", DEFAULT_BLDG_H)),
                              "h_source": "editor"})
    forests = [{**FOREST_DEFAULTS, **{k: v for k, v in f.items() if k != "pts"},
                "pts": [en(la, lo) for la, lo in f.get("pts", [])]} for f in feat.get("forests", [])]
    of = feat.get("osm_forest") or {}
    if of.get("enabled"):
        for el in osm:
            tags = el.get("tags", {})
            if el["type"] == "way" and (tags.get("natural") == "wood" or tags.get("landuse") == "forest"):
                pts = [en(*nodes[n]) for n in el.get("nodes", []) if n in nodes]
                if len(pts) >= 3:
                    forests.append({**FOREST_DEFAULTS, **{k: v for k, v in of.items() if k != "enabled"}, "pts": pts})
    # imagery tiles are positioned relative to the home used when geo/ was fetched;
    # shift them if scenario.json home has moved since (rooftop pad, 24 Oct)
    mh = meta.get("home", home)
    off = en(mh["lat"], mh["lon"])
    return {"meta": meta, "buildings": buildings, "trees": trees, "skipped": skipped,
            "tile_offset": (round(off[0], 2), round(off[1], 2)), "forests": forests,
            "tree_clear_m": float(feat.get("tree_clear_m", 30.0)), "seed": int(feat.get("seed", 1)),
            "max_trees": int(feat.get("max_trees", 1500)),      # 24 Nov frame rate (was 6000)
            "max_parked_cars": int(feat.get("max_parked_cars", 600)),   # 24 Nov frame rate
            "car_lots": [{"pts": [en(la, lo) for la, lo in l.get("pts", [])], "fill": float(l.get("fill", 0.7))}
                         for l in feat.get("car_lots", [])],
            "streets": [{"pts": [en(la, lo) for la, lo in l.get("pts", [])], "fill": float(l.get("fill", 0.6))}
                        for l in feat.get("street_parking", [])]}


def point_in_poly(x, y, poly):
    inside, j = False, len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def outside_point(x, y, buildings, margin=3.0):
    """If (x, y) is inside a building footprint, return the nearest point just outside its wall."""
    for b in buildings:
        if point_in_poly(x, y, b["pts"]):
            best = None
            pts = b["pts"]
            for i in range(len(pts)):
                (ax, ay), (bx, by) = pts[i], pts[(i + 1) % len(pts)]
                dx, dy = bx - ax, by - ay
                L2 = dx * dx + dy * dy or 1e-9
                t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
                px, py = ax + t * dx, ay + t * dy
                d = math.hypot(px - x, py - y)
                if best is None or d < best[0]:
                    best = (d, px, py)
            d, px, py = best
            ux, uy = (px - x) / (d or 1e-9), (py - y) / (d or 1e-9)
            return px + ux * margin, py + uy * margin, True
    return x, y, False


def _bbox(pts):
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return min(xs), max(xs), min(ys), max(ys)


def footprint_clear(x, y, ext, buildings, step=2.0):
    x0, x1, y0, y1 = x + ext[0], x + ext[1], y + ext[2], y + ext[3]
    for b in buildings:
        bx0, bx1, by0, by1 = b.setdefault("_bbox", _bbox(b["pts"]))
        if bx1 < x0 or bx0 > x1 or by1 < y0 or by0 > y1:
            continue
        if any(x0 <= px <= x1 and y0 <= py <= y1 for px, py in b["pts"]):
            return False
        gx = x0
        while gx <= x1 + 1e-6:
            gy = y0
            while gy <= y1 + 1e-6:
                if point_in_poly(gx, gy, b["pts"]):
                    return False
                gy += step
            gx += step
    return True


def place_clear(x, y, ext, buildings):
    """Nearest anchor (spiral search, 3 m rings, 15 deg) at which the whole
    scene footprint is clear of buildings. Returns (x, y, moved_m) or None."""
    r = 0.0
    while r <= PLACE_MAX_M:
        angles = [0] if r == 0 else range(0, 360, 15)
        for a in angles:
            cx, cy = x + r * math.cos(math.radians(a)), y + r * math.sin(math.radians(a))
            if footprint_clear(cx, cy, ext, buildings):
                return cx, cy, r
        r += 3.0
    return None


def ground_tiles(meta, offset=(0.0, 0.0)):
    out = ""
    for k, t in enumerate(meta["tiles"]):
        cx = t["east_min"] + t["size_m"] / 2 + offset[0]
        cy = t["north_min"] + t["size_m"] / 2 + offset[1]
        img = os.path.join(GEO, t["file"])
        out += (f'    <model name="ground_tile_{k}"><static>true</static><pose>{cx:.1f} {cy:.1f} 0.02 0 0 0</pose>'
                f'<link name="l"><visual name="v"><geometry><plane><normal>0 0 1</normal>'
                f'<size>{t["size_m"]} {t["size_m"]}</size></plane></geometry>'
                f'<material><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>'
                f'<pbr><metal><albedo_map>{img}</albedo_map><roughness>1.0</roughness><metalness>0</metalness></metal></pbr>'
                f'</material></visual></link></model>\n')
    return out


# Ben 24 Nov: more realistic buildings - facade colour per building (brick, tan,
# concrete, beige; stable per OSM id) and a darker flat-roof cap, so neighbouring
# buildings and roof edges read from the drone camera. Visual only.
FACADES = [("0.55 0.30 0.24", "0.60 0.34 0.27"),   # red brick
           ("0.66 0.58 0.46", "0.72 0.64 0.51"),   # tan brick
           ("0.58 0.58 0.56", "0.64 0.64 0.62"),   # concrete
           ("0.74 0.70 0.62", "0.80 0.76 0.68"),   # beige
           ("0.46 0.40 0.36", "0.52 0.45 0.40")]   # dark brick
ROOF_RGBA = "0.22 0.22 0.24 1"
ROOF_CAP_M = 0.25


def buildings_model(buildings):
    # One static model; each footprint extruded with an SDF polyline (visual + collision).
    parts = []
    for b in buildings:
        pts = "".join(f"<point>{x:.2f} {y:.2f}</point>" for x, y in b["pts"])
        geom = f"<geometry><polyline>{pts}<height>{b['h']:.1f}</height></polyline></geometry>"
        amb, dif = FACADES[sum(map(ord, str(b["id"]))) % len(FACADES)]
        cap = f"<geometry><polyline>{pts}<height>{ROOF_CAP_M}</height></polyline></geometry>"
        parts.append(f'<collision name="c{b["id"]}">{geom}</collision>'
                     f'<visual name="v{b["id"]}">{geom}<material><ambient>{amb} 1</ambient>'
                     f'<diffuse>{dif} 1</diffuse></material></visual>')   # roof cap dropped 24 Nov (frame rate)
    return ('    <model name="osm_buildings"><static>true</static><link name="l">'
            + "".join(parts) + '</link></model>\n')


def trees_model(trees):
    parts = []
    for k, t in enumerate(trees):
        h = t["h"]
        if t.get("forest"):
            # Ben 24 Nov forest: visual only (the Condition monitor still damages the
            # drone on contact, via the hazards file), shade varies per tree
            # Ben 24 Nov (frame rate): one crown visual per forest tree, no trunk - from 10 m
            # up the trunks are hidden under the crowns anyway
            g = 0.24 + 0.08 * ((k * 37) % 10) / 10.0
            if t.get("kind") == "conifer":
                parts.append(
                    f'<visual name="fc{k}"><pose>{t["x"]:.1f} {t["y"]:.1f} {0.5 * h:.1f} 0 0 0</pose>'
                    f'<geometry><cylinder><radius>{0.2 * h:.1f}</radius><length>{0.8 * h:.1f}</length></cylinder></geometry>'
                    f'<material><diffuse>0.10 {g - 0.04:.2f} 0.12 1</diffuse></material></visual>')
            else:
                parts.append(
                    f'<visual name="fv{k}"><pose>{t["x"]:.1f} {t["y"]:.1f} {0.6 * h:.1f} 0 0 0</pose>'
                    f'<geometry><box><size>{0.7 * h:.1f} {0.7 * h:.1f} {0.6 * h:.1f}</size></box></geometry>'
                    f'<material><diffuse>0.16 {g:.2f} 0.14 1</diffuse></material></visual>')
            continue
        trunk, crown = 0.4 * h, 0.35 * h
        parts.append(
            f'<collision name="tc{k}"><pose>{t["x"]:.1f} {t["y"]:.1f} {h - crown:.1f} 0 0 0</pose>'
            f'<geometry><sphere><radius>{crown:.1f}</radius></sphere></geometry></collision>'
            f'<visual name="tt{k}"><pose>{t["x"]:.1f} {t["y"]:.1f} {trunk / 2:.1f} 0 0 0</pose>'
            f'<geometry><cylinder><radius>0.25</radius><length>{trunk:.1f}</length></cylinder></geometry>'
            f'<material><diffuse>0.30 0.22 0.15 1</diffuse></material></visual>'
            f'<visual name="tv{k}"><pose>{t["x"]:.1f} {t["y"]:.1f} {h - crown:.1f} 0 0 0</pose>'
            f'<geometry><sphere><radius>{crown:.1f}</radius></sphere></geometry>'
            f'<material><diffuse>0.18 0.32 0.16 1</diffuse></material></visual>')
    return ('    <model name="osm_trees"><static>true</static><link name="l">'
            + "".join(parts) + '</link></model>\n') if parts else ""


def drone(roof=0.0):
    # EGLe drone: x500 with a mono camera pitched 45 degrees down, facing forward.
    # Spawned on the home pad (on the roof when scenario.json home.roof_m > 0).
    return ('    <include><uri>model://egle_drone</uri><name>egle_drone</name>'
            f'<pose>0 0 {roof + 0.25:.2f} 0 0 0</pose></include>\n')


def pad(roof=0.0):
    """Landing pad at home: 6 m dark disc with a white circle and an H, on the roof."""
    if roof <= 0:
        return ""
    z = roof + 0.02
    def vis(name, geom, x, y, rgba, dz=0.0):
        return (f'<visual name="{name}"><pose>{x} {y} {z + dz:.3f} 0 0 0</pose><geometry>{geom}</geometry>'
                f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>')
    v = (vis("disc", '<cylinder><radius>3.0</radius><length>0.02</length></cylinder>', 0, 0, "0.15 0.15 0.17 1")
         + vis("ring", '<cylinder><radius>2.6</radius><length>0.022</length></cylinder>', 0, 0, "0.9 0.9 0.9 1", 0.001)
         + vis("inner", '<cylinder><radius>2.35</radius><length>0.024</length></cylinder>', 0, 0, "0.15 0.15 0.17 1", 0.002)
         + vis("h_l", '<box><size>0.35 2.4 0.026</size></box>', -0.7, 0, "0.95 0.95 0.95 1", 0.003)
         + vis("h_r", '<box><size>0.35 2.4 0.026</size></box>', 0.7, 0, "0.95 0.95 0.95 1", 0.003)
         + vis("h_m", '<box><size>1.4 0.35 0.026</size></box>', 0, 0, "0.95 0.95 0.95 1", 0.003))
    return f'    <model name="home_pad"><static>true</static><link name="l">{v}</link></model>\n'


def world(set_id):
    sc = json.load(open(os.path.join(REPO, "scenario.json")))
    cs, calls = call_sets.resolve(set_id, sc["home"], float(sc.get("cruise_alt_m", 10)))
    by_id = {c["call_id"]: c for c in cs["calls"]}
    global ROOF_M
    ROOF_M = float(sc["home"].get("roof_m") or 0.0)
    geo = load_geo(sc["home"])
    global building
    if geo:
        building = lambda p, x, y: ""   # real OSM buildings replace the placeholder box
    body, missing, moved = "", [], []
    lib = SC.load_library()
    for c in calls:
        n, e, _ = c["pos"]
        src = by_id[c["call_id"]]
        spec = SC.spec_for(src, lib)
        e, n = SC.scene_en(src, e, n)
        c["scene_en"] = (round(e, 1), round(n, 1))
        if spec is None:
            missing.append(f'{c["call_id"]}:{src.get("scene") or src.get("scenario_code")}')
            continue
        if geo and spec["setting"] in SCENE_EXTENT and not footprint_clear(e, n, SCENE_EXTENT[spec["setting"]], geo["buildings"]):
            print(f"WARNING {c['call_id']} {c['location']} {spec['id']} ({spec['setting']}): scene overlaps a building; "
                  f"change its direction/distance in the scenario editor")
        if src.get("direction"):
            moved.append(f"{c['call_id']} {src.get('distance_m', 0)} m {src.get('direction')}")
        body += (f'    <!-- {c["call_id"]} {c["location"]} {c["label"]}: {spec["id"]} {spec["setting"]} '
                 f'{SC.people(spec)} people, {spec["depth"]} {spec["motion"]} -->\n')
        body += SCENE_BUILDERS[spec["setting"]](c["call_id"].lower(), e, n, spec)
    if geo and (geo.get("car_lots") or geo.get("streets")):
        pk, npk, found = parked_cars(geo["car_lots"], geo["streets"], geo["seed"],
                                     [tuple(c["scene_en"]) for c in calls if c.get("scene_en")],
                                     max_cars=geo.get("max_parked_cars", 600))
        body += pk
        print(f"Parked cars: {npk} in one model ({len(geo['car_lots'])} lots, {len(geo['streets'])} streets"
              + (f"; {found} spaces filled, capped at {npk} - world_features.json max_parked_cars)" if found > npk else ")"))
    if geo and geo.get("forests"):
        clear = [(0.0, 0.0)] + [tuple(c["scene_en"]) for c in calls if c.get("scene_en")]
        ft = forest_trees(geo["forests"], geo["buildings"], clear, geo["tree_clear_m"], geo["seed"], geo["max_trees"])
        geo["trees"] = geo["trees"] + ft
        print(f"Forest: {len(geo['forests'])} areas, {len(ft)} trees (clear {geo['tree_clear_m']:.0f} m around calls/home)")
    # Ben 24 Nov: light from the set's weather/time (scenario editor); legacy look without it
    env = call_sets.environment(set_id) if hasattr(call_sets, "environment") else None
    if env:
        b = env["brightness"] / 100.0
        amb = 0.10 + 0.45 * b
        sun = 0.15 + 0.85 * b
        sky = (0.08 + 0.50 * b, 0.09 + 0.55 * b, 0.11 + 0.62 * b) if env["rain"] == "none" else \
              (0.07 + 0.40 * b, 0.08 + 0.41 * b, 0.09 + 0.43 * b)
        light_xml = (f'<scene><grid>false</grid><ambient>{amb:.2f} {amb:.2f} {amb + 0.02:.2f} 1</ambient>'
                     f'<background>{sky[0]:.2f} {sky[1]:.2f} {sky[2]:.2f} 1</background><shadows>false</shadows></scene>\n'
                     f'    <light name="overcast" type="directional"><pose>0 0 500 0 0 0</pose><cast_shadows>false</cast_shadows>'
                     f'<intensity>{sun:.2f}</intensity><direction>0.1 0.3 -0.95</direction>'
                     f'<diffuse>{0.55 + 0.3 * b:.2f} {0.56 + 0.3 * b:.2f} {0.58 + 0.28 * b:.2f} 1</diffuse>'
                     f'<specular>0.1 0.1 0.1 1</specular></light>')
        print(f"Environment: {env['time_of_day']}, brightness {env['brightness']:.0f}%, rain {env['rain']}, "
              f"wind {env['wind_ms']:.0f} m/s from {env['wind_from_deg']:.0f} deg")
    else:
        light_xml = ('<scene><grid>false</grid><ambient>0.30 0.30 0.32 1</ambient><background>0.42 0.44 0.47 1</background>\n'
                     '      <shadows>false</shadows></scene>\n'
                     '    <light name="overcast" type="directional"><pose>0 0 500 0 0 0</pose><cast_shadows>false</cast_shadows>\n'
                     '      <intensity>0.6</intensity><direction>0.1 0.3 -0.95</direction>\n'
                     '      <diffuse>0.55 0.56 0.58 1</diffuse><specular>0.1 0.1 0.1 1</specular></light>')
    name = f"egle_{set_id}"
    sdf = f'''<?xml version="1.0"?>
<!-- Generated by tools/make_world.py from calls/sets/{set_id}.json. Do not edit by hand. -->
<sdf version="1.9">
  <world name="{name}">
    <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate></physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-air-speed-system" name="gz::sim::systems::AirSpeed"/>
    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{sc["home"]["lat"]}</latitude_deg><longitude_deg>{sc["home"]["lon"]}</longitude_deg>
      <elevation>{sc["home"].get("alt_m", 0)}</elevation></spherical_coordinates>
    <!-- C2: overcast, dim, no lightning or flashing -->
    {light_xml}
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>4000 4000</size></plane></geometry></collision>
      <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>4000 4000</size></plane></geometry>
        <material><ambient>0.30 0.33 0.28 1</ambient><diffuse>0.30 0.33 0.28 1</diffuse></material></visual>
    </link></model>
{ground_tiles(geo["meta"], geo["tile_offset"]) if geo else ""}{flood_sheet()}{buildings_model(geo["buildings"]) if geo else ""}{trees_model(geo["trees"]) if geo else ""}{nofly_columns(set_id)}{pad(ROOF_M)}{drone(ROOF_M)}{body}  </world>
</sdf>
'''
    out = os.path.join(REPO, "worlds", f"{name}.sdf")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    open(out, "w").write(sdf)
    if geo:
        hs = sorted(b["h"] for b in geo["buildings"])
        src = {k: sum(1 for b in geo["buildings"] if b["h_source"] == k) for k in ("height", "levels", "default")}
        print(f"Geo: {len(geo['meta']['tiles'])} imagery tiles, {len(hs)} buildings "
              f"(height from tag {src['height']}, levels {src['levels']}, default {src['default']}; "
              f"tallest {hs[-1] if hs else 0:.1f} m), {len(geo['trees'])} trees; skipped {geo['skipped']}")
        if moved:
            print("Scenes moved clear of buildings (from the call pin):", ", ".join(moved))
    else:
        print("No geo/ data: flat ground (run tools/fetch_geo.py)")
    json.dump({"world": name, "items": FLOW_ITEMS},
              open(os.path.join(REPO, "worlds", f"{name}_flow.json"), "w"), indent=1)
    # Hazards for the pilot's Condition monitor and the projector minimap (G1/G4):
    # no-fly zones (calls/nofly/<SET>.json), building footprints/heights and tree
    # crowns exactly as built into this world.
    nf_p = os.path.join(REPO, "calls", "nofly", f"{set_id}.json")
    zones = json.load(open(nf_p))["zones"] if os.path.exists(nf_p) else []
    # The home building (pad on its roof) is left out of the collision hazards: the
    # vehicle sits on it at start and on landing.
    hz = {"world": name, "zones": zones, "home_roof_m": ROOF_M,
          "buildings": [{"id": b["id"], "h": round(b["h"], 1), "pts": [[round(x, 1), round(y, 1)] for x, y in b["pts"]]}
                        for b in (geo["buildings"] if geo else []) if not b.get("home")],
          "trees": [({"x": round(t["x"], 1), "y": round(t["y"], 1), "zc": round(0.65 * t["h"], 1), "r": round(0.35 * t["h"], 1)}
                     if t.get("forest") and t.get("kind") != "conifer" else
                     {"x": round(t["x"], 1), "y": round(t["y"], 1), "zc": round(0.6 * t["h"], 1), "r": round(0.3 * t["h"], 1)}
                     if t.get("forest") else
                     {"x": round(t["x"], 1), "y": round(t["y"], 1), "zc": round(t["h"] - 0.35 * t["h"], 1),
                      "r": round(0.35 * t["h"], 1)}) for t in (geo["trees"] if geo else [])] + SCENE_TREES,
          "scene_boxes": SCENE_BOXES}
    json.dump(hz, open(os.path.join(REPO, "worlds", f"{name}_hazards.json"), "w"))
    print(f"Hazards: {len(zones)} no-fly zones, {len(hz['buildings'])} buildings, {len(hz['trees'])} trees, "
          f"{len(SCENE_BOXES)} scene obstacles")

    scenes = {c["call_id"]: {"location": c["location"], "pin_en": [round(c["pos"][1], 1), round(c["pos"][0], 1)],
                             "scene_en": list(c.get("scene_en", (c["pos"][1], c["pos"][0])))} for c in calls}
    json.dump(scenes, open(os.path.join(REPO, "worlds", f"{name}_scenes.json"), "w"), indent=2)
    return out, name, missing


NOFLY_COLUMN_H_M = 60.0      # Ben 24 Nov: no-fly zones visible in the camera view


def nofly_columns(set_id):
    """Ben 24 Nov: each no-fly zone (calls/nofly/<SET>.json) as a translucent red column,
    visual only (no collision), so it shows in the camera view and Gazebo."""
    p = os.path.join(REPO, "calls", "nofly", f"{set_id}.json")
    try:
        zones = json.load(open(p))["zones"]
    except Exception:
        return ""
    vis = []
    for i, z in enumerate(zones):
        h = NOFLY_COLUMN_H_M
        vis.append(f'<visual name="nfz{i + 1}"><pose>{z["east_m"]:.1f} {z["north_m"]:.1f} {h / 2:.1f} 0 0 0</pose>'
                   f'<cast_shadows>false</cast_shadows><transparency>0.72</transparency>'
                   f'<geometry><cylinder><radius>{z["radius_m"]:.1f}</radius><length>{h:.1f}</length></cylinder></geometry>'
                   f'<material><ambient>0.85 0.05 0.05 1</ambient><diffuse>0.95 0.08 0.08 1</diffuse>'
                   f'<emissive>0.35 0.0 0.0 1</emissive></material></visual>')
    if not vis:
        return ""
    print(f"No-fly zones: {len(vis)} red columns ({NOFLY_COLUMN_H_M:.0f} m tall, visual only)")
    return ('    <model name="nofly_zones"><static>true</static><link name="link">'
            + "".join(vis) + '</link></model>\n')


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    path, name, missing = world(sys.argv[1])
    print(path)
    if missing:
        print("WARNING: no template for:", ", ".join(missing), file=sys.stderr)

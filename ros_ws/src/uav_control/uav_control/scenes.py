"""
Standard call scenes (Ben 24 Nov). One definition shared by the scenario editor,
tools/make_world.py, the report portal and tools/grade_reports.py.

Scenes = the call pool (Ben 24 Nov): calls/scenes.json {"scenes": [<scene>, ...]}, one scene
per call location; the map (pins, scenes, lots, forests, buildings) is the same in every
scenario. A scenario (calls/sets/<SET>.json) only picks scenes and sets their order, arrival
time and 911 text.
  id         the call location id ("L06"); its pin is calls/pool.json
  name       place name (participant-facing label lives in pool.json)
  direction  compass direction of the scene from the pin ("" = at the pin), distance_m metres
  text       default 911 text, copied into a scenario when the scene is added (editable there)
  setting    roof | bridge | ground | car             (what is physically there; Ben 24 Nov: no tree scenes)
  mobile     people standing and waving               (not car)
  limited    people standing with a walker            (not car)
  immobile   people lying flat; float on the water    (not car)
  occupants  people in the car(s), waving from the windows; on the roof at Deep (car only)
  cars       number of cars in a car scene (1-6); occupants fill the first car(s), 4 per car
  depth      none | shallow | mid | deep              (see DEPTH_M per setting; Ben 24 Nov renamed
                                                      from low/medium/high so depth never shares a word with priority)
  motion     standing | flowing                       (ignored when depth is none)
  priority   P1 | P2 | P3 | P4 (Critical / High / Medium / Low), set by hand

A call in a scenario (calls/sets/<SET>.json) names its scene; the editor copies the scene's
placement and content into it on every save ("scene", "direction", "distance_m",
"scene_spec"), so archived runs keep the scene they were flown with.

Report fields and answer key (Ben 24 Nov):
  scene_type   none | roof | bridge | ground | car          always ("none" = nobody there)
  people       "1".."6"                                     scene_type != none
  worst        mobile | limited | immobile                  roof / bridge / ground (not car)
  water_depth  none | shallow | mid | deep                  asked when scene_type != none;
                                                            graded only for car, roof, or a mobile person present
  water_motion standing | flowing                           scene_type != none and depth != none
  priority     P1..P4                                       always
"""
import json
import os

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
LIB_PATH = os.path.join(REPO, "calls", "scenes.json")

SETTINGS = ["roof", "bridge", "ground", "car"]          # Ben 24 Nov: "tree" removed from the study
SCENE_TYPES = ["none"] + SETTINGS
DEPTHS = ["none", "shallow", "mid", "deep"]
LEGACY_DEPTH = {"low": "shallow", "medium": "mid", "high": "deep"}
MOTIONS = ["standing", "flowing"]
WORST = ["mobile", "limited", "immobile"]
PRIORITIES = ["P1", "P2", "P3", "P4"]
PRIORITY_LABEL = {"P1": "Critical", "P2": "High", "P3": "Medium", "P4": "Low"}
DIRECTIONS = ["", "N", "NE", "E", "SE", "S", "SW", "W", "NW"]
DIR_EN = {"": (0.0, 0.0), "N": (0.0, 1.0), "NE": (0.7071, 0.7071), "E": (1.0, 0.0), "SE": (0.7071, -0.7071),
          "S": (0.0, -1.0), "SW": (-0.7071, -0.7071), "W": (-1.0, 0.0), "NW": (-0.7071, 0.7071)}
MAX_PEOPLE = 6
MAX_CARS = 6
PER_CAR = 4

# Water surface height above the ground (m) per setting and level.
#   ground: on a standing adult - shallow ankle, mid waist, deep neck
#   roof (8 m building, 2.2 m door): shallow covers the doorway, mid halfway up, deep near the top
#   bridge (deck 2.0 m, railing 1.1 m): shallow under the deck, mid lapping the deck, deep over the railing
#   car (roof 1.46 m, door handle ~0.85 m): shallow bottom of the tyres, mid door handle, deep over the roof
BUILDING_H = 8.0
DOOR_H = 2.2
DECK_H = 2.0
RAIL_H = 1.1
DEPTH_M = {
    "ground": {"none": 0.0, "shallow": 0.15, "mid": 1.00, "deep": 1.45},
    "roof":   {"none": 0.0, "shallow": 2.35, "mid": 4.00, "deep": 7.20},
    "bridge": {"none": 0.0, "shallow": 1.20, "mid": 2.05, "deep": DECK_H + RAIL_H + 0.25},
    "car":    {"none": 0.0, "shallow": 0.12, "mid": 0.85, "deep": 1.75},
}


def blank(sid="SC00"):
    return {"id": sid, "name": "", "setting": "ground", "mobile": 1, "limited": 0, "immobile": 0,
            "occupants": 0, "cars": 1, "depth": "shallow", "motion": "standing", "priority": "P3", "notes": "",
            "direction": "", "distance_m": 0, "text": ""}


# approximate radius of each scene's footprint (m), for overlap warnings in the editor
FOOTPRINT_M = {"ground": 12.0, "roof": 11.0, "bridge": 16.0, "car": 5.0}


def footprint(s):
    return FOOTPRINT_M[s["setting"]] + (1.5 * s["cars"] if s["setting"] == "car" else 0.0)


def clean(s):
    """Normalise one scene dict (types, ranges); returns a new dict."""
    b = blank(s.get("id", "SC00"))
    b.update({k: v for k, v in (s or {}).items() if k in b})
    b["name"] = str(b["name"] or "")
    b["notes"] = str(b["notes"] or "")
    b["text"] = str(b["text"] or "")
    d = str(b["direction"] or "").upper()
    b["direction"] = d if d in DIRECTIONS else ""
    b["distance_m"] = max(0.0, float(b["distance_m"] or 0.0)) if b["direction"] else 0.0
    if b["setting"] not in SETTINGS:
        b["setting"] = "ground"
    for k in ("mobile", "limited", "immobile", "occupants"):
        b[k] = max(0, min(MAX_PEOPLE, int((s or {}).get(k) or 0)))
    b["cars"] = max(1, min(MAX_CARS, int(b["cars"] or 1)))
    if b["setting"] == "car":
        b["mobile"] = b["limited"] = b["immobile"] = 0
        b["occupants"] = min(b["occupants"], b["cars"] * PER_CAR, MAX_PEOPLE)
    else:
        b["occupants"] = 0
    b["depth"] = LEGACY_DEPTH.get(b["depth"], b["depth"])
    if b["depth"] not in DEPTHS:
        b["depth"] = "none"
    if b["motion"] not in MOTIONS:
        b["motion"] = "standing"
    if b["priority"] not in PRIORITIES:
        b["priority"] = "P3"
    return b


def people(s):
    return s["occupants"] if s["setting"] == "car" else s["mobile"] + s["limited"] + s["immobile"]


def warnings(s):
    w = []
    n = s["mobile"] + s["limited"] + s["immobile"]
    if s["setting"] != "car" and n > MAX_PEOPLE:
        w.append(f"{n} people; at most {MAX_PEOPLE} per scene")
    if s["setting"] == "car" and s["occupants"] > s["cars"] * PER_CAR:
        w.append(f"{s['cars']} car(s) hold at most {s['cars'] * PER_CAR} occupants")
    if s["setting"] == "roof" and s["depth"] == "deep" and s["immobile"]:
        w.append("roof: immobile people lie on the roof (dry), the water is below")
    if not depth_graded(s) and s["depth"] != "none" and people(s):
        w.append("water depth will not be graded (no car, roof or mobile person to judge it against)")
    return w


def worst(s):
    if s["immobile"]:
        return "immobile"
    if s["limited"]:
        return "limited"
    if s["mobile"]:
        return "mobile"
    return None


def scene_type(s):
    return s["setting"] if people(s) > 0 else "none"


def depth_graded(s):
    return s["setting"] in ("car", "roof") or s["mobile"] > 0


def answer_key(s):
    """Graded fields for a scene (dict field -> correct value)."""
    s = clean(s)
    t = scene_type(s)
    key = {"scene_type": t, "priority": s["priority"]}
    if t == "none":
        return key
    key["people"] = str(people(s))
    if s["setting"] != "car":                   # car scenes do not ask the condition
        key["worst"] = worst(s)
    if depth_graded(s):
        key["water_depth"] = s["depth"]
    if s["depth"] != "none":
        key["water_motion"] = s["motion"]
    return key


def required_fields(f):
    """Fields the form asks for, given the participant's own answers."""
    need = ["scene_type", "priority"]
    t = f.get("scene_type")
    if t and t != "none":
        need += ["people", "water_depth"]
        if t != "car":
            need.append("worst")
        if f.get("water_depth") not in (None, "none"):
            need.append("water_motion")
    return need


def validate(f):
    """Report-form check (portal). None if fine, else a message."""
    allowed = {"scene_type": SCENE_TYPES, "people": [str(i) for i in range(1, MAX_PEOPLE + 1)],
               "worst": WORST, "water_depth": DEPTHS, "water_motion": MOTIONS, "priority": PRIORITIES}
    for k in required_fields(f):
        if f.get(k) not in allowed[k]:
            return f"Missing: {k.replace('_', ' ')}"
    return None


def scene_en(call, pin_e, pin_n):
    """Scene anchor (east, north) from the call pin, compass direction and distance."""
    d = str(call.get("direction") or "").upper()
    ux, uy = DIR_EN.get(d, (0.0, 0.0))
    r = float(call.get("distance_m") or 0.0) if d else 0.0
    return pin_e + ux * r, pin_n + uy * r


def load_library(path=LIB_PATH):
    try:
        d = json.load(open(path))
    except FileNotFoundError:
        return {}
    return {s["id"]: clean(s) for s in d.get("scenes", [])}


def spec_for(call, lib=None, prefer_copy=False):
    """The scene a call uses: the library entry if present, else the copy stored in the call.
    prefer_copy (grader): the copy stored with the run's call set wins, so a later edit of
    the library never changes the answer key of a run already flown."""
    if prefer_copy and isinstance(call.get("scene_spec"), dict):
        return clean(call["scene_spec"])
    lib = load_library() if lib is None else lib
    sid = call.get("scene")
    if sid and sid in lib:
        return lib[sid]
    if isinstance(call.get("scene_spec"), dict):
        return clean(call["scene_spec"])
    return None

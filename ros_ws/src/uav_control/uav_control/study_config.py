"""
Central study configuration (Ben, 18 Nov): one file, ~/UAV-Triage/study.json, holds
every major setting, so the future study-manager portal can read and edit them in
one place. Each program asks for its section:

    import study_config
    cfg = study_config.section("battery", legacy="battery.json")

A section missing from study.json falls back to its old per-domain file, so
nothing breaks while settings are being moved over.

Sections: session (participant / sequence / block / tau / call set - the active
block), displays (window -> monitor), agent (LLM and agent flight), battery
(model, drain_scale, thresholds), condition (damage model), camera (image,
night, spotlight), controls (gamepad feel), tasks (secondary-task schedule),
spawns (call arrivals).

session.json is now generated from study.json["session"] (the pilot, portal and
launcher still read session.json):  python3 study_config.py --sync
"""
import json
import os
import sys

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
PATH = os.environ.get("UAV_STUDY", os.path.join(REPO, "study.json"))


def load():
    try:
        with open(PATH) as f:
            return json.load(f)
    except FileNotFoundError:
        return {}


def section(name, legacy=None, default=None):
    """study.json[name]; else the legacy file (repo-relative); else default ({})."""
    d = load().get(name)
    if isinstance(d, dict):
        return d
    if legacy:
        try:
            with open(os.path.join(REPO, legacy)) as f:
                return json.load(f)
        except FileNotFoundError:
            pass
    return {} if default is None else default


def clean(d):
    """Drop documentation keys ('_...')."""
    return {k: v for k, v in d.items() if not k.startswith("_")}


def save(cfg):
    tmp = PATH + ".tmp"
    with open(tmp, "w") as f:
        json.dump(cfg, f, indent=2)
        f.write("\n")
    os.replace(tmp, PATH)


def set_session(sess):
    """Write the active block into study.json and regenerate session.json from it."""
    cfg = load()
    cfg["session"] = sess
    save(cfg)
    sync()


def sync():
    """session.json <- study.json["session"] (no-op if study.json has no session)."""
    s = load().get("session")
    if not isinstance(s, dict):
        return False
    out = dict(s)
    out["_generated"] = "Generated from study.json['session'] by study_config.py - edit study.json, not this file."
    with open(os.path.join(REPO, "session.json"), "w") as f:
        json.dump(out, f, indent=2)
        f.write("\n")
    return True


if __name__ == "__main__":
    if "--sync" in sys.argv:
        print("session.json regenerated from study.json" if sync() else "study.json has no session section")
    else:
        print(json.dumps(load(), indent=2))

#!/usr/bin/env python3
"""
Digital participant questionnaire (Ben 24 Nov): v2.0 of 18 Nov (Experiment Design chat,
build_questionnaire_v2.py), shown on the participant screen by the study manager.

    python3 tools/questionnaire.py --export        # -> ~/uav_dataset/questionnaire/questionnaire_blocks.csv
                                                   #    + questionnaire_participants.csv

Sections
  A  Background - once, before the practice (baseline) block. A5 expanded 24 Nov (Ben):
     gender, alcohol, marijuana/cannabis, other drugs or mind-altering substances
     (+ the v2.0 caffeine, nicotine, exercise, heart-rate medication rows).
  B  Workload - NASA-TLX, six subscales, 21 gradations (0-100 in steps of 5), raw/unweighted.
     Asked after EVERY block (incl. control).
  C  Trust - Hoffman et al. (2023) Trust Scale, 8 items, 1-5.          } skipped automatically
  D  Distrust - Jian et al. (2000) items 1-5, 1-7.                      } when the AI never took
  E  Takeover timing - 4 items, 1-5.                                    } control in the block
  F  Overall - after the last block. G  Feedback (free text, optional).

Every item may be skipped (null), as on paper. Storage: one JSON line per submitted
section in ~/uav_dataset/questionnaire/<participant>.jsonl (participant code only, no name),
with block, condition, tau, call set, run id, whether the AI took over (from the run's
events log), start/end time and the version.
"""
import csv
import glob
import json
import os
import sys
import time
from datetime import datetime

VERSION = "v2.0 (18 Nov 2026), digital 24 Nov 2026"
DATASET = os.path.expanduser(os.environ.get("UAV_DATASET", "~/uav_dataset"))
QDIR = os.path.join(DATASET, "questionnaire")
AI = "AI assistant"

AGREE5 = ["Strongly disagree", "Disagree", "Neutral", "Agree", "Strongly agree"]


def _l5(lo, hi):
    return {"type": "scale", "min": 1, "max": 5, "lo": lo, "hi": hi}


SECTIONS = {
    "A": {"title": "Section A – Background",
          "intro": "Please answer before the practice block. You may skip any question you do not want to answer.",
          "items": [
              {"id": "A1", "text": "How comfortable are you operating a simulator or playing a video game using a game controller?",
               **_l5("Not at all comfortable", "Very comfortable")},
              {"id": "A2", "text": "How much experience do you have operating UAVs (drones)?",
               **_l5("No experience", "Extensive experience")},
              {"id": "A3", "text": "How familiar are you with the Dearborn area?",
               **_l5("Not at all familiar", "Very familiar")},
              {"id": "A4", "text": "Age (years)", "type": "number", "min": 18, "max": 99},
              {"id": "A4b", "text": "Gender", "type": "choice",
               "options": ["Woman", "Man", "Non-binary", "Prefer to self-describe", "Prefer not to say"],
               "other": "Prefer to self-describe"},
              {"id": "A5", "text": "Before your visit today, have you had any of the following?", "type": "yesno",
               "rows": [["A5_caffeine", "Caffeine (e.g. coffee, tea, energy drinks)"],
                        ["A5_nicotine", "Nicotine (e.g. cigarettes, vaping)"],
                        ["A5_exercise", "Exercise"],
                        ["A5_medication", "Medication that can affect your heart rate"],
                        ["A5_alcohol", "Alcohol"],
                        ["A5_cannabis", "Marijuana / cannabis"],
                        ["A5_other_drugs", "Other drugs or mind-altering substances"]],
               "options": ["Yes", "No", "Prefer not to say"]},
          ]},
    "B": {"title": "Section B – Workload",
          "intro": "Think only about the block you just flew. Click one of the 21 marks on each scale.",
          "items": [
              {"id": "tlx_1", "label": "Mental Demand", "text": "How mentally demanding was the task?", "type": "tlx",
               "lo": "Very Low", "hi": "Very High"},
              {"id": "tlx_2", "label": "Physical Demand", "text": "How physically demanding was the task?", "type": "tlx",
               "lo": "Very Low", "hi": "Very High"},
              {"id": "tlx_3", "label": "Temporal Demand", "text": "How hurried or rushed was the pace of the task?",
               "type": "tlx", "lo": "Very Low", "hi": "Very High"},
              {"id": "tlx_4", "label": "Performance",
               "text": "How successful were you in accomplishing what you were asked to do?", "type": "tlx",
               "lo": "Perfect", "hi": "Failure"},
              {"id": "tlx_5", "label": "Effort",
               "text": "How hard did you have to work to accomplish your level of performance?", "type": "tlx",
               "lo": "Very Low", "hi": "Very High"},
              {"id": "tlx_6", "label": "Frustration",
               "text": "How insecure, discouraged, irritated, stressed, and annoyed were you?", "type": "tlx",
               "lo": "Very Low", "hi": "Very High"},
          ]},
    "C": {"title": "Section C – Trust",
          "intro": f"Think about the {AI} in the block you just flew.",
          "items": [{"id": f"tr_{i}", "text": t, "type": "agree5"} for i, t in enumerate([
              f"I am confident in the {AI}. I feel that it works well.",
              f"The outputs of the {AI} are very predictable.",
              f"The {AI} is very reliable. I can count on it to be correct all the time.",
              f"I feel safe that when I rely on the {AI} I will get the right answers.",
              f"The {AI} is efficient in that it works very quickly.",
              f"I am wary of the {AI}.",
              f"The {AI} can perform the task better than a novice human user.",
              f"I like using the {AI} for decision making."], 1)]},
    "D": {"title": "Section D – Distrust",
          "intro": "Rate each statement from 1 (not at all) to 7 (extremely).",
          "items": [{"id": f"dt_{i}", "text": t, "type": "scale", "min": 1, "max": 7, "lo": "Not at all",
                     "hi": "Extremely"} for i, t in enumerate([
              f"The {AI} is deceptive.",
              f"The {AI} behaves in an underhanded manner.",
              f"I am suspicious of the {AI}’s intent, action, or outputs.",
              f"I am wary of the {AI}.",
              f"The {AI}’s actions will have a harmful or injurious outcome."], 1)]},
    "E": {"title": "Section E – Takeover timing",
          "intro": f"Think about the moments when the {AI} took control of the drone.",
          "items": [{"id": f"ho_{i}", "text": t, "type": "agree5"} for i, t in enumerate([
              f"The {AI} took over at the appropriate time.",
              f"The {AI} took over too soon.",
              f"The {AI} took over too late.",
              f"The {AI} performed the task I would have performed."], 1)]},
    "F": {"title": "Section F – Overall",
          "intro": "Think about all of the blocks you flew today.",
          "items": [
              {"id": "F1", "text": "Which mode did you prefer overall?", "type": "choice",
               "options": ["Without the AI assistant", "With the AI assistant", "No difference"]},
              {"id": "F2", "text": "Which mode felt more mentally demanding overall?", "type": "choice",
               "options": ["Without the AI assistant", "With the AI assistant", "No difference"]},
              {"id": "F3", "text": "How likely are you to choose the AI-assisted mode for a similar task in the future?",
               **_l5("Very unlikely", "Very likely")},
          ]},
    "G": {"title": "Section G – Feedback and comments (optional)",
          "intro": "Please share any feedback or comments about the study, the simulator, the AI assistant, or anything else.",
          "items": [{"id": "G1", "text": "Comments", "type": "text"}]},
}
for _s in SECTIONS.values():
    for _it in _s["items"]:
        if _it.get("type") == "agree5":
            _it.update({"type": "scale", "min": 1, "max": 5, "lo": "Strongly disagree", "hi": "Strongly agree",
                        "mid": "Neutral"})

# pages shown to the participant
PAGES = {
    "pre": ["A"],                       # before the practice block
    "block_ai": ["B", "C", "D", "E"],   # after a block in which the AI took over at least once
    "block_noai": ["B"],                # after a block without any takeover (control, or none happened)
    "final": ["F", "G"],
}


def page(kind):
    return [dict(SECTIONS[k], id=k) for k in PAGES[kind]]


def ai_took_over(run_id):
    """True if the run's events log has at least one takeover."""
    if not run_id:
        return False
    try:
        with open(os.path.join(DATASET, f"events_{run_id}.jsonl")) as f:
            return any(str(json.loads(l).get("event", "")).startswith("Takeover tone") for l in f if l.strip())
    except Exception:
        return False


def _file(participant):
    os.makedirs(QDIR, exist_ok=True)
    safe = "".join(ch for ch in str(participant or "TEST") if ch.isalnum() or ch in "_-")
    return os.path.join(QDIR, f"{safe or 'TEST'}.jsonl")


def save(rec):
    rec = dict(rec, version=VERSION, saved=datetime.now().isoformat(timespec="seconds"), saved_t=time.time())
    with open(_file(rec.get("participant")), "a") as f:
        f.write(json.dumps(rec) + "\n")
    return rec


def done(participant):
    """What this participant has submitted: {'pre': bool, 'final': bool, 'blocks': {block: kind}}."""
    out = {"pre": False, "final": False, "blocks": {}}
    try:
        with open(_file(participant)) as f:
            for l in f:
                r = json.loads(l)
                if r.get("kind") == "pre":
                    out["pre"] = True
                elif r.get("kind") == "final":
                    out["final"] = True
                elif r.get("kind") in ("block_ai", "block_noai"):
                    out["blocks"][str(r.get("block"))] = r.get("kind")
    except FileNotFoundError:
        pass
    return out


def export():
    """Tidy CSVs for MATLAB: one row per participant x block; one row per participant (A, F, G)."""
    blocks, people = [], {}
    cols_b = ["participant", "block", "condition", "tau_s", "call_set", "run_id", "ai_took_over", "skipped_trust"] + \
             [it["id"] for k in "BCDE" for it in SECTIONS[k]["items"]] + ["seconds", "saved"]
    for p in sorted(glob.glob(os.path.join(QDIR, "*.jsonl"))):
        for l in open(p):
            r = json.loads(l)
            a = r.get("answers", {})
            if r.get("kind") in ("block_ai", "block_noai"):
                row = {c: a.get(c) for c in cols_b}
                row.update({k: r.get(k) for k in ("participant", "block", "condition", "tau_s", "call_set", "run_id",
                                                   "ai_took_over", "seconds", "saved")})
                row["skipped_trust"] = r.get("kind") == "block_noai"
                blocks.append(row)
            elif r.get("kind") in ("pre", "final"):
                people.setdefault(r.get("participant"), {"participant": r.get("participant")}).update(a)
    os.makedirs(QDIR, exist_ok=True)
    fb = os.path.join(QDIR, "questionnaire_blocks.csv")
    with open(fb, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols_b)
        w.writeheader()
        w.writerows(blocks)
    cols_p = sorted({k for v in people.values() for k in v}, key=lambda k: (k != "participant", k))
    fp = os.path.join(QDIR, "questionnaire_participants.csv")
    with open(fp, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols_p or ["participant"])
        w.writeheader()
        w.writerows(people.values())
    return fb, fp, len(blocks), len(people)


if __name__ == "__main__":
    if "--export" in sys.argv:
        fb, fp, nb, npp = export()
        print(f"{nb} block rows -> {fb}\n{npp} participants -> {fp}")
    else:
        print(json.dumps(PAGES, indent=1))

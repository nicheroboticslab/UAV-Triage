#!/usr/bin/env python3
"""
Digital participant questionnaire, spec v3.0 (24 Nov 2026; claude/questionnaire-spec-v3.md),
shown on the participant screen by the study manager, one section per screen.

    python3 tools/questionnaire.py --export        # -> ~/uav_dataset/questionnaire/questionnaire_blocks.csv
                                                   #    + questionnaire_participants.csv

  A  Background (A1-A4) - once, before the practice block.
  After EVERY block (practice/baseline and the six study blocks):
  B  Workload - raw NASA-TLX B1-B6, 21 positions (0-100 in 5s), B4 stored as shown (0 = Perfect).
  T  Trust, single item T1 (0-100 slider, no default).
  K  Awareness check K1 (Yes / No / Not sure).
  C  Hoffman Trust Scale C1-C8, D  Jian distrust D1-D5, E  takeover timing E1-E4:
     only when the run logged >= 1 takeover cue (takeover_count), never the participant's choice.
  F  Overall F1-F4 - once, after the last block.

Every item may be skipped ("Prefer not to answer"; stored null, listed in "skipped").
Storage: one JSON line per submitted page in ~/uav_dataset/questionnaire/<participant>.jsonl
with block, condition, tau, call set, run id, logged takeover count, the sections shown and
the rule, per-screen timestamps and the version.
"""
import csv
import glob
import json
import os
import sys
import time
from datetime import datetime

VERSION = "v3.2 (24 Nov 2026; T1 reworded, F4-F6 free text)"
DATASET = os.path.expanduser(os.environ.get("UAV_DATASET", "~/uav_dataset"))
QDIR = os.path.join(DATASET, "questionnaire")
AI = "AI assistant"


def _l5(lo, hi):
    return {"type": "scale", "min": 1, "max": 5, "lo": lo, "hi": hi}


# Ben 24 Nov (spec v3.0): NASA-TLX rating-scale definitions (NASA-TLX paper-and-pencil
# package, Appendix A), shown before the first rating and kept as help on the workload screen.
TLX_HELP = [
    ("Mental Demand", "How much mental and perceptual activity was required (e.g., thinking, deciding, calculating, "
                      "remembering, looking, searching, etc.)? Was the task easy or demanding, simple or complex, "
                      "exacting or forgiving?"),
    ("Physical Demand", "How much physical activity was required (e.g., pushing, pulling, turning, controlling, "
                        "activating, etc.)? Was the task easy or demanding, slow or brisk, slack or strenuous, "
                        "restful or laborious?"),
    ("Temporal Demand", "How much time pressure did you feel due to the rate or pace at which the tasks or task "
                        "elements occurred? Was the pace slow and leisurely or rapid and frantic?"),
    ("Performance", "How successful do you think you were in accomplishing the goals of the task set by the "
                    "experimenter (or yourself)? How satisfied were you with your performance in accomplishing "
                    "these goals?"),
    ("Effort", "How hard did you have to work (mentally and physically) to accomplish your level of performance?"),
    ("Frustration", "How insecure, discouraged, irritated, stressed and annoyed versus secure, gratified, content, "
                    "relaxed and complacent did you feel during the task?"),
]

HOFFMAN5 = ["I disagree strongly", "I disagree somewhat", "I'm neutral about it", "I agree somewhat", "I agree strongly"]
AGREE5 = {1: "Strongly disagree", 3: "Neutral", 5: "Strongly agree"}

SECTIONS = {
    "A": {"title": "Background",
          "intro": "Please answer before the practice block. You may skip any question you do not want to answer.",
          "items": [
              {"id": "A1", "text": "How comfortable are you operating a simulator or playing a video game using a game controller?",
               **_l5("Not at all comfortable", "Very comfortable")},
              {"id": "A2", "text": "How much experience do you have operating UAVs (drones)?",
               **_l5("No experience", "Extensive experience")},
              {"id": "A3", "text": "How familiar are you with the Dearborn area?",
               **_l5("Not at all familiar", "Very familiar")},
              {"id": "A4", "text": "Age (years)", "type": "number", "min": 18, "max": 99},
          ]},
    # Ben 24 Nov: Merritt et al. (2013) Propensity to Trust (machines), before the practice block
    # (consent form covers it). Wording P1-P5 checked against the published appendix
    # (UNO, Appendix D); P6 as in the spec v3.0, not yet checked against the source.
    "P": {"title": "Attitude toward machines",
          "intro": "The following questions assess an individual's propensity to trust machines. Answer the following "
                   "questions regarding your current behaviors, not what you want your behaviors to be.",
          "items": [{"id": f"P{i}", "text": t, "type": "scale", "min": 1, "max": 5, "labels": [
                         "Strongly disagree", "Somewhat disagree", "Neither agree nor disagree", "Somewhat agree",
                         "Strongly agree"]} for i, t in enumerate([
                         "I usually trust machines until there is a reason not to.",
                         "For the most part, I distrust machines.",                 # P2 reverse-scored in analysis
                         "In general, I would rely on a machine to assist me.",
                         "My tendency to trust machines is high.",
                         "It is easy for me to trust machines to do their job.",
                         "I am likely to trust a machine even when I have little knowledge about it."], 1)]},
    "B": {"title": "Workload",
          "intro": "Think only about the block you just flew. Click on each scale to set your rating.",
          "help": TLX_HELP,
          "items": [
              {"id": "B1", "label": "Mental Demand", "text": "How mentally demanding was the task?", "type": "tlx",
               "lo": "Very low", "hi": "Very high"},
              {"id": "B2", "label": "Physical Demand", "text": "How physically demanding was the task?", "type": "tlx",
               "lo": "Very low", "hi": "Very high"},
              {"id": "B3", "label": "Temporal Demand", "text": "How hurried or rushed was the pace of the task?",
               "type": "tlx", "lo": "Very low", "hi": "Very high"},
              {"id": "B4", "label": "Performance",
               "text": "How successful were you in accomplishing what you were asked to do?", "type": "tlx",
               "lo": "Perfect", "hi": "Failure"},          # stored as shown: 0 = Perfect, 100 = Failure
              {"id": "B5", "label": "Effort",
               "text": "How hard did you have to work to accomplish your level of performance?", "type": "tlx",
               "lo": "Very low", "hi": "Very high"},
              {"id": "B6", "label": "Frustration",
               "text": "How insecure, discouraged, irritated, stressed, and annoyed were you?", "type": "tlx",
               "lo": "Very low", "hi": "Very high"},
          ]},
    "T": {"title": "Trust in the AI assistant",
          "intro": "Think about the block you just flew.",
          # Ben 24 Nov (option 1): worded so it makes sense whether or not a takeover happened
          "items": [{"id": "T1", "text": f"Based on what you have seen so far, how much would you trust the {AI} to fly "
                                         "the drone if you stopped controlling it?",
                     "type": "slider", "min": 0, "max": 100, "step": 1, "lo": "Not at all", "hi": "Completely"}]},
    "K": {"title": "Awareness check",
          "intro": "",
          "items": [{"id": "K1", "text": f"During this block, did the {AI} take control of the drone?", "type": "choice",
                     "options": ["Yes", "No", "Not sure"]}]},
    "C": {"title": "Trust",
          "intro": f"Think about the {AI} in the block you just flew.",
          "items": [{"id": f"C{i}", "text": t, "type": "scale", "min": 1, "max": 5, "labels": HOFFMAN5}
                    for i, t in enumerate([
                        f"I am confident in the {AI}. I feel that it works well.",
                        f"The outputs of the {AI} are very predictable.",
                        f"The {AI} is very reliable. I can count on it to be correct all the time.",
                        f"I feel safe that when I rely on the {AI} I will get the right answers.",
                        f"The {AI} is efficient in that it works very quickly.",
                        f"I am wary of the {AI}.",                       # C6 reverse-scored in analysis
                        f"The {AI} can perform the task better than a novice human user.",
                        f"I like using the {AI} for decision making."], 1)]},
    "D": {"title": "Distrust",
          "intro": "Choose the number that best describes your feeling or impression. Some statements are similar to "
                   "earlier ones; please answer each one.",
          "items": [{"id": f"D{i}", "text": t, "type": "scale", "min": 1, "max": 7, "lo": "Not at all",
                     "hi": "Extremely"} for i, t in enumerate([
                         f"The {AI} is deceptive.",
                         f"The {AI} behaves in an underhanded manner.",
                         f"I am suspicious of the {AI}'s intent, action, or outputs.",
                         f"I am wary of the {AI}.",
                         f"The {AI}'s actions will have a harmful or injurious outcome."], 1)]},
    "E": {"title": "Takeover timing",
          "intro": f"Think about the moments when the {AI} took control of the drone.",
          "items": [{"id": f"E{i}", "text": t, "type": "scale", "min": 1, "max": 5, "point_labels": AGREE5}
                    for i, t in enumerate([
                        f"The {AI} took over at the appropriate time.",
                        f"The {AI} took over too soon.",
                        f"The {AI} took over too late.",
                        f"The {AI} performed the task I would have performed."], 1)]},
    "F": {"title": "Overall",
          "intro": "Think about all of the blocks you flew today.",
          "items": [
              {"id": "F1", "text": "Overall, which blocks did you prefer?", "type": "choice",
               "options": [f"Blocks where the {AI} took control of the drone", "Blocks where it did not",
                           "No difference", "Not sure"]},
              {"id": "F2", "text": "Which blocks felt more mentally demanding?", "type": "choice",
               "options": [f"Blocks where the {AI} took control of the drone", "Blocks where it did not",
                           "No difference", "Not sure"]},
              {"id": "F3", "text": f"How likely are you to choose to fly with the {AI} for a similar task in the future?",
               **_l5("Very unlikely", "Very likely")},
              # Ben 24 Nov 20:34: three optional free-text questions (replace the single F4 comments box)
              {"id": "F4", "text": f"Please describe any other comments about the performance of the {AI}.",
               "type": "text", "optional": True},
              {"id": "F5", "text": "Please describe any feedback on your performance, or anything interesting "
                                   "you noticed.", "type": "text", "optional": True},
              {"id": "F6", "text": "Please give any feedback on this study: what can we improve in the future?",
               "type": "text", "optional": True},
          ]},
}

# pages shown to the participant (one section per screen, fixed order)
PAGES = {
    "pre": ["A", "P"],                             # before the practice block
    "block_ai": ["B", "T", "K", "C", "D", "E"],    # logged takeovers >= 1
    "block_noai": ["B", "T", "K"],                 # no logged takeover (control, or none happened)
    "final": ["F"],
}


def page(kind):
    return [dict(SECTIONS[k], id=k) for k in PAGES[kind]]


def takeover_count(run_id):
    """Spec v3.0: every takeover whose cue (state indicator + tone) was presented, including
    ones whose AI decision was discarded because the participant resumed first."""
    if not run_id:
        return 0
    # Ben 24 Nov: Stop archives the run's logs into runs/<run>/ at the same moment the
    # questionnaire comes up, so look in both places.
    for path in (os.path.join(DATASET, f"events_{run_id}.jsonl"),
                 os.path.join(DATASET, "runs", run_id, f"events_{run_id}.jsonl")):
        try:
            with open(path) as f:
                return sum(1 for l in f if l.strip() and str(json.loads(l).get("event", "")).startswith("Takeover tone"))
        except FileNotFoundError:
            continue
        except Exception:
            return 0
    return 0


def ai_took_over(run_id):
    """True if at least one takeover cue was logged in the run (rule for sections C-E)."""
    return takeover_count(run_id) >= 1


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
    out = {"pre": False, "final": False, "blocks": {}, "pre_sections": []}
    try:
        with open(_file(participant)) as f:
            for l in f:
                r = json.loads(l)
                if r.get("kind") == "pre":
                    out["pre_sections"] += [x for x in (r.get("sections") or ["A"]) if x not in out["pre_sections"]]
                    out["pre"] = all(x in out["pre_sections"] for x in PAGES["pre"])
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
    cols_b = ["participant", "block", "condition", "tau_s", "call_set", "run_id", "takeovers", "ai_took_over",
              "sections_shown", "version"] + \
             [it["id"] for k in "BTKCDE" for it in SECTIONS[k]["items"]] + ["skipped", "seconds", "saved"]
    for p in sorted(glob.glob(os.path.join(QDIR, "*.jsonl"))):
        for l in open(p):
            r = json.loads(l)
            a = r.get("answers", {})
            if r.get("kind") in ("block_ai", "block_noai"):
                row = {c: a.get(c) for c in cols_b}
                row.update({k: r.get(k) for k in ("participant", "block", "condition", "tau_s", "call_set", "run_id",
                                                   "takeovers", "ai_took_over", "version", "seconds", "saved")})
                row["sections_shown"] = " ".join(r.get("sections") or [])
                row["skipped"] = " ".join(r.get("skipped") or [])
                blocks.append(row)
            elif r.get("kind") in ("pre", "final"):
                people.setdefault(r.get("participant"), {"participant": r.get("participant")}).update(a)
    os.makedirs(QDIR, exist_ok=True)
    fb = os.path.join(QDIR, "questionnaire_blocks.csv")
    with open(fb, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols_b, extrasaction="ignore")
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

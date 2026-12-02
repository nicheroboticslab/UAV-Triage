#!/usr/bin/env python3
"""
Frozen-build check (main study, blocking action 5). Run by run_config_a.sh before
every block; also recorded in each run's archive.json by archive_run.py.

    python3 tools/check_build.py            # exit 0 = frozen, 1 = not frozen (prints why)
    python3 tools/check_build.py --json     # status as JSON

"Frozen" means:
  1. no uncommitted changes in tracked files (git status --porcelain, untracked ignored),
  2. HEAD carries the tag named in FREEZE.json,
  3. every file listed in FREEZE.json (worlds, call sets, answer key, tasks, configs)
     has the sha256 recorded there - worlds/*.sdf are build products and may be
     git-ignored, so they are hashed, not trusted to git.
FREEZE.json is written by tools/freeze_build.py.
"""
import hashlib
import json
import os
import subprocess
import sys

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
FREEZE = os.path.join(REPO, "FREEZE.json")
PER_BLOCK = {"session.json"}          # rewritten before every block by session_setup.py


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def git(*a, raw=False):
    try:
        out = subprocess.run(["git", "-C", REPO, *a], capture_output=True, text=True, timeout=10).stdout
        return out if raw else out.strip()
    except Exception:
        return ""


def status(call_set=None):
    st = {"commit": git("rev-parse", "HEAD"), "describe": git("describe", "--tags", "--always", "--dirty"),
          "dirty_files": [l[3:] for l in git("status", "--porcelain", "--untracked-files=no", raw=True).splitlines()
                          if l and l[3:] not in PER_BLOCK],
          "freeze": None, "mismatch": [], "frozen": False}
    if not os.path.exists(FREEZE):
        st["mismatch"].append("no FREEZE.json (run tools/freeze_build.py)")
        return st
    fz = json.load(open(FREEZE))
    st["freeze"] = {k: fz.get(k) for k in ("tag", "frozen_at")}
    if fz.get("tag") and fz["tag"] not in git("tag", "--points-at", "HEAD").split():
        st["mismatch"].append(f"HEAD is not tagged {fz['tag']} (git tag -a {fz['tag']} after committing FREEZE.json)")
    for rel, h in sorted(fz.get("files", {}).items()):
        p = os.path.join(REPO, rel)
        if not os.path.exists(p):
            st["mismatch"].append(f"missing: {rel}")
        elif sha(p) != h:
            st["mismatch"].append(f"changed: {rel}")
    if call_set:
        st["call_set"] = call_set
        st["world_sha256"] = sha(os.path.join(REPO, "worlds", f"egle_{call_set}.sdf")) \
            if os.path.exists(os.path.join(REPO, "worlds", f"egle_{call_set}.sdf")) else None
    st["frozen"] = not st["dirty_files"] and not st["mismatch"]
    return st


def main():
    try:
        cs = json.load(open(os.path.join(REPO, "session.json")))["block"].get("call_set")
    except Exception:
        cs = None
    st = status(cs)
    if "--json" in sys.argv:
        print(json.dumps(st, indent=1))
    else:
        print(f"Build {st['describe']} ({st['commit'][:10]}): " + ("FROZEN" if st["frozen"] else "NOT FROZEN"))
        for f in st["dirty_files"]:
            print(f"  uncommitted: {f}")
        for m in st["mismatch"]:
            print(f"  {m}")
    sys.exit(0 if st["frozen"] else 1)


if __name__ == "__main__":
    main()

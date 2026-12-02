#!/usr/bin/env python3
"""
Make sure the study LLM runs on the GPU before a block starts (Ben 24 Nov).

    python3 tools/ensure_gpu.py          # used by tools/launch_stack.sh
    python3 tools/ensure_gpu.py --check  # report only, no fix

After a sleep or reboot, Ollama can silently fall back to the CPU (nvidia_uvm), and
every AI query then times out. This script loads the model with the study's own
settings (agent.json "llm": model, num_ctx), asks Ollama where it is loaded
(/api/ps), and if it is not 100% on the GPU runs the known fix:
    sudo systemctl stop ollama; sudo rmmod nvidia_uvm; sudo modprobe nvidia_uvm; sudo systemctl start ollama
then checks again. sudo asks for the password in the launcher window (unless a
sudoers rule allows these commands without one). Exit 1 = still not on the GPU and
the operator chose not to continue.
"""
import json
import os
import subprocess
import sys
import time
import urllib.request

REPO = os.path.expanduser(os.environ.get("UAV_REPO", "~/UAV-Triage"))
URL = "http://localhost:11434"
sys.path.insert(0, os.path.join(REPO, "ros_ws", "src", "uav_control", "uav_control"))


def llm_cfg():
    cfg = {"model": "llama3", "num_ctx": 0, "keep_alive": None}
    try:
        from agent_planner import load_config
        cfg.update(load_config().get("llm") or {})
    except Exception as e:
        print(f"[GPU] could not read agent.json llm settings ({e}); using llama3 defaults")
    return cfg


def call(path, body=None, timeout=10):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(URL + path, data=data, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode())


def server_up(wait_s=0):
    end = time.time() + wait_s
    while True:
        try:
            call("/api/version", timeout=2)
            return True
        except Exception:
            if time.time() >= end:
                return False
            time.sleep(1)


def where(cfg):
    """Load the model the way the pilot script does; return the % of it in GPU memory."""
    opts = {"temperature": 0.0, "seed": 42, "num_predict": 1}
    if int(cfg.get("num_ctx") or 0) > 0:
        opts["num_ctx"] = int(cfg["num_ctx"])
    call("/api/generate", {"model": cfg["model"], "prompt": "Reply with {}", "stream": False,
                           "options": opts, "keep_alive": cfg.get("keep_alive") or "30m"}, timeout=300)
    for m in call("/api/ps").get("models", []):
        if m.get("name", "").split(":")[0] == str(cfg["model"]).split(":")[0]:
            return 100.0 * (m.get("size_vram") or 0) / max(1, m.get("size") or 1), m.get("context_length")
    return 0.0, None


def alert(msg):
    """Ben 24 Nov: pop-up so the problem is seen even with the launcher window hidden:
    a desktop notification, a dialog box, and the Launcher window brought to the front."""
    for argv in (["notify-send", "-u", "critical", "-a", "UAV study", "UAV study: LLM on CPU", msg],
                 ["zenity", "--warning", "--title=UAV study: LLM not on the GPU", "--width=420", f"--text={msg}"],
                 ["wmctrl", "-a", "Launcher"]):
        try:
            subprocess.Popen(argv, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        except FileNotFoundError:
            pass


def fix():
    print("[GPU] Reloading nvidia_uvm and restarting Ollama (sudo may ask for your password) ...")
    for cmd in (["systemctl", "stop", "ollama"], ["rmmod", "nvidia_uvm"],
                ["modprobe", "nvidia_uvm"], ["systemctl", "start", "ollama"]):
        r = subprocess.run(["sudo"] + cmd)
        if r.returncode != 0 and cmd[0] != "rmmod":       # rmmod fails harmlessly if not loaded
            print(f"[GPU] 'sudo {' '.join(cmd)}' failed (exit {r.returncode})")
    return server_up(30)


def main():
    cfg = llm_cfg()
    if not server_up(5):
        print("[GPU] Ollama is not running: starting it ...")
        subprocess.run(["sudo", "systemctl", "start", "ollama"])
        if not server_up(30):
            print("[GPU] Ollama did not start.")
    try:
        pct, ctx = where(cfg)
    except Exception as e:
        pct, ctx = 0.0, None
        print(f"[GPU] model check failed: {e}")
    print(f"[GPU] {cfg['model']}: {pct:.0f}% GPU, context {ctx}")
    if pct >= 99.5 or "--check" in sys.argv:
        return 0
    alert(f"{cfg['model']} is on the CPU ({pct:.0f}% GPU): AI queries would time out.\n\n"
          "Look at the Launcher terminal: it is fixing this and may ask for your sudo password.")
    if fix():
        try:
            pct, ctx = where(cfg)
        except Exception as e:
            print(f"[GPU] model check failed: {e}")
        print(f"[GPU] after fix: {cfg['model']}: {pct:.0f}% GPU, context {ctx}")
        if pct >= 99.5:
            return 0
    print("[GPU] The model is NOT on the GPU: AI queries will likely time out.")
    alert("The automatic fix did not work: the LLM is still not on the GPU.\n\n"
          "Look at the Launcher terminal: continue anyway (y) or stop the launch.")
    try:
        ans = input("Continue anyway? (y/N) ").strip().lower()
    except EOFError:
        ans = ""
    return 0 if ans == "y" else 1


if __name__ == "__main__":
    sys.exit(main())

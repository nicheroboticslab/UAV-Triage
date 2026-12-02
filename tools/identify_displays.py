#!/usr/bin/env python3
"""
Show the Ubuntu display number (big) and connector on every screen for a few seconds
(Ben 23 Nov), to check the numbering against Settings > Displays.

    python3 tools/identify_displays.py          # all screens, 6 s
"""
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def show(n, conn, model, x, y, w, h, secs):
    os.environ["SDL_VIDEO_WINDOW_POS"] = f"{x},{y}"
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
    import pygame
    pygame.display.init()
    pygame.font.init()
    s = pygame.display.set_mode((w, h), pygame.NOFRAME)
    pygame.display.set_caption(f"Display {n}")
    big = pygame.font.SysFont("dejavusans", h // 2, bold=True)
    small = pygame.font.SysFont("dejavusans", max(18, h // 20))
    end = time.time() + secs
    placed = []

    def place():
        # Ben 24 Nov: GNOME ignored the requested position for some windows (1 and 3 both
        # appeared on monitor 3), so move each window explicitly and keep it on top.
        title = f"Display {n}"
        for cmd in (["wmctrl", "-r", title, "-e", f"0,{x},{y},{w},{h}"], ["wmctrl", "-r", title, "-b", "add,above"]):
            try:
                subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=3)
            except Exception:
                pass
        try:
            ids = subprocess.run(["xdotool", "search", "--name", f"^{title}$"], capture_output=True, text=True,
                                 timeout=3).stdout.split()
            for wid in ids:
                subprocess.run(["xdotool", "windowmove", wid, str(x), str(y)], stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL, timeout=3)
        except Exception:
            pass
    t0 = time.time()
    while time.time() < end:
        for k, at in enumerate((0.3, 1.0, 2.0)):
            if k not in placed and time.time() - t0 >= at:
                placed.append(k)
                place()
        for ev in pygame.event.get():
            if ev.type in (pygame.QUIT, pygame.KEYDOWN, pygame.MOUSEBUTTONDOWN):
                end = 0
        s.fill((20, 40, 70))
        t = big.render(str(n), True, (255, 255, 255))
        s.blit(t, t.get_rect(center=(w // 2, h // 2 - h // 12)))
        u = small.render(f"{conn}  {model}", True, (200, 220, 240))
        s.blit(u, u.get_rect(center=(w // 2, h - h // 6)))
        pygame.display.flip()
        time.sleep(0.05)


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--one":
        n, conn, model, x, y, w, h, secs = sys.argv[2:10]
        show(int(n), conn, model, int(x), int(y), int(w), int(h), float(secs))
        return
    import display_info
    procs = []
    for m in display_info.monitors():
        procs.append(subprocess.Popen([sys.executable, os.path.abspath(__file__), "--one", str(m["ubuntu_n"]),
                                       m["connector"], m["model"] or "-", str(m["x"]), str(m["y"]),
                                       str(m["w"]), str(m["h"]), "6"]))
    for p in procs:
        p.wait()


if __name__ == "__main__":
    main()

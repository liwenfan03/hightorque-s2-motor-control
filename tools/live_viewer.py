#!/usr/bin/env python3
"""Live window of the s2_tool runs (Tkinter, Python standard library only).

DISPLAY ONLY: the control loop is C++ (s2_tool).  s2_tool serves the data of the running run on
http://127.0.0.1:<port>/data (include/hts2/live.hpp) and starts this window by itself (--live window, the
default).  The window polls every 100 ms and shows, per motor:
  - the command being sent: mode, its parameters (position, velocity, acceleration, torque, kp, kd,
    current / voltage; "<=" marks a limit, not a setpoint), the measured send and reply rate (Hz)
  - the measured state: angle, angle - command, velocity, acceleration, torque
  - plots of angle, velocity, acceleration (estimated from the measured velocity) and torque
    (solid = measured, dashed = command; grey = exit: brake / stop)
  - at the end: stop reason, link PASS / WARN / FAIL and the full report.
The window stays open between runs: the next s2_tool run shows up in it by itself.

    python3 tools/live_viewer.py [--port 8765]
"""

import argparse
import bisect
import json
import math
import os
import sys
import time
import tkinter as tk
import tkinter.font as tkfont
import urllib.error
import urllib.request

NAN = float("nan")
COLORS = ["#257de0", "#f47230", "#2a9d5c", "#9b59b6"]
INK, INK2, GRID, BASE = "#191919", "#666666", "#e4e4e4", "#b8b8b8"
SURFACE, PAGE, EXIT = "#ffffff", "#f3f3f3", "#ececec"
C_RUN, C_OK, C_WARN, C_CRIT = "#257de0", "#1f8a4c", "#b07800", "#dc3c3d"

# key of the measured series, key of the command series (None: no command), title, minimum y span
# drawn as a 2 x 2 grid in this order: angle | torque / velocity | acceleration
PANELS = [
    ("a", "ca", "angle (deg)", 1.0),
    ("q", "cq", "torque (Nm)", 0.05),
    ("v", "cv", "velocity (deg/s)", 5.0),
    ("acc", None, "acceleration (deg/s², estimated from the measured velocity)", 50.0),
]
ACC_K = 5  # acceleration: difference of two 5-sample velocity means (+-10 ms at 500 Hz)
PL, PR, PT, PB = 72, 14, 22, 20  # plot margins (px)


def num(x):
    return NAN if x is None else float(x)


def finite(x):
    return x is not None and x == x and not math.isinf(x)


def f(x, d):
    return "–" if not finite(x) else f"{x:.{d}f}"


def nice(span):
    if not span > 0:
        return 1.0
    raw = span / 4
    mag = 10 ** math.floor(math.log10(raw))
    r = raw / mag
    return (1 if r < 1.5 else 2 if r < 3 else 5 if r < 7 else 10) * mag


def tick_text(v, step):
    d = max(0, math.ceil(-math.log10(step) - 1e-9))
    s = f"{v:.{d}f}"
    return s[1:] if s.startswith("-") and float(s) == 0 else s


def freq_color(hz, set_hz, late=0):
    if not finite(hz) or not set_hz:
        return INK2
    r = hz / set_hz
    if r < 0.95:
        return C_CRIT
    if r < 0.99 or late:
        return C_WARN
    return C_OK


def tiles(j, stale, motors):
    """The three big tiles (status, loop frequency, link), each (value, color, sub line)."""
    dash = ("\u2013", INK2, "")
    if j is None:
        return ("WAITING", INK2, "for s2_tool ..."), dash, dash
    fin = j.get("final")
    set_hz = j.get("rate") or 0.0
    live = j["running"] and not stale
    # status
    if j["ended"]:
        if j["error"]:
            st = ("ERROR", C_CRIT, j["error"])
        elif j["stop"] in ("done", "reached"):
            st = ("FINISHED", C_OK, f"{j['stop']} after {fin['seconds']:.2f} s" if fin else j["stop"])
        else:
            st = ("STOPPED EARLY", C_CRIT, j["stop"])
    elif j["running"] and stale:
        st = ("CONNECTION LOST", C_WARN, "s2_tool exited before the final report arrived: see the terminal")
    elif j["running"]:
        exiting = any(m.ph and m.ph[-1] != 0 for m in motors)
        if exiting:
            st = ("STOPPING", C_RUN, "exit: brake \u2192 stop")
        else:
            st = ("RUNNING", C_RUN, f"t = {j['t']:.2f} s" + (f" of up to {j['duration']:.1f} s" if 0 < j["duration"] < 1e5 else ""))
    else:
        st = ("WAITING", INK2, "for the run to start")
    # loop frequency
    if fin and finite(num(fin.get("loop_hz"))):
        hz = fin["loop_hz"]
        fq = (f"{hz:.1f} Hz", freq_color(hz, set_hz, fin["late"]),
              f"average over {fin['ticks']} ticks (set {set_hz:.0f} Hz) \u00b7 late sends {fin['late']} \u00b7 max delay {fin['max_delay_us']:.0f} \u00b5s")
    elif live and motors and any(finite(m.tx_hz) for m in motors):
        hz = min(m.tx_hz for m in motors if finite(m.tx_hz))
        fq = (f"{hz:.1f} Hz", freq_color(hz, set_hz),
              f"sent, last 1 s (set {set_hz:.0f} Hz) \u00b7 replies " + " / ".join(f(m.rx_hz, 1) for m in motors) + " Hz")
    else:
        fq = (f"set {set_hz:.0f} Hz", INK2, "") if set_hz else dash
    # link (loss)
    if fin:
        grade = (j["link"] or "?").split(" ")[0]
        col = {"PASS": C_OK, "WARN": C_WARN}.get(grade, C_CRIT)
        parts = []
        for m in fin["motors"]:
            t = f"ID {m['id']}: lost {m['lost']}"
            if m["lost_start"]:
                t += f" ({m['lost_start']} at the start)"
            t += f", {m['loss_pct']:.3f} %, exit {m['lost_exit']}, latency p99 {num(m['p99']) / 1000:.2f} ms"
            parts.append(t)
        lk = (grade, col, "\n".join(parts))
    elif live and motors:
        missing = sum(max(0, m.sent - m.rx - 2) for m in motors)  # up to 2 requests are in flight
        sub = "sent \u2212 replies " + " / ".join(str(m.sent - m.rx) for m in motors) + " (1-2 = in flight) \u00b7 PASS / WARN / FAIL after the run"
        lk = ("no loss so far", C_RUN, sub) if missing == 0 else (f"\u2248 {missing} missing", C_WARN, sub)
    elif j["running"] and stale:
        lk = ("unknown", C_WARN, "the final link result is in the terminal")
    else:
        lk = dash
    return st, fq, lk


class Tile:
    def __init__(self, parent, caption, fonts):
        cap_f, val_f, sub_f = fonts
        self.fr = tk.Frame(parent, bg=SURFACE, highlightthickness=2, highlightbackground=GRID, padx=14, pady=6)
        tk.Label(self.fr, text=caption, font=cap_f, bg=SURFACE, fg=INK2, anchor="w").pack(fill="x")
        self.val = tk.Label(self.fr, text="\u2013", font=val_f, bg=SURFACE, fg=INK2, anchor="w")
        self.val.pack(fill="x")
        self.sub = tk.Label(self.fr, text="", font=sub_f, bg=SURFACE, fg=INK2, anchor="w", justify="left")
        self.sub.pack(fill="x")

    def set(self, value, color, sub):
        self.val.configure(text=value, fg=color)
        self.sub.configure(text=sub, wraplength=max(200, self.fr.winfo_width() - 30))
        self.fr.configure(highlightbackground=color if color != INK2 else GRID)


class Motor:
    def __init__(self, mid):
        self.id = mid
        self.t, self.a, self.v, self.q = [], [], [], []
        self.ca, self.cv, self.cq, self.ph = [], [], [], []
        self.acc = []
        self.sent = self.rx = 0
        self.gap = NAN
        self.tx_hz = self.rx_hz = NAN
        self.cmd = None

    def add(self, s):
        self.sent, self.rx = s["sent"], s["rx"]
        self.gap = num(s.get("gap_ms"))
        self.tx_hz, self.rx_hz = num(s.get("tx_hz")), num(s.get("rx_hz"))
        self.cmd = s.get("cmd")
        for p in s["pts"]:
            self.t.append(p[0])
            self.a.append(num(p[1]))
            self.v.append(num(p[2]))
            self.q.append(num(p[3]))
            self.ca.append(num(p[4]))
            self.cv.append(num(p[5]))
            self.cq.append(num(p[6]))
            self.ph.append(p[7])
        update_acc(self)


def update_acc(m):
    """Acceleration of every sample that has ACC_K samples on both sides (NaN across a phase change)."""
    t, v, ph, K = m.t, m.v, m.ph, ACC_K
    n = len(t)
    j = len(m.acc)
    while j < n:
        if j < K:
            m.acc.append(NAN)
        elif j + K >= n:
            break
        elif ph[j - K] != ph[j + K]:
            m.acc.append(NAN)
        else:
            dt = (sum(t[j + 1:j + K + 1]) - sum(t[j - K:j])) / K
            dv = (sum(v[j + 1:j + K + 1]) - sum(v[j - K:j])) / K  # NaN if a velocity is missing
            m.acc.append(dv / dt if dt > 0 else NAN)
        j += 1


def segments(T, V, i0, i1, sx, sy, width):
    """Canvas coordinates of the series in [i0, i1), split at missing values; dense parts become one
    min / max column per pixel."""
    segs, cur = [], []
    n = i1 - i0
    if n <= 0:
        return segs
    if n <= 2 * width:
        for i in range(i0, i1):
            y = V[i]
            if y != y:
                if len(cur) >= 4:
                    segs.append(cur)
                cur = []
                continue
            cur += (sx(T[i]), sy(y))
    else:
        step = max(1, n // max(1, int(width)))
        for k in range(i0, i1, step):
            chunk = [y for y in V[k:min(k + step, i1)] if y == y]
            if not chunk:
                if len(cur) >= 4:
                    segs.append(cur)
                cur = []
                continue
            x = sx(T[k])
            cur += (x, sy(chunk[0]), x, sy(min(chunk)), x, sy(max(chunk)), x, sy(chunk[-1]))
    if len(cur) >= 4:
        segs.append(cur)
    return segs


def y_range(motors, keys, x0, x1, minspan):
    lo, hi = math.inf, -math.inf
    for m in motors:
        i0, i1 = bisect.bisect_left(m.t, x0), bisect.bisect_right(m.t, x1)
        for k in keys:
            vals = [y for y in getattr(m, k)[i0:i1] if y == y]
            if vals:
                lo, hi = min(lo, min(vals)), max(hi, max(vals))
    if not math.isfinite(lo):
        lo, hi = -minspan / 2, minspan / 2
    if hi - lo < minspan:
        mid = (hi + lo) / 2
        lo, hi = mid - minspan / 2, mid + minspan / 2
    pad = (hi - lo) * 0.08
    return lo - pad, hi + pad


def draw_panel(c, W, H, panel, motors, x0, x1, hover_t, exit_t, font, font_b):
    key, ckey, title, minspan = panel
    c.delete("all")
    pw, ph = max(10, W - PL - PR), max(10, H - PT - PB)
    c.create_text(PL, 4, text=title, anchor="nw", fill=INK, font=font_b)
    keys = [key] + ([ckey] if ckey else [])
    lo, hi = y_range(motors, keys, x0, x1, minspan)
    span_x = (x1 - x0) or 1.0

    def sx(t):
        return min(max(PL + (t - x0) / span_x * pw, PL), PL + pw)

    def sy(v):
        return PT + (hi - v) / (hi - lo) * ph

    if exit_t is not None and exit_t < x1:
        c.create_rectangle(max(PL, sx(exit_t)), PT, PL + pw, PT + ph, fill=EXIT, outline="")
    ys = nice(hi - lo)
    v = math.ceil(lo / ys) * ys
    while v <= hi:
        y = sy(v)
        c.create_line(PL, y, PL + pw, y, fill=BASE if abs(v) < ys / 1000 else GRID)
        c.create_text(PL - 6, y, text=tick_text(v, ys), anchor="e", fill=INK2, font=font)
        v += ys
    xs = nice(x1 - x0)
    t = math.ceil(x0 / xs) * xs
    while t <= x1 + 1e-9:
        x = sx(t)
        c.create_line(x, PT, x, PT + ph, fill=GRID)
        c.create_text(x, PT + ph + 3, text=tick_text(t, xs) + " s", anchor="n", fill=INK2, font=font)
        t += xs
    c.create_rectangle(PL, PT, PL + pw, PT + ph, outline=BASE)
    for i, m in enumerate(motors):
        col = COLORS[i % len(COLORS)]
        i0 = max(0, bisect.bisect_left(m.t, x0) - 1)
        i1 = min(len(m.t), bisect.bisect_right(m.t, x1) + 1)
        if ckey:
            for seg in segments(m.t, getattr(m, ckey), i0, i1, sx, sy, pw):
                c.create_line(*seg, fill=col, width=1, dash=(4, 3))
        vals = getattr(m, key)
        for seg in segments(m.t, vals, i0, min(i1, len(vals)), sx, sy, pw):
            c.create_line(*seg, fill=col, width=1.6)
    if hover_t is not None:
        x = sx(hover_t)
        c.create_line(x, PT, x, PT + ph, fill=INK2)


def cmd_cells(cmd):
    """Mode and parameters of the newest command, as table cells."""
    if not cmd:
        return ["–"] * 8
    lim = "≤ "
    mode = f"0x{cmd['mode']:02X} {cmd['name']}"
    vel = f(num(cmd["vel"]), 2)
    if cmd.get("vel_limit") and vel != "–":
        vel = lim + vel.lstrip("-")
    tqe = f(num(cmd["tqe"]), 3)
    if cmd.get("tqe_limit") and tqe != "–":
        tqe = lim + tqe.lstrip("-")
    if cmd["mode"] == 0x21 and tqe != "–":
        tqe = "ff " + tqe
    q = num(cmd.get("q"))
    q_txt = "–" if not finite(q) else f"{q:.3f} " + ("V" if cmd["mode"] == 0x19 else "A")
    return [mode, f(num(cmd["pos"]), 3), vel, f(num(cmd["acc"]), 1), tqe, f(num(cmd["kp"]), 2), f(num(cmd["kd"]), 3), q_txt]


class Viewer:
    def __init__(self, root, port):
        self.root, self.port = root, port
        self.sess, self.run, self.M, self.info = "", -1, [], None
        self.last_ok, self.ever_ok, self.dirty, self.last_draw = 0.0, False, True, 0.0
        self.win, self.paused, self.frozen, self.hover_t = 0.0, False, None, None

        root.title("S2 live")
        root.configure(bg=PAGE)
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        root.geometry(f"{min(1400, sw - 60)}x{min(980, sh - 90)}+20+20")  # always fits on the screen
        root.minsize(760, 560)
        base = tkfont.nametofont("TkDefaultFont")
        self.font = base.copy()
        self.font.configure(size=11)
        self.font_b = base.copy()
        self.font_b.configure(size=11, weight="bold")
        self.font_h = base.copy()
        self.font_h.configure(size=15, weight="bold")
        self.font_m = tkfont.Font(family="Menlo", size=11)

        self.font_h.configure(size=18, weight="bold")
        self.font_tile = base.copy()
        self.font_tile.configure(size=24, weight="bold")
        top = tk.Frame(root, bg=PAGE)
        top.pack(fill="x", padx=14, pady=(10, 2))
        self.l_title = tk.Label(top, text="S2 live", font=self.font_h, bg=PAGE, fg=INK)
        self.l_title.pack(side="left")
        self.l_clock = tk.Label(top, text="", font=self.font, bg=PAGE, fg=INK2, padx=12)
        self.l_clock.pack(side="left")
        row = tk.Frame(root, bg=PAGE)
        row.pack(fill="x", padx=14, pady=(4, 4))
        fonts = (self.font_b, self.font_tile, self.font)
        self.tiles = [Tile(row, "STATUS", fonts), Tile(row, "LOOP FREQUENCY", fonts), Tile(row, "LINK (loss)", fonts)]
        for k, t in enumerate(self.tiles):
            t.fr.grid(row=0, column=k, sticky="nsew", padx=(0 if k == 0 else 8, 0))
            row.grid_columnconfigure(k, weight=1, uniform="tiles")
        self.l_details = tk.Label(root, text="", font=self.font, bg=PAGE, fg=INK2, justify="left", anchor="w")
        self.l_details.pack(fill="x", padx=14)

        tables = tk.Frame(root, bg=PAGE)
        tables.pack(fill="x", padx=14, pady=4)
        self.cmd_heads = ["", "command (mode)", "pos deg", "vel deg/s", "acc deg/s²", "torque Nm", "kp Nm/turn",
                          "kd Nm·s/turn", "current / voltage", "send Hz", "reply Hz", "sent − replies", "max gap ms"]
        self.state_heads = ["", "angle deg", "angle − command", "vel deg/s", "acc deg/s²", "torque Nm", "torque command Nm"]
        self.t_cmd = self._table(tables, "sent to the motor (newest command)", self.cmd_heads)
        self.t_state = self._table(tables, "measured", self.state_heads)

        ctl = tk.Frame(root, bg=PAGE)
        ctl.pack(fill="x", padx=14, pady=(2, 0))
        tk.Label(ctl, text="time window", font=self.font, bg=PAGE, fg=INK2).pack(side="left")
        self.v_win = tk.StringVar(value="0")
        for label, w in (("all", "0"), ("10 s", "10"), ("2 s", "2")):
            tk.Radiobutton(ctl, text=label, value=w, variable=self.v_win, command=self._set_win, font=self.font, bg=PAGE,
                           highlightthickness=0).pack(side="left")
        self.v_pause = tk.BooleanVar(value=False)
        tk.Checkbutton(ctl, text="pause", variable=self.v_pause, command=self._set_pause, font=self.font, bg=PAGE,
                       highlightthickness=0).pack(side="left", padx=(10, 0))
        tk.Label(ctl, text="solid = measured, dashed = command, grey = exit (brake / stop); move the mouse over a plot for values",
                 font=self.font, bg=PAGE, fg=INK2).pack(side="left", padx=10)

        bottom = tk.Frame(root, bg=PAGE)
        bottom.pack(side="bottom", fill="x", padx=14, pady=(2, 10))
        self.l_conn = tk.Label(bottom, text="waiting for s2_tool ...", font=self.font, bg=PAGE, fg=INK2, anchor="w")
        self.l_conn.pack(fill="x")
        box = tk.Frame(bottom, bg=PAGE)
        box.pack(fill="x")
        self.summary = tk.Text(box, height=6, font=self.font_m, bg=SURFACE, fg=INK, relief="flat", highlightthickness=1,
                               highlightbackground=GRID, wrap="none")
        sb = tk.Scrollbar(box, command=self.summary.yview)
        self.summary.configure(yscrollcommand=sb.set, state="disabled")
        sb.pack(side="right", fill="y")
        self.summary.pack(side="left", fill="x", expand=True)

        plots = tk.Frame(root, bg=PAGE)
        plots.pack(fill="both", expand=True, padx=14, pady=4)
        self.canvases = []
        for k, _ in enumerate(PANELS):
            c = tk.Canvas(plots, bg=SURFACE, highlightthickness=1, highlightbackground=GRID, width=300, height=120)
            c.grid(row=k // 2, column=k % 2, sticky="nsew", padx=(0 if k % 2 == 0 else 6, 0), pady=3)
            c.bind("<Configure>", lambda e: self._mark())
            c.bind("<Motion>", lambda e, c=c: self._hover(e, c))
            c.bind("<Leave>", lambda e: self._hover(None, None))
            self.canvases.append(c)
        for k in range(2):
            plots.grid_columnconfigure(k, weight=1, uniform="plots")
            plots.grid_rowconfigure(k, weight=1, uniform="plots")

        root.after(10, self.poll)
        root.after(50, self.tick)

    # ---- layout helpers ----
    def _table(self, parent, caption, heads):
        fr = tk.Frame(parent, bg=PAGE)
        fr.pack(fill="x", pady=(2, 0))
        cap = tk.Label(fr, text=caption, font=self.font_b, bg=PAGE, fg=INK)
        cap.grid(row=0, column=0, columnspan=len(heads), sticky="w")
        for k, h in enumerate(heads):
            tk.Label(fr, text=h, font=self.font, bg=PAGE, fg=INK2, padx=6).grid(row=1, column=k, sticky="e" if k else "w")
        return {"frame": fr, "rows": [], "n": len(heads), "caption": cap}

    def _rows(self, tbl, n):
        while len(tbl["rows"]) < n:
            r = len(tbl["rows"]) + 2
            cells = []
            for k in range(tbl["n"]):
                lab = tk.Label(tbl["frame"], text="", font=self.font, bg=PAGE, fg=INK, padx=6)
                lab.grid(row=r, column=k, sticky="e" if k else "w")
                cells.append(lab)
            tbl["rows"].append(cells)
        while len(tbl["rows"]) > n:
            for lab in tbl["rows"].pop():
                lab.destroy()

    def _mark(self):
        self.dirty = True

    def _set_win(self):
        self.win = float(self.v_win.get())
        if self.paused:
            self.frozen = self.xrange(live=True)
        self.dirty = True

    def _set_pause(self):
        self.paused = self.v_pause.get()
        self.frozen = self.xrange(live=True) if self.paused else None
        self.dirty = True

    def _hover(self, e, c):
        if e is None:
            self.hover_t = None
        else:
            x0, x1 = self.xrange()
            fr = (e.x - PL) / max(1, c.winfo_width() - PL - PR)
            self.hover_t = None if fr < 0 or fr > 1 else x0 + fr * (x1 - x0)
        self.dirty = True

    def raise_window(self):
        try:
            self.root.deiconify()
            self.root.lift()
            self.root.attributes("-topmost", True)
            self.root.after(400, lambda: self.root.attributes("-topmost", False))
        except tk.TclError:
            pass

    # ---- data ----
    def reset(self, j):
        self.sess, self.run = j["sess"], j["run"]
        self.M = [Motor(m["id"]) for m in j["motors"]]
        self.hover_t, self.frozen = None, None
        self.paused = False
        self.v_pause.set(False)
        self.raise_window()

    def poll(self):
        delay = 100
        try:
            frm = ",".join(str(len(m.t)) for m in self.M)
            url = f"http://127.0.0.1:{self.port}/data?sess={self.sess}&run={self.run}&from={frm}"
            with urllib.request.urlopen(url, timeout=0.5) as r:
                j = json.loads(r.read())
            if j["sess"] != self.sess or j["run"] != self.run or len(j["motors"]) != len(self.M):
                self.reset(j)
            if any(s["from"] != len(self.M[i].t) for i, s in enumerate(j["motors"])):
                self.reset(j)  # out of step: fetch everything again
                self.run = -1
                delay = 1
            else:
                for i, s in enumerate(j["motors"]):
                    self.M[i].add(s)
                if j.get("more"):
                    delay = 1
            self.info = j
            self.last_ok, self.ever_ok, self.dirty = time.time(), True, True
        except (urllib.error.URLError, OSError, ValueError, KeyError):
            delay = 500
            self.dirty = True
        self.root.after(delay, self.poll)

    def xrange(self, live=False):
        if self.frozen and not live:
            return self.frozen
        t0, t1 = 0.0, 0.5
        for m in self.M:
            if m.t:
                t0, t1 = min(t0, m.t[0]), max(t1, m.t[-1])
        if self.win > 0:
            return max(t0, t1 - self.win), max(t1, t0 + self.win)
        return t0, t1

    # ---- drawing ----
    def tick(self):
        now = time.time()
        if self.dirty and now - self.last_draw >= 0.1:
            self.dirty = False
            self.last_draw = now
            try:
                self.draw()
            except tk.TclError:
                pass
        if now - self.last_ok > 1.5:
            self.dirty = True  # keeps the "exited" line current
        self.root.after(30, self.tick)

    def draw(self):
        x0, x1 = self.xrange()
        exit_t = None
        if self.M and self.M[0].ph:
            m = self.M[0]
            k = len(m.ph)
            while k > 0 and m.ph[k - 1] != 0:
                k -= 1
            if k < len(m.ph):
                exit_t = m.t[k]
        for c, p in zip(self.canvases, PANELS):
            draw_panel(c, c.winfo_width(), c.winfo_height(), p, self.M, x0, x1, self.hover_t, exit_t, self.font, self.font_b)
        self.draw_tables()
        self.draw_header()

    def draw_tables(self):
        self._rows(self.t_cmd, len(self.M))
        self._rows(self.t_state, len(self.M))
        for i, m in enumerate(self.M):
            col = COLORS[i % len(COLORS)]
            miss = m.sent - m.rx
            cells = [f"■ ID {m.id}"] + cmd_cells(m.cmd) + [f(m.tx_hz, 1), f(m.rx_hz, 1), str(miss), f(m.gap, 1)]
            for k, (lab, txt) in enumerate(zip(self.t_cmd["rows"][i], cells)):
                fg = col if k == 0 else (C_CRIT if k == 11 and miss > 3 else INK)
                lab.configure(text=txt, fg=fg)
            k = len(m.t) - 1
            if self.hover_t is not None and m.t:
                k = min(len(m.t) - 1, bisect.bisect_left(m.t, self.hover_t))
                if k > 0 and self.hover_t - m.t[k - 1] < m.t[k] - self.hover_t:
                    k -= 1

            def at(a, d):
                return f(a[k], d) if 0 <= k < len(a) else "–"

            err = m.a[k] - m.ca[k] if 0 <= k < len(m.t) else NAN
            ka = min(k, len(m.acc) - 1)  # the newest ACC_K samples have no acceleration yet: the latest one that has
            acc = m.acc[ka] if ka >= 0 and m.t[k] - m.t[ka] < 0.05 else NAN
            cells = [f"■ ID {m.id}", at(m.a, 2), f(err, 3), at(m.v, 1), f(acc, 0), at(m.q, 3), at(m.cq, 3)]
            for j, (lab, txt) in enumerate(zip(self.t_state["rows"][i], cells)):
                lab.configure(text=txt, fg=col if j == 0 else INK)
        cap = "measured" + (f" at t = {self.hover_t:.3f} s" if self.hover_t is not None else " (newest)")
        self.t_state["caption"].configure(text=cap)

    def draw_header(self):
        j = self.info
        stale = self.ever_ok and time.time() - self.last_ok > 1.5
        for tile, (value, color, sub) in zip(self.tiles, tiles(j, stale, self.M)):
            tile.set(value, color, sub)
        if not j:
            self.l_conn.configure(text=f"waiting for s2_tool on port {self.port} ...")
            return
        title = j.get("title") or "S2 live"
        self.l_title.configure(text=title)
        self.root.title(("\u25cf " if j["running"] and not stale else "") + title + " \u2013 S2 live")
        self.l_clock.configure(text=f"angles {j['origin']}" if j["running"] or j["ended"] else "")
        self.l_details.configure(text="\n".join(j.get("details") or []), wraplength=max(300, self.root.winfo_width() - 40))
        conn = f"s2_tool has exited (port {self.port}): showing the last run; the next run appears here by itself." if stale \
            else f"live: port {self.port}, polling every 100 ms."
        if j.get("dropped"):
            conn += f"  The live view dropped {j['dropped']} samples (the run itself is not affected)."
        if j.get("note"):
            conn += "   " + j["note"]
        self.l_conn.configure(text=conn, fg=C_CRIT if j.get("dropped") else INK2)
        text = j.get("summary") or ""
        if self.summary.get("1.0", "end-1c") != text:
            self.summary.configure(state="normal")
            self.summary.delete("1.0", "end")
            self.summary.insert("1.0", text)
            self.summary.configure(state="disabled")


def pid_file():
    return os.path.join(os.path.expanduser("~"), ".hightorque_s2", "live_viewer.pid")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=8765)
    args = ap.parse_args()
    root = tk.Tk()
    Viewer(root, args.port)
    path = pid_file()
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w") as fh:
            fh.write(f"{os.getpid()} {args.port}\n")
    except OSError:
        path = None

    def cleanup():
        try:
            if path:
                with open(path) as fh:
                    if fh.read().split()[0] == str(os.getpid()):
                        os.remove(path)
        except (OSError, IndexError):
            pass

    def close():
        cleanup()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    try:
        root.mainloop()
    finally:
        cleanup()


if __name__ == "__main__":
    sys.exit(main())

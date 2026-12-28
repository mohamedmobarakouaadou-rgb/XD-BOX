"""Local PiPER-X telemetry display. Only the exit callback affects a session."""

import math
import tkinter as tk
from tkinter import font


BG, PANEL, EDGE = "#0c1118", "#151e29", "#2a3847"
INK, MUTED, TRACK = "#f0f5fa", "#a2b3c6", "#35495d"
MINT, BLUE, AMBER, RED = "#5be0c8", "#77bbff", "#ffcb7a", "#ff8086"
AXES = (RED, MINT, BLUE)
BADGES = {
    "sim": ("SIMULATION", BLUE, "#162d44"),
    "monitor": ("READ ONLY", MINT, "#103933"),
    "inspect": ("ARM CHECK", BLUE, "#162d44"),
    "live": ("LIVE CONTROL", AMBER, "#412e19"),
}


def _finite_rows(rows, n, m):
    return (rows is not None and len(rows) == n
            and all(len(row) == m and all(math.isfinite(v) for v in row) for row in rows))


def _clip(a, b, rect):
    """Clip a grid segment to the drawing viewport."""
    x, y = a
    dx, dy = b[0] - x, b[1] - y
    low, high = 0.0, 1.0
    for p, q in ((-dx, x - rect[0]), (dx, rect[2] - x),
                 (-dy, y - rect[1]), (dy, rect[3] - y)):
        if p < 0:
            low = max(low, q / p)
        elif p > 0:
            high = min(high, q / p)
        elif q < 0:
            return None
    if low < high:
        return x + dx * low, y + dy * low, x + dx * high, y + dy * high


class _Dashboard:
    def __init__(self, window, kind, latest, stop):
        self.window, self.kind, self.latest, self.stop = window, kind, latest, stop
        self.closed = False
        self.monitor = kind in ("monitor", "inspect")
        self.fonts = {}
        self.drag = None
        self.az, self.el = 0.65, 0.36
        self.previous = None
        self.viewport = (0, 0, 0, 0)
        window.title("PiPER-X   ·   " + BADGES[kind][0])
        window.configure(bg=BG)
        w = min(1180, window.winfo_screenwidth() - 50)
        h = min(804 if not self.monitor else 708, window.winfo_screenheight() - 100)
        x = max(0, (window.winfo_screenwidth() - w) // 2)
        y = max(0, (window.winfo_screenheight() - h - 76) // 2)
        window.geometry(f"{w}x{h}+{x}+{y}")
        window.minsize(940, 505 if self.monitor else 650)
        self.c = tk.Canvas(window, background=BG, highlightthickness=0)
        self.c.pack(fill="both", expand=True)
        window.protocol("WM_DELETE_WINDOW", self.close)
        window.bind("<Escape>", self.close)
        self.c.bind("<ButtonPress-1>", self.press)
        self.c.bind("<B1-Motion>", self.orbit)
        self.c.bind("<ButtonRelease-1>", lambda _: setattr(self, "drag", None))
        self.timer = window.after_idle(self.refresh)

    def close(self, event=None):
        if not self.closed:
            self.closed = True
            self.window.after_cancel(self.timer)
            try:
                self.stop()
            finally:
                self.window.destroy()

    def press(self, event):
        if self.c.winfo_width() - 183 <= event.x <= self.c.winfo_width() - 20 and 14 <= event.y <= 51:
            self.close()
            return
        l, t, r, b = self.viewport
        if l <= event.x <= r and t <= event.y <= b:
            self.drag = event.x, event.y, self.az, self.el

    def orbit(self, event):
        if self.drag:
            x, y, az, el = self.drag
            self.az = az + (event.x - x) / 150
            self.el = min(1.42, max(0.08, el + (event.y - y) / 165))

    def text(self, x, y, value, size=14, color=INK, style="plain", anchor="w", width=0):
        key = size, style
        if key not in self.fonts:
            family = {"mono": "Consolas", "bold": "Segoe UI Semibold",
                      "symbol": "Segoe UI Symbol"}.get(style, "Segoe UI")
            self.fonts[key] = font.Font(self.window, family=family, size=-size)
        return self.c.create_text(x, y, text=value, fill=color, font=self.fonts[key],
                                  anchor=anchor, width=width)

    def box(self, l, t, r, b, fill=PANEL, border=EDGE, radius=10):
        k = radius
        self.c.create_polygon(l+k, t, r-k, t, r, t, r, t+k, r, b-k, r, b,
                              r-k, b, l+k, b, l, b, l, b-k, l, t+k, l, t,
                              smooth=True, splinesteps=8, fill=fill, outline=border)

    def circle(self, x, y, radius, color):
        self.c.create_oval(x-radius, y-radius, x+radius, y+radius, fill=color, outline="")

    def line(self, a, b, color=EDGE, width=1, **opts):
        self.c.create_line(*a, *b, fill=color, width=width, **opts)

    def refresh(self):
        if self.closed:
            return
        w, h = self.c.winfo_width(), self.c.winfo_height()
        data = self.latest() or {}
        frame = w, h, self.az, self.el, repr(data)
        if w >= 900 and h >= 480 and self.previous != frame:
            self.c.delete("all")
            self.header(data, w)
            bottom = h - (20 if self.monitor else 180)
            split = int(w * .60)
            panel = self.configuration if self.kind == "inspect" else self.scene
            panel(data, 20, 163, split - 7, bottom)
            self.joints(data, split + 7, 163, w - 20, bottom)
            if not self.monitor:
                self.controls(data, w, bottom + 14, h - 20)
            self.previous = frame
        self.timer = self.window.after(40, self.refresh)

    def header(self, d, w):
        # A small linkage mark and a permanent session identifier.
        a, b, e = (28, 43), (37, 22), (53, 35)
        for start, end in ((a, b), (b, e)):
            self.line(start, end, MINT, 5)
        for x, y in (a, b, e):
            self.circle(x, y, 6, MINT)
            self.circle(x, y, 2, BG)
        self.text(72, 31, "PiPER-X", 24, INK, "bold")
        name, accent, tint = BADGES[self.kind]
        self.box(181, 18, 307, 47, tint, tint, 6)
        self.text(244, 32, name, 13, accent, "bold", "center")
        links = []
        if not self.monitor:
            links.append(("Controller", d.get("age") if d.get("pad") else None))
        if self.kind != "sim":
            links.append(("CAN", d.get("can_age")))
        for i, (source, age) in enumerate(reversed(links)):
            x = w - 355 - i * 179
            label = "—" if age is None else f"{age:.0f} ms"
            self.circle(x, 33, 3, MUTED if age is None else BLUE)
            self.text(x + 11, 32, source + "  " + label, 14, MUTED)
        self.box(w-183, 14, w-20, 51, "#1b2632", TRACK, 8)
        self.text(w-166, 32, "End session", 14, INK, "bold")
        self.text(w-36, 33, "Esc", 14, MUTED, "mono", "e")

        state = str(d.get("state") or "WAITING").upper()
        color = {"ACTIVE": MINT, "CHECKED": MINT, "READY": BLUE, "FAULT": RED,
                 "ERROR": RED, "DISCONNECTED": RED}.get(state, AMBER)
        self.box(20, 65, w-20, 149)
        self.circle(44, 107, 5, color)
        self.text(60, 106, state.replace("_", " "), 16 if len(state) > 9 else 19,
                  color, "bold", width=147)
        self.line((216, 83), (216, 131))
        note = d.get("note") or "Waiting for telemetry…"
        self.text(237, 106, note, 15, INK, width=w-463)
        self.line((w-206, 83), (w-206, 131))
        if self.kind == "inspect":
            top, sub, color = "Read only", "No motor commands", BLUE
        elif self.monitor:
            top, sub, color = "Monitor", "No commands", MINT
        elif not d.get("pad"):
            top, sub, color = "No input", "Controller offline", MUTED
        else:
            top = "L1 held" if d.get("held") else "L1 released"
            sub = "Hold to run"
            color = MINT if d.get("held") else INK
        self.text(w-113, 95, top, 17, color, "bold", "center")
        self.text(w-113, 119, sub, 13, MUTED, anchor="center")

    def configuration(self, d, l, t, r, b):
        """Display the worker's readbacks. This panel has no configuration controls."""
        self.box(l, t, r, b)
        l, r = l + 20, r - 20
        self.text(l, t+26, "Arm configuration", 18, INK, "bold")
        self.text(r, t+26, "Diagnostics only", 13, MUTED, anchor="e")
        self.line((l, t+50), (r, t+50))
        height = b-t-50
        drives = d.get("drives")
        stats = (("Firmware", d.get("firmware")), ("Controller mode", d.get("control")),
                 ("Drives enabled", f"{drives} / 6" if drives is not None else None))
        for i, (label, value) in enumerate(stats):
            x = l + i * (r-l+16) / 3
            if i:
                self.line((x-16, t+64), (x-16, t+50+height*.18))
            self.text(x, t+50+height*.07, label, 13, MUTED)
            self.text(x, t+50+height*.15, value or "—", 17, INK, "bold")
        self.line((l, t+50+height*.22), (r, t+50+height*.22))
        aligned = d.get("aligned")
        status, color = {
            True: ("Within tolerance", MINT),
            False: ("Outside tolerance", AMBER),
        }.get(aligned, ("Unavailable", MUTED))
        y = t+50+height*.30
        self.text(l, y, "Zero alignment", 15, INK, "bold")
        self.text(l+125, y, "±0.200° per joint", 13, MUTED)
        self.text(r, y, status, 14, color, "bold", "e")
        self.line((l, t+50+height*.38), (r, t+50+height*.38))

        levels = d.get("levels") or []
        known = len(levels) == 6 and all(type(v) is int and 0 <= v <= 8 for v in levels)
        if not known:
            status, color = "Unavailable", MUTED
            title = "Waiting for six collision levels"
            detail = "No settings are changed during this check."
        elif 0 in levels:
            status, color = f"{levels.count(0)} of 6 disabled", AMBER
            title = "ArmRobotUA  →  Collision Level  →  Edit  →  Save"
            detail = "Use validated levels from 1 to 8 for all six joints."
        else:
            status, color = "All six enabled", MINT
            title = "Collision levels reported for all six joints"
            detail = "Verify physical clearances separately before running the arm."
        y = t+50+height*.46
        self.text(l, y, "Collision levels", 15, INK, "bold")
        self.text(r, y, status, 14, color, "bold", "e")
        width = (r-l-5*8)/6
        top, bottom = t+50+height*.53, t+50+height*.73
        for i in range(6):
            x = l + i*(width+8)
            v = levels[i] if known else None
            hue = MUTED if v is None else AMBER if v == 0 else MINT
            self.box(x, top, x+width, bottom, "#332819" if v == 0 else "#101a25", EDGE, 7)
            self.text(x+width/2, top+(bottom-top)*.28, f"J{i+1}", 13, MUTED, "bold", "center")
            value = "—" if v is None else "0 · Off" if v == 0 else str(v)
            self.text(x+width/2, top+(bottom-top)*.68, value, 17, hue, "bold", "center")
        self.text(l, t+50+height*.82, title, 15, color, "bold")
        self.text(l, t+50+height*.91, detail, 14, MUTED)

    def joints(self, d, l, t, r, b):
        self.box(l, t, r, b)
        l, r = l + 20, r - 20
        self.text(l, t+26, "Joint angles", 18, INK, "bold")
        live_limits = self.kind in ("live", "inspect")
        self.text(r, t+26, "Live limits (°)" if live_limits else "Bench limits (°)", 13, MUTED, anchor="e")
        self.line((l, t+50), (r, t+50))
        row = (b-t-102) / 6
        q, limits = d.get("q"), d.get("limits")
        decimals = 2 if self.kind == "sim" else 3
        angles_ok = q is not None and len(q) == 6 and all(math.isfinite(v) for v in q)
        bounds_ok = _finite_rows(limits, 6, 2)
        for i in range(6):
            y = t + 50 + row * (i + .5)
            x = l + 134
            angle = q[i] if angles_ok else None
            self.text(l, y, f"J{i+1}", 15, MUTED, "bold")
            self.line((x, y-6), (r, y-6), TRACK, 5, capstyle="round")
            color = INK
            if bounds_ok and limits[i][0] < limits[i][1]:
                lo, hi = limits[i]
                self.text(x, y+8, f"{lo:g}°", 12, MUTED, "mono")
                self.text(r, y+8, f"{hi:g}°", 12, MUTED, "mono", "e")
                if angle is not None:
                    frac = (angle-lo) / (hi-lo)
                    hue = RED if not 0 <= frac <= 1 else AMBER if min(frac, 1-frac) < .025 else MINT
                    color = INK if hue == MINT else hue
                    px = x + (r-x) * max(0, min(1, frac))
                    self.line((x, y-6), (px, y-6), hue, 5, capstyle="round")
                    self.circle(px, y-6, 6, PANEL)
                    self.circle(px, y-6, 4.5, hue)
            self.text(l+114, y, f"{angle:+.{decimals}f}°" if angle is not None else "—",
                      17, color, "mono", "e")
        self.line((l, b-51), (r, b-51))
        grip = d.get("grip")
        invalid = grip is not None and not 0 <= grip <= 100
        self.text(l, b-26, "Check gripper zero" if invalid else "Gripper opening", 14, AMBER if invalid else INK, "bold")
        self.text(r, b-25, "Unavailable" if grip is None else f"{grip:.1f} mm",
                  15, MUTED if grip is None else INK, "mono", "e")

    def scene(self, d, l, t, r, b):
        self.box(l, t, r, b, "#111a25")
        self.text(l+20, t+26, "PiPER-X model", 18, INK, "bold")
        self.text(r-20, t+26, "Drag to orbit   ·   100 mm grid", 13, MUTED, anchor="e")
        rect = self.viewport = (l+12, t+50, r-12, b-53)
        self.line((l+20, b-51), (r-20, b-51))
        points = d.get("points")
        valid = _finite_rows(points, 7, 3)
        self.text(l+20, b-26, "Model  /  mm", 14, MUTED, "bold")
        for i, axis in enumerate("XYZ"):
            x = r - 22 - (2-i) * min(132, (r-l-150)/3)
            v = f"{points[-1][i]:+.1f}" if valid else "—"
            self.text(x, b-25, f"{axis}  {v}", 15, AXES[i], "mono", "e")
        if not valid:
            self.text((l+r)/2, (t+b)/2, "Position unavailable", 16, MUTED, anchor="center")
            return
        ca, sa = math.cos(self.az), math.sin(self.az)
        ce, se = math.cos(self.el), math.sin(self.el)

        def project(p):
            x, y, z = p
            return (ca*x-sa*y, -se*(sa*x+ca*y)-ce*z)

        flange, rotation, grip = points[-1], d.get("rotation"), d.get("grip")
        tool = _finite_rows(rotation, 3, 3)
        fingers = []
        if tool and grip is not None and math.isfinite(grip):
            def tip(distance, side=0):
                return [p+distance*row[2]+side*row[0] for p, row in zip(flange, rotation)]

            # Schematic gripper, with finger origins in the flange frame.
            half = max(0, grip)/2
            fingers = [(flange, tip(85)), (tip(85, -half), tip(85, half))]
            for side in (-half, half):
                fingers.append((tip(85, side), tip(142.5, side)))

        # Fit the schematic and its flange frame, leaving space for the base.
        raw = [project(p) for p in points] + [project(p) for _, p in fingers]
        left = min(-125, min(p[0] for p in raw)-75)
        right = max(125, max(p[0] for p in raw)+75)
        top = min(-265, min(p[1] for p in raw)-75)
        bottom = max(62, max(p[1] for p in raw)+75)
        scale = min((r-l-50)/(right-left), (b-t-118)/(bottom-top))
        ox = (l+r-scale*(left+right))/2
        oy = (t+b-scale*(top+bottom))/2

        def xy(point):
            u, v = project(point)
            return ox + scale*u, oy + scale*v

        for step in range(-1500, 1501, 100):
            for a, end in (((step, -1500, 0), (step, 1500, 0)),
                           ((-1500, step, 0), (1500, step, 0))):
                segment = _clip(xy(a), xy(end), rect)
                if segment:
                    self.c.create_line(*segment, fill="#283c50" if step == 0 else "#1b2a39")
        joint = [xy(p) for p in points]
        drop = _clip(joint[-1], xy((*flange[:2], 0)), rect)
        if drop:
            self.c.create_line(*drop, dash=(3, 4), fill="#57748d")
        unit = max(7, min(17, 27*scale))
        self.c.create_oval(ox-2*unit, oy-.65*unit, ox+2*unit, oy+.65*unit,
                           fill="#263747", outline="#7991a8", width=2)
        # J1 and J2 have coincident origins.
        for i in (1, 3, 4, 5, 6):
            start, end = joint[i-1], joint[i]
            for weight, hue in ((1.65, "#0b1219"), (1.38, "#627a91"), (.98, "#c3d5e5"),
                                (.47, "#eaf3fa")):
                self.line(start, end, hue, max(1, unit*weight), capstyle="round")
            for radius, hue in ((1.12, "#0b1219"), (.95, "#849cb3"), (.74, "#203244"),
                                (.44, MINT if i == 6 else "#adbdce"), (.21, "#25394c")):
                self.circle(*end, unit*radius, hue)
        for i, (start, end) in enumerate(fingers):
            thick = unit * (1.1 if i == 0 else .48)
            self.line(xy(start), xy(end), "#0b1219", thick+3, capstyle="round")
            self.line(xy(start), xy(end), "#90abbe" if i < 2 else MINT, thick, capstyle="round")
        if tool:
            for axis in range(3):
                tip = [pos+65*row[axis] for pos, row in zip(flange, rotation)]
                self.line(joint[-1], xy(tip), AXES[axis], 2, arrow="last")

        # Fixed reference triad for the base coordinate frame.
        cx, cy = l+67, b-102
        for label, hue, vec in zip("XYZ", AXES, ((1,0,0), (0,1,0), (0,0,1))):
            u, v = project(vec)
            self.line((cx, cy), (cx+30*u, cy+30*v), hue, 2)
            self.text(cx+42*u, cy+42*v, label, 12, hue, "bold", "center")
        self.circle(cx, cy, 3, INK)

    def controls(self, d, w, t, b):
        self.box(20, t, w-20, b)
        mode = d.get("mode") or "Joints"
        self.text(40, t+24, "DualShock 4", 17, INK, "bold")
        self.text(170, t+24, mode, 15, MINT, "bold")
        rate = d.get("speed")
        if rate is not None:
            self.text(237, t+25, f"{rate:g}°/s max", 14, INK, "mono")
        mode_hint = "□  Mode      " if self.kind == "sim" else ""
        self.text(w-40, t+24, f"Release L1 and center controls     {mode_hint}△ / ×  Speed + / −      PS  Exit",
                  14, MUTED, "symbol", "e")
        self.line((40, t+48), (w-40, t+48))
        columns = ([("Left stick", "↑   X+", "←   Y+"), ("Right stick", "↑   Z+", "→   Yaw+"),
                    ("D-pad", "→   Roll+", "↓   Pitch+")] if mode == "Tool" else
                   [("Left stick", "←   J1+", "↑   J2+"), ("Right stick", "↓   J3+", "→   J6+"),
                    ("D-pad", "→   J4+", "↓   J5+")])
        columns.append(("Gripper", "L2   Close", "R2   Open") if d.get("grip") is not None
                       else ("Gripper", "Locked", ""))
        columns.append(("Run controls", "L1   Hold to run", "R1   Precision"))
        live = self.kind == "live"
        col = (w-80-(230 if live else 0))/len(columns)
        for i, (title, first, second) in enumerate(columns):
            x = 40 + i*col
            if i:
                self.line((x-14, t+64), (x-14, b-16))
            self.text(x, t+68, title, 13, MUTED, "bold")
            self.text(x, t+94, first, 15, MINT if i == 4 and d.get("held") else INK, "symbol")
            self.text(x, t+118, second, 15, MINT if i == 4 and d.get("precision") else INK, "symbol")
        if live:
            x = w-270
            self.line((x-14, t+64), (x-14, b-16))
            for i, (combo, action) in enumerate((("Options + L1", "Enable"),
                                                 ("L1 + Square", "Test"),
                                                 ("L1 + Circle", "Return to zero"))):
                self.text(x, t+69+25*i, combo, 14, INK, "bold")
                self.text(x+114, t+69+25*i, action, 14, MUTED)


def run(kind, latest, stop):
    """Render snapshots on the Tk main thread. Closing requests a session stop."""
    window = tk.Tk()
    _Dashboard(window, kind, latest, stop)
    window.mainloop()

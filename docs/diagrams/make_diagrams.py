"""Generate the CHASE preliminary block diagrams as SVG files.

Run:  python make_diagrams.py
Output: one .svg per figure in this folder, plus a lint report on stdout that
flags any connector passing through an unrelated block or any label that
overlaps a block or another label. Open the SVGs in a browser, or insert them
into Word / PowerPoint (Insert > Pictures). All figures are team-generated, as
the capstone handbook requires.

No dependencies beyond the Python standard library.
"""
from __future__ import annotations

import math
import os

FONT = "'IBM Plex Sans', 'Segoe UI', Helvetica, Arial, sans-serif"
MONO = "'IBM Plex Mono', Consolas, monospace"
INK = "#15191D"
GRAY = "#4E5761"
LINE = "#5B636B"
RED = "#C8231B"
BLUE = "#1D5FA8"
GREEN = "#2E7D4F"
ORANGE = "#A34B00"
BAND_BLUE = "#DCE6F5"
BAND_GRAY = "#E6E8EA"
BAND_ORANGE = "#F9E6D5"
BAND_GREEN = "#DDEFE3"

HERE = os.path.dirname(os.path.abspath(__file__))


def esc(s: str) -> str:
    return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def text_w(s: str, size: float, mono: bool = False, bold: bool = False) -> float:
    per = 0.60 if mono else (0.56 if bold else 0.52)
    return len(s) * size * per


class Diagram:
    def __init__(self, width: int, height: int, title: str, caption: str = ""):
        self.w, self.h = width, height
        self.parts: list[str] = []
        self.boxes: dict[str, tuple[float, float, float, float]] = {}
        self.segments: list[tuple[tuple[float, float], tuple[float, float], set[str]]] = []
        self.labels: list[tuple[float, float, float, float, str]] = []
        self.title = title
        self.parts.append(f'<rect x="0" y="0" width="{width}" height="{height}" fill="#FFFFFF"/>')
        self.text(16, 26, title, size=15, weight=700)
        if caption:
            self.text(16, 44, caption, size=11, fill=GRAY, family=MONO)

    # --- primitives -------------------------------------------------------
    def text(self, x, y, s, size=12, weight=400, fill=INK, anchor="start", family=FONT):
        style = f"font-family:{family};font-size:{size}px;font-weight:{weight};fill:{fill}"
        self.parts.append(f'<text x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}" style="{style}">{esc(s)}</text>')

    def band(self, x, y, w, h, label, fill, label_fill=GRAY):
        self.parts.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{fill}"/>')
        self.text(x + 12, y + 18, label, size=10.5, fill=label_fill, family=MONO)

    def box(self, key, x, y, w, h, lines, fill="#FFFFFF", stroke=INK, stroke_w=1.2, size=12, dashed=False):
        self.boxes[key] = (x, y, w, h)
        dash = ' stroke-dasharray="5 4"' if dashed else ""
        self.parts.append(
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="8" fill="{fill}" stroke="{stroke}" stroke-width="{stroke_w}"{dash}/>'
        )
        if isinstance(lines, str):
            lines = [lines]
        lh = size * 1.35
        total = lh * len(lines)
        ty = y + h / 2 - total / 2 + size * 0.95
        for i, ln in enumerate(lines):
            bold = i == 0
            sz = size if bold else size - 1
            tw = text_w(ln, sz, bold=bold)
            if tw > w - 10:
                print(f"  [{self.title[:9]}] text too wide in box '{key}': '{ln}' ({tw:.0f} > {w - 10})")
            self.text(x + w / 2, ty + i * lh, ln, size=sz, weight=600 if bold else 400,
                      fill=INK if bold else GRAY, anchor="middle")
        if total > h - 6:
            print(f"  [{self.title[:9]}] text too tall in box '{key}'")

    def port(self, key, side, frac=0.5):
        x, y, w, h = self.boxes[key]
        return {"r": (x + w, y + h * frac), "l": (x, y + h * frac),
                "t": (x + w * frac, y), "b": (x + w * frac, y + h)}[side]

    def label(self, x, y, s, color=LINE, anchor="middle", bg=True):
        tw = text_w(s, 10.5, mono=True)
        if anchor == "middle":
            lx = x - tw / 2
        elif anchor == "end":
            lx = x - tw
        else:
            lx = x
        if bg:
            self.parts.append(f'<rect x="{lx - 3:.1f}" y="{y - 10:.1f}" width="{tw + 6:.1f}" height="13" fill="#FFFFFF" fill-opacity="0.92"/>')
        self.text(x, y, s, size=10.5, fill=color, anchor=anchor, family=MONO)
        self.labels.append((lx - 3, y - 10, tw + 6, 13, s))

    def arrow(self, pts, label=None, color=LINE, dashed=False, width=1.6, both=False, lab_at=None, lab_dx=0, lab_dy=-7,
              lab_anchor="middle", owners=()):
        d = "M " + " L ".join(f"{px:.1f},{py:.1f}" for px, py in pts)
        dash = ' stroke-dasharray="6 4"' if dashed else ""
        mk = f' marker-end="url(#ah-{self._mid(color)})"'
        if both:
            mk += f' marker-start="url(#ahs-{self._mid(color)})"'
        self.parts.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}"{dash}{mk}/>')
        for p, q in zip(pts, pts[1:]):
            self.segments.append((p, q, set(owners)))
        if label:
            if lab_at is None:
                best, bl = None, -1
                for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
                    L = math.hypot(x2 - x1, y2 - y1)
                    if L > bl:
                        bl, best = L, ((x1 + x2) / 2, (y1 + y2) / 2)
            else:
                (x1, y1), (x2, y2) = pts[lab_at], pts[lab_at + 1]
                best = ((x1 + x2) / 2, (y1 + y2) / 2)
            self.label(best[0] + lab_dx, best[1] + lab_dy, label, color=color, anchor=lab_anchor)

    def connect(self, a, sa, b, sb, label=None, fa=0.5, fb=0.5, elbow=None, **kw):
        """Connector between box ports. elbow: None straight, 'h' horizontal-then-vertical,
        'v' vertical-then-horizontal, 'mid-h' / 'mid-v' with a middle bend."""
        x1, y1 = self.port(a, sa, fa)
        x2, y2 = self.port(b, sb, fb)
        if elbow == "h":
            pts = [(x1, y1), (x2, y1), (x2, y2)]
        elif elbow == "v":
            pts = [(x1, y1), (x1, y2), (x2, y2)]
        elif elbow == "mid-h":
            mx = (x1 + x2) / 2
            pts = [(x1, y1), (mx, y1), (mx, y2), (x2, y2)]
        elif elbow == "mid-v":
            my = (y1 + y2) / 2
            pts = [(x1, y1), (x1, my), (x2, my), (x2, y2)]
        else:
            pts = [(x1, y1), (x2, y2)]
        self.arrow(pts, label, owners=(a, b), **kw)

    def route(self, a, sa, b, sb, waypoints, label=None, fa=0.5, fb=0.5, **kw):
        pts = [self.port(a, sa, fa)] + list(waypoints) + [self.port(b, sb, fb)]
        self.arrow(pts, label, owners=(a, b), **kw)

    def note(self, x, y, s, fill=GRAY, anchor="start"):
        self.text(x, y, s, size=10.5, fill=fill, family=MONO, anchor=anchor)
        tw = text_w(s, 10.5, mono=True)
        self.labels.append((x if anchor == "start" else x - tw, y - 10, tw, 13, s))

    _colors: dict[str, str] = {}

    def _mid(self, color):
        k = color.strip("#").lower()
        Diagram._colors[k] = color
        return k

    # --- checks -----------------------------------------------------------
    def lint(self):
        problems = 0

        def seg_hits_rect(p, q, r, pad=1.0):
            x, y, w, h = r
            x0, y0, x1, y1 = x - pad, y - pad, x + w + pad, y + h + pad
            (ax, ay), (bx, by) = p, q
            n = max(2, int(math.hypot(bx - ax, by - ay) / 4))
            for i in range(1, n):
                t = i / n
                sx, sy = ax + (bx - ax) * t, ay + (by - ay) * t
                if x0 < sx < x1 and y0 < sy < y1:
                    return True
            return False

        for p, q, owners in self.segments:
            for key, r in self.boxes.items():
                if key in owners:
                    continue
                if seg_hits_rect(p, q, r):
                    print(f"  [{self.title[:9]}] connector {p}->{q} crosses box '{key}'")
                    problems += 1

        def rects_overlap(a, b):
            return not (a[0] + a[2] <= b[0] or b[0] + b[2] <= a[0] or a[1] + a[3] <= b[1] or b[1] + b[3] <= a[1])

        for i, (lx, ly, lw, lh, s) in enumerate(self.labels):
            for key, r in self.boxes.items():
                if rects_overlap((lx, ly, lw, lh), r):
                    print(f"  [{self.title[:9]}] label '{s}' overlaps box '{key}'")
                    problems += 1
            for j in range(i + 1, len(self.labels)):
                if rects_overlap((lx, ly, lw, lh), self.labels[j][:4]):
                    print(f"  [{self.title[:9]}] label '{s}' overlaps label '{self.labels[j][4]}'")
                    problems += 1
            if lx < 0 or ly < 0 or lx + lw > self.w or ly + lh > self.h:
                print(f"  [{self.title[:9]}] label '{s}' leaves the canvas")
                problems += 1
        keys = list(self.boxes)
        for i, ka in enumerate(keys):
            x, y, w, h = self.boxes[ka]
            if x < 0 or y < 0 or x + w > self.w or y + h > self.h:
                print(f"  [{self.title[:9]}] box '{ka}' leaves the canvas")
                problems += 1
            for kb in keys[i + 1:]:
                if rects_overlap(self.boxes[ka], self.boxes[kb]):
                    print(f"  [{self.title[:9]}] boxes '{ka}' and '{kb}' overlap")
                    problems += 1
        return problems

    def save(self, path):
        n = self.lint()
        defs = []
        for k, c in Diagram._colors.items():
            defs.append(
                f'<marker id="ah-{k}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
                f'<path d="M 0 0 L 10 5 L 0 10 z" fill="{c}"/></marker>'
                f'<marker id="ahs-{k}" viewBox="0 0 10 10" refX="1" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">'
                f'<path d="M 10 0 L 0 5 L 10 10 z" fill="{c}"/></marker>'
            )
        svg = (
            f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" viewBox="0 0 {self.w} {self.h}">'
            f"<defs>{''.join(defs)}</defs>" + "".join(self.parts) + "</svg>"
        )
        with open(path, "w", encoding="utf-8") as f:
            f.write(svg)
        Diagram._colors = {}
        print(f"{os.path.basename(path)}: {n} lint problem(s)")


# ---------------------------------------------------------------------------
# Figure 1: System block diagram
# ---------------------------------------------------------------------------
def fig_system():
    d = Diagram(1180, 830, "Figure 1. CHASE system block diagram",
                "Three bands. Nothing above the safety MCU can move a motor directly; the LLM only selects from a fixed skill menu.")
    d.band(20, 60, 1140, 120, "HOME EDGE NODE / CLOUD  ·  OVER WI-FI (5G ONLY IF SPONSORED)  ·  NEVER RECEIVES BIOMETRICS", BAND_BLUE, BLUE)
    d.box("cloud", 50, 92, 240, 68, ["Cloud LLM planner", "hard multi-step plans only"])
    d.box("edge", 330, 92, 300, 68, ["Home edge node (optional)", "larger planner, memory consolidation"])
    d.box("app", 670, 92, 230, 68, ["Caregiver app", "live view, status, consent LEDs"])
    d.box("fiveg", 940, 92, 190, 68, ["Wi-Fi radio", "on board; 5G if sponsored"], fill="#F3F4F2")
    d.connect("cloud", "r", "edge", "l", color=BLUE, dashed=True, both=True)
    d.connect("edge", "r", "app", "l", color=BLUE, dashed=True, both=True)
    d.connect("app", "r", "fiveg", "l", color=BLUE, dashed=True, both=True)

    d.band(20, 210, 1140, 330, "ON-ROBOT COMPUTER  ·  JETSON ORIN NANO SUPER 8 GB  ·  JETPACK 6 + ROS 2", BAND_GRAY)
    yA, yB, yC = 250, 340, 430
    d.box("mic", 50, yA, 120, 60, ["Mic array", "USB, 4 ch"], fill="#F3F4F2")
    d.box("cam", 50, yC, 120, 60, ["OAK-D Lite", "USB 3, depth"], fill="#F3F4F2")
    d.box("asr", 210, yA, 170, 60, ["Wake word + ASR", "openWakeWord, Whisper small"])
    d.box("ident", 210, yB, 170, 60, ["Identity", "ArcFace + ECAPA, fusion"])
    d.box("perc", 210, yC, 170, 60, ["Perception", "detect on OAK-D, SLAM map"])
    d.box("agent", 500, yA, 220, 80, ["On-robot agent", "3B LLM, fixed skill menu", "go_to find pick place hand_over"])
    d.box("mem", 500, yC, 220, 80, ["Personal memory", "SQLite + vector index", "per-person RAG, audience tags"])
    d.box("exec", 840, yA, 220, 80, ["Skill executor", "validates args vs map + objects", "Nav2, grasp planner, hand-over"])
    d.box("tts", 840, yC, 220, 60, ["Speech + LEDs", "Piper TTS, status lights"])

    d.connect("mic", "r", "asr", "l")
    d.route("mic", "b", "ident", "l", [(86, yB + 15)], fa=0.3, fb=0.25)
    d.route("cam", "t", "ident", "l", [(86, yB + 45)], fa=0.3, fb=0.75)
    d.connect("cam", "r", "perc", "l")
    d.connect("asr", "r", "agent", "l", "request text", fb=0.25)
    d.connect("ident", "r", "agent", "l", "speaker card", fb=0.8, elbow="mid-h", lab_at=1, lab_dy=4)
    d.route("ident", "b", "mem", "l", [(329, 415), (470, 415), (470, 470)], fa=0.7, fb=0.5, label="who is speaking", lab_at=1, lab_dy=3)
    d.connect("mem", "t", "agent", "b", "retrieved memories", fa=0.5, fb=0.5, lab_dx=-66, lab_dy=4)
    d.connect("agent", "r", "exec", "l", "skill call (JSON)")
    d.route("perc", "b", "exec", "l", [(295, 520), (800, 520), (800, 314)], fa=0.5, fb=0.8, label="map, object poses", lab_at=1, lab_dy=14)
    d.route("exec", "b", "mem", "r", [(906, 410), (745, 410), (745, 470)], fa=0.3, fb=0.5, label="task outcome", lab_at=1, lab_dy=-6)
    d.route("agent", "b", "tts", "t", [(687, 380), (950, 380)], fa=0.85, fb=0.5, label="confirmation", lab_at=1, lab_dy=-6)
    d.connect("fiveg", "b", "exec", "t", "optional edge plan", fa=0.5, fb=0.886, color=BLUE, dashed=True, lab_dx=68, lab_dy=4)

    d.band(20, 570, 1140, 110, "REAL-TIME + SAFETY MICROCONTROLLER  ·  ALWAYS ON  ·  STM32G474, TWO LEG CAN BUSES  ·  CAN VETO ANYTHING ABOVE", BAND_ORANGE, ORANGE)
    d.box("gait", 50, 603, 240, 60, ["Gait controller", "1 kHz loop, sim-trained policy"])
    d.box("arm", 330, 603, 240, 60, ["Arm controller", "IK, force-limited hand-over"])
    d.box("safe", 650, 603, 480, 60, ["Safety supervisor", "E-stop, speed/force limits near people, geofence, heartbeat"], stroke=RED, stroke_w=1.8)
    d.route("exec", "r", "arm", "t", [(1080, 310), (1080, 555), (450, 555)], fa=0.75, fb=0.5,
            label="motion targets + 200 ms heartbeat (UART / CAN)", lab_at=2, lab_dy=-6)
    d.arrow([(450, 555), (170, 555), (170, 603)], owners=("arm", "gait"))
    d.connect("safe", "l", "arm", "r", "veto / stop", color=RED)
    d.connect("arm", "l", "gait", "r", color=RED)

    d.band(20, 710, 1140, 100, "ACTUATORS AND SENSORS", BAND_GREEN, GREEN)
    d.box("legs", 50, 740, 240, 54, ["12 rope-drive joints, team-built", "12 drivers, one a joint, 2 CAN buses"])
    d.box("armact", 330, 740, 240, 54, ["6 arm servos (STS3215)", "serial servo bus"])
    d.box("sens", 650, 740, 200, 54, ["IMU, ToF, bumpers", "SPI / I2C / GPIO"])
    d.box("bms", 870, 740, 120, 54, ["24 V power", "tether, then 6S"])
    d.box("estop", 1010, 740, 120, 54, ["E-stop button", "tail, hard-wired"], stroke=RED)
    d.connect("gait", "b", "legs", "t", both=True)
    d.connect("arm", "b", "armact", "t", both=True)
    d.connect("sens", "t", "safe", "b", fb=0.208)
    d.connect("bms", "t", "safe", "b", fb=0.583)
    d.connect("estop", "t", "safe", "b", fb=0.875, color=RED)
    d.save(os.path.join(HERE, "fig1-system-block.svg"))


# ---------------------------------------------------------------------------
# Figure 2: Electrical power and bus diagram
# ---------------------------------------------------------------------------
def fig_electrical():
    d = Diagram(1180, 620, "Figure 2. Electrical power and bus diagram",
                "Solid black = power. Dashed = data. Red = hard-wired safety loop that does not pass through software.")
    d.box("dock", 40, 70, 150, 56, ["Dock contacts", "Phase 2, 25.2 V"], fill="#F3F4F2")
    d.box("batt", 230, 70, 190, 56, ["24 V source", "bench supply; 6S 5 Ah later"])
    d.box("bms", 460, 70, 190, 56, ["Fuse + protection", "pack cutoffs with battery"])
    d.box("cont", 820, 70, 190, 56, ["Main contactor", "switches the motor bus"], stroke=RED, stroke_w=1.8)
    d.box("estop", 1040, 56, 110, 44, ["E-stop button", "tail"], stroke=RED, size=11)
    d.box("mstop", 1040, 112, 110, 44, ["Safety MCU", "stop output"], stroke=RED, size=11)
    d.connect("dock", "r", "batt", "l", color=INK, width=2.2)
    d.connect("batt", "r", "bms", "l", color=INK, width=2.2)
    d.connect("bms", "r", "cont", "l", "24 V", color=INK, width=2.2)
    d.connect("estop", "l", "cont", "r", color=RED, fb=0.3)
    d.connect("mstop", "l", "cont", "r", color=RED, fb=0.7)
    d.box("dc12", 150, 170, 190, 50, ["DC-DC 24 to 12 V, 8 A", "always-on rail"])
    d.box("dc5", 520, 170, 190, 50, ["DC-DC 12 to 5 V, 6 A", "always-on rail"])
    d.route("bms", "b", "dc12", "t", [(498, 148), (245, 148)], fa=0.2, fb=0.5, color=INK, width=2.2)
    d.connect("dc12", "r", "dc5", "l", color=INK, width=2.2)

    def rail(x0, x1, y, label):
        d.parts.append(f'<path d="M {x0},{y} L {x1},{y}" stroke="{INK}" stroke-width="4" stroke-linecap="round"/>')
        d.note(x0, y - 8, label, fill=INK)

    rail(40, 420, 262, "12 V RAIL")
    rail(460, 780, 262, "5 V RAIL")
    rail(810, 1140, 262, "MOTOR BUS, 24 V")
    d.arrow([(245, 220), (245, 262)], color=INK, width=2.2, owners=("dc12",))
    d.arrow([(615, 220), (615, 262)], color=INK, width=2.2, owners=("dc5",))
    d.arrow([(915, 126), (915, 262)], color=INK, width=2.2, owners=("cont",))
    d.box("jet", 40, 300, 210, 80, ["Jetson Orin Nano Super", "NVMe SSD, up to 25 W", "8 GB shared memory"])
    d.box("rad", 270, 300, 150, 80, ["Wi-Fi", "M.2 card in dev kit", "5G only if sponsored"])
    d.box("mcu", 460, 300, 180, 80, ["Safety + RT MCU", "STM32G474 Nucleo", "3x CAN controllers"], stroke=RED)
    d.box("sens", 655, 300, 125, 80, ["IMU, ToF x4", "bumpers, LEDs", "SPI / I2C / GPIO"])
    d.box("legdrv", 810, 300, 155, 80, ["12 driver boards", "12 joints (8 at first)", "brake resistors"])
    d.box("armdrv", 985, 300, 155, 80, ["Arm servo bridge", "CAN to servo bus", "6x STS3215, 12 V"])
    for key in ("jet", "rad", "mcu", "sens", "legdrv", "armdrv"):
        x, y, w, h = d.boxes[key]
        d.arrow([(x + w / 2, 262), (x + w / 2, y)], color=INK, width=2.2, owners=(key,))
    d.connect("jet", "r", "rad", "l", dashed=True, both=True)
    d.connect("sens", "l", "mcu", "r", dashed=True, both=True)
    d.route("jet", "b", "mcu", "b", [(218, 410), (490, 410)], fa=0.85, fb=0.17, dashed=True, both=True,
            label="UART / CAN: heartbeat + skill commands", lab_at=1, lab_dy=-6)
    d.parts.append(f'<path d="M 550,432 L 1062,432" stroke="{LINE}" stroke-width="2.4" stroke-dasharray="6 4" stroke-linecap="round"/>')
    d.note(806, 452, "2 CAN 2.0B BUSES FROM THE SAFETY MCU: LEFT LEGS, RIGHT LEGS, 6 DRIVER BOARDS EACH", anchor="middle")
    for key, fa in (("mcu", 0.5), ("legdrv", 0.55), ("armdrv", 0.5)):
        x, y, w, h = d.boxes[key]
        d.arrow([(x + w * fa, y + h), (x + w * fa, 432)], dashed=True, both=True, owners=(key,))
    d.parts.append(f'<path d="M 100,470 L 360,470" stroke="{LINE}" stroke-width="2.4" stroke-dasharray="6 4" stroke-linecap="round"/>')
    d.note(230, 464, "USB 3 / I2S", anchor="middle")
    d.arrow([(103, 380), (103, 470)], dashed=True, both=True, owners=("jet",))
    d.box("oak", 40, 500, 125, 54, ["OAK-D Lite", "USB 3"], fill="#F3F4F2")
    d.box("micb", 180, 500, 110, 54, ["Mic array", "USB"], fill="#F3F4F2")
    d.box("spk", 305, 500, 125, 54, ["Speaker", "I2S amplifier"], fill="#F3F4F2")
    for key in ("oak", "micb", "spk"):
        x, y, w, h = d.boxes[key]
        d.arrow([(x + w / 2, y), (x + w / 2, 470)], dashed=True, owners=(key,))
    d.note(40, 595, "Power, walking / standing (estimate from simulated torque, to measure): leg joints 150 to 250 W / about 100 W, Jetson 25 W, MCU, sensors, radio 8 W. Phase 2 pack: 110 Wh.")
    d.save(os.path.join(HERE, "fig2-electrical-power.svg"))


# ---------------------------------------------------------------------------
# Figure 3: Spoken-request data flow
# ---------------------------------------------------------------------------
def fig_pipeline():
    d = Diagram(1180, 520, "Figure 3. Spoken-request data flow and latency budget",
                "End of speech to spoken confirmation: under 2 s on the Jetson (PR-11). Per-stage targets in each block.")
    yA, yB = 90, 230
    d.box("mic", 30, yA, 110, 60, ["Mic array", "16 kHz, 4 ch"], fill="#F3F4F2")
    d.box("ww", 180, yA, 140, 60, ["Wake word", "openWakeWord"])
    d.box("asr", 395, yA, 150, 60, ["ASR", "Whisper small, 0.7 s"])
    d.box("rag", 635, yA, 160, 60, ["Memory retrieval", "hybrid search, <200 ms"])
    d.box("ctx", 830, 84, 160, 72, ["Context assembly", "rules, skill menu, speaker", "preferences, memories, map"])
    d.box("llm", 1015, 84, 145, 72, ["Local LLM", "3B Q4, 1st token <0.5 s", "one skill call (JSON)"])
    d.box("cam", 30, yB, 110, 60, ["OAK-D Lite", "RGB 10 fps"], fill="#F3F4F2")
    d.box("face", 180, yB, 140, 60, ["Face ID", "on OAK-D, <100 ms"])
    d.box("voice", 395, yB, 150, 60, ["Speaker ID", "ECAPA-TDNN, 300 ms"])
    d.box("fuse", 635, yB, 160, 60, ["Identity fusion", "s = 0.6 f + 0.4 v"])
    d.box("val", 1015, 220, 145, 72, ["Validator + TTS", "args vs map, objects", "speaks the plan"])
    d.box("exec", 1015, 360, 145, 60, ["Skill executor", "to safety MCU"])
    d.box("learn", 30, 360, 330, 60, ["Post-task extraction", "facts, preferences, corrections to memory"])
    d.connect("mic", "r", "ww", "l")
    d.connect("ww", "r", "asr", "l", "triggered")
    d.connect("asr", "b", "voice", "t", "utterance", lab_dx=45, lab_dy=4)
    d.connect("cam", "r", "face", "l")
    d.route("face", "b", "fuse", "b", [(250, 340), (683, 340)], fa=0.5, fb=0.3, label="f score", lab_at=1, lab_dy=-6)
    d.connect("voice", "r", "fuse", "l", "v score")
    d.connect("asr", "r", "rag", "l", "request text", fb=0.3)
    d.connect("fuse", "t", "rag", "b", "speaker card", fa=0.7, fb=0.7, lab_dx=52, lab_dy=4)
    d.connect("rag", "r", "ctx", "l", fb=0.5)
    d.connect("ctx", "r", "llm", "l")
    d.connect("llm", "b", "val", "t", "JSON skill call", lab_dx=-62, lab_dy=4)
    d.connect("val", "b", "exec", "t", "user says yes", lab_dx=-58, lab_dy=4)
    d.connect("exec", "l", "learn", "r", "outcome + transcript")
    d.route("learn", "t", "rag", "t", [(169, 72), (715, 72)], fa=0.42, fb=0.5, label="writes memories", lab_at=1, lab_dy=-6)
    d.note(30, 450, "Guest path: if fusion returns guest, retrieval is limited to what the guest said and to public skills; no memories about other people enter the context (FR-20).")
    d.note(30, 470, "Ask path: 0.55 <= s < 0.70 triggers 'Is that you, Maria?' before any memory is retrieved.")
    d.note(30, 490, "Example confirmation: 'Bringing you the 10 mm wrench from the workbench, handle first.'")
    d.save(os.path.join(HERE, "fig3-voice-request-pipeline.svg"))


# ---------------------------------------------------------------------------
# Figure 4: Fetch-and-hand-over flowchart
# ---------------------------------------------------------------------------
def fig_fetch():
    d = Diagram(1000, 940, "Figure 4. Fetch-and-hand-over flowchart",
                "Expo demo task. Any state exits to SAFE on E-stop, heartbeat loss, a person closer than 0.3 m while moving, or battery below 10 %.")
    cx, w, h = 380, 320, 56
    x0 = cx - w / 2

    def state(key, y, lines, **kw):
        d.box(key, x0, y, w, h, lines, **kw)

    def decision(key, y, lines):
        d.box(key, x0, y, w, h, lines, fill="#FFF8E6", stroke=ORANGE, dashed=True)

    ys = dict(idle=80, wake=160, known=240, retrieve=320, interpret=400, confirm=480, nav=560, found=640, pick=720, deliver=800)
    state("idle", ys["idle"], ["IDLE", "on dock or standing, listening for wake word"])
    state("wake", ys["wake"], ["WAKE", "turn head to the voice, look for a face"])
    decision("known", ys["known"], ["Speaker identified?", "fusion score and margin above threshold"])
    state("retrieve", ys["retrieve"], ["RETRIEVE", "preferences + memories for this speaker"])
    state("interpret", ys["interpret"], ["INTERPRET", "LLM picks one skill with arguments"])
    decision("confirm", ys["confirm"], ["User confirms?", "spoken yes / no, at most 2 re-asks"])
    state("nav", ys["nav"], ["NAVIGATE", "to remembered place, crouch if floor level"])
    decision("found", ys["found"], ["Object found?", "YOLO + depth within 1 m of expected pose"])
    state("pick", ys["pick"], ["PICK", "select hand, grasp, lift, retry up to 2x"])
    state("deliver", ys["deliver"], ["DELIVER + HAND OVER", "preferred distance, release on tug or 'got it'"])
    rx = cx + 230
    d.box("safe", rx, ys["idle"], 240, h, ["SAFE", "crouch and hold, needs owner reset"], stroke=RED, stroke_w=1.8)
    d.box("guest", rx, ys["known"], 240, h, ["GUEST MODE", "public skills only, no personal memory"])
    d.box("search", rx, ys["found"], 240, h, ["SEARCH NEARBY", "scan the room, ask the user after 60 s"])
    d.box("learn", rx, ys["deliver"], 240, h, ["LEARN + DOCK", "store outcome and corrections, dock"])
    chain = ["idle", "wake", "known", "retrieve", "interpret", "confirm", "nav", "found", "pick", "deliver"]
    yes = {("known", "retrieve"), ("confirm", "nav"), ("found", "pick")}
    for a, b in zip(chain, chain[1:]):
        d.connect(a, "b", b, "t", "yes" if (a, b) in yes else None, lab_dx=-22, lab_dy=2)
    d.connect("known", "r", "guest", "l", "no", lab_dy=-6)
    d.connect("found", "r", "search", "l", "no", lab_dy=-6)
    d.route("guest", "b", "interpret", "r", [(rx + 120, 330), (rx + 120, 428)], fa=0.5, fb=0.5, label="limited skill set", lab_at=1, lab_dx=58, lab_dy=4)
    d.route("search", "b", "pick", "r", [(rx + 120, 740), (rx + 120, 748)], fa=0.5, fb=0.5, label="found", lab_at=1, lab_dx=36, lab_dy=4)
    d.route("search", "t", "confirm", "r", [(rx + 120, 620), (rx + 120, 508)], fa=0.5, fb=0.5, label="not found: ask user", lab_at=1, lab_dx=72, lab_dy=4)
    d.route("confirm", "l", "interpret", "l", [(x0 - 60, 508), (x0 - 60, 428)], fa=0.5, fb=0.5, label="no: re-ask", lab_at=1, lab_dx=-40, lab_dy=4)
    d.connect("deliver", "r", "learn", "l")
    d.route("learn", "r", "idle", "t", [(rx + 270, 828), (rx + 270, 60), (cx, 60)], fa=0.5, fb=0.5, label="back to IDLE", lab_at=1, lab_dx=46, lab_dy=4)
    d.note(60, 150, "Entry to SAFE from any state:", fill=RED)
    d.note(60, 166, "E-stop pressed", fill=RED)
    d.note(60, 182, "heartbeat lost > 200 ms", fill=RED)
    d.note(60, 198, "person < 0.3 m, moving", fill=RED)
    d.note(60, 214, "battery < 10 %", fill=RED)
    d.note(60, 880, "Yellow dashed blocks are decisions. White blocks are states. SAFE is drawn once; every state has an exit to it.")
    d.save(os.path.join(HERE, "fig4-fetch-flowchart.svg"))


# ---------------------------------------------------------------------------
# Figure 5: Identity fusion and enrollment
# ---------------------------------------------------------------------------
def fig_identity():
    d = Diagram(1060, 500, "Figure 5. Identity: face + voice fusion and enrollment",
                "All embeddings stay on the robot. Raw enrollment images and audio are deleted after templates are computed.")
    d.box("cam", 30, 90, 130, 56, ["Camera", "OAK-D RGB"], fill="#F3F4F2")
    d.box("det", 190, 90, 150, 56, ["Face detect", "SCRFD, on OAK-D"])
    d.box("arc", 370, 90, 150, 56, ["Face embedding", "ArcFace, 512-d"])
    d.box("fm", 550, 90, 190, 56, ["Match templates", "cosine, best of 5-8, gives f"])
    d.box("mic", 30, 200, 130, 56, ["Mic array", "after wake word"], fill="#F3F4F2")
    d.box("vad", 190, 200, 150, 56, ["VAD, 2-4 s clip", "noise suppression"])
    d.box("eca", 370, 200, 150, 56, ["Voice embedding", "ECAPA-TDNN, 192-d"])
    d.box("vm", 550, 200, 190, 56, ["Match voiceprints", "cosine, best of 2, gives v"])
    d.box("fuse", 840, 120, 210, 90, ["Fusion", "s = 0.6 f + 0.4 v, both present", "one signal: stricter threshold"])
    for a, b in [("cam", "det"), ("det", "arc"), ("arc", "fm"), ("mic", "vad"), ("vad", "eca"), ("eca", "vm")]:
        d.connect(a, "r", b, "l")
    d.connect("fm", "r", "fuse", "l", fa=0.3, fb=0.3, elbow="mid-h")
    d.connect("vm", "r", "fuse", "l", fa=0.3, fb=0.7, elbow="mid-h")
    d.box("ok", 840, 270, 210, 50, ["IDENTIFIED, with tier", "s >= 0.70, margin >= 0.10"], stroke=GREEN)
    d.box("ask", 840, 340, 210, 50, ["ASK TO CONFIRM", "0.55 <= s < 0.70"], stroke=ORANGE)
    d.box("guest", 840, 410, 210, 50, ["GUEST (default)", "s < 0.55 or no enrolled match"], stroke=RED)
    d.connect("fuse", "b", "ok", "t")
    d.route("ok", "l", "ask", "l", [(820, 295), (820, 365)], fa=0.5, fb=0.5, label="else", lab_at=1, lab_dx=-18, lab_dy=4)
    d.route("ask", "l", "guest", "l", [(820, 365), (820, 435)], fa=0.5, fb=0.5, label="else", lab_at=1, lab_dx=-18, lab_dy=4)
    d.box("own", 30, 330, 180, 56, ["Owner command", "'This is my daughter Maria'"], fill="#F3F4F2")
    d.box("enr", 265, 330, 220, 56, ["Enrollment", "5-8 face templates, 2 voiceprints"])
    d.box("rec", 530, 330, 210, 56, ["Person record", "name, relationship, tier"])
    d.connect("own", "r", "enr", "l", "opt-in", lab_dy=-6)
    d.connect("enr", "r", "rec", "l")
    d.route("rec", "r", "fm", "r", [(775, 369), (775, 132)], fa=0.7, fb=0.75, label="templates", lab_at=1, lab_dx=40, lab_dy=4)
    d.route("rec", "r", "vm", "r", [(760, 350), (760, 242)], fa=0.35, fb=0.75, label="voiceprints", lab_at=1, lab_dx=38, lab_dy=4)
    d.note(30, 420, "Tiers: owner > family > caregiver > guest.")
    d.note(30, 440, "'Forget <name>' deletes templates, voiceprints, the person record")
    d.note(30, 460, "and every memory whose subject is that person (FR-13).")
    d.save(os.path.join(HERE, "fig5-identity-fusion.svg"))


# ---------------------------------------------------------------------------
# Figure 6: Memory architecture
# ---------------------------------------------------------------------------
def fig_memory():
    d = Diagram(1180, 600, "Figure 6. Personal memory: stores, read path (RAG) and write path",
                "No model retraining. Learning = writing structured memories that are retrieved into the LLM context on the next request.")
    d.band(20, 70, 360, 300, "READ PATH  ·  BEFORE EVERY REQUEST", BAND_BLUE, BLUE)
    d.box("q", 40, 100, 320, 50, ["Query builder", "request text + speaker name + tier"])
    d.box("ret", 40, 175, 320, 72, ["Hybrid retrieval", "BM25 + vector, filtered by audience", "top 8 memories, prefs, matching objects"])
    d.box("ctx", 40, 272, 320, 72, ["Context assembler", "rules, skill menu, speaker card, prefs", "memories with dates, map, request"])
    d.connect("q", "b", "ret", "t")
    d.connect("ret", "b", "ctx", "t")
    d.band(410, 70, 360, 300, "STORES  ·  SSD ON THE MAIN COMPUTER  ·  PLAIN FILES", BAND_GRAY)
    d.box("sql", 430, 100, 320, 140, ["SQLite", "people, objects, places, preferences,", "tasks, memories", "(subject, audience, kind, confidence, time)"], size=12)
    d.box("vec", 430, 265, 320, 80, ["Vector index", "sqlite-vec or LanceDB, 384-d bge-small", "10k chunks ~ 15 MB, ms-level search"])
    d.connect("ret", "r", "sql", "l", "SQL", fa=0.35, fb=0.5, both=True, elbow="mid-h", lab_at=1, lab_dx=-16, lab_dy=4)
    d.connect("ret", "r", "vec", "l", "kNN", fa=0.8, fb=0.5, both=True, elbow="mid-h", lab_at=1, lab_dx=-16, lab_dy=4)
    d.band(800, 70, 360, 300, "WRITE PATH  ·  AFTER EVERY TASK OR TURN", BAND_GREEN, GREEN)
    d.box("ext", 820, 100, 320, 72, ["Extraction prompt, local LLM", "transcript + outcome become JSON facts,", "preferences, corrections, object places"])
    d.box("wr", 820, 197, 320, 72, ["Memory writer", "newer correction with confidence >= old", "replaces it, keeps superseded_by link"])
    d.box("con", 820, 294, 320, 60, ["Consolidation, nightly on dock", "dedupe > 0.95, summarize > 30 days, decay"])
    d.connect("ext", "b", "wr", "t")
    d.connect("wr", "b", "con", "t")
    d.connect("wr", "l", "sql", "r", "rows", fa=0.3, fb=0.65, elbow="mid-h", lab_at=1, lab_dx=16, lab_dy=4)
    d.connect("wr", "l", "vec", "r", "embed + insert", fa=0.8, fb=0.4, elbow="mid-h", lab_at=1, lab_dx=50, lab_dy=4)
    d.connect("con", "l", "vec", "r", fa=0.5, fb=0.75, elbow="mid-h", dashed=True)
    d.box("llm", 40, 420, 320, 60, ["Local LLM, 3B, on the Jetson", "returns one skill call"])
    d.box("exe", 430, 420, 320, 60, ["Skill executor", "validates, runs, records outcome"])
    d.box("usr", 820, 420, 320, 60, ["Transcript", "requests, confirmations, corrections"])
    d.connect("ctx", "b", "llm", "t", "context", fa=0.5, fb=0.5, lab_dx=30, lab_dy=4)
    d.connect("llm", "r", "exe", "l", "skill JSON")
    d.connect("exe", "r", "usr", "l", "outcome")
    d.route("usr", "t", "ext", "r", [(1108, 395), (1155, 395), (1155, 136)], fa=0.9, fb=0.5, label="after task", lab_at=1, lab_dy=-6)
    d.note(40, 530, "Scoping: Maria's 'my mug' resolves to Maria's alias. A guest asking about the owner gets 'I can't share that'. 'Forget Maria' empties every row with subject = Maria.")
    d.note(40, 550, "Targets: retrieval < 200 ms at 10k chunks (PR-12); a preference told once is applied on the next request 9 of 10 times (PR-13).")
    d.save(os.path.join(HERE, "fig6-memory-architecture.svg"))


# ---------------------------------------------------------------------------
# Figure 7: Leg actuator unit
# ---------------------------------------------------------------------------
def fig_actuator():
    d = Diagram(1060, 400, "Figure 7. Leg joint built by the team: a capstan (rope) drive",
                "Per joint: about USD 95 in parts; 25.4 N·m peak designed at hip and knee, 14.5 at abduction (to be measured in December). Twelve per robot.")
    d.box("bus", 30, 110, 130, 56, ["Motor bus 24 V", "+ CAN 2.0B"], fill="#F3F4F2")
    d.band(190, 80, 560, 120, "ONE JOINT  ·  ONE DRIVER BOARD BEHIND EVERY MOTOR", BAND_GRAY)
    d.box("drv", 210, 110, 160, 70, ["FOC driver board", "MKS XDrive Mini", "ODrive 0.5.1 firmware"])
    d.box("mot", 400, 110, 150, 70, ["Brushless outrunner", "TYI 5008, rewound", "by hand to 90 KV"])
    d.box("gear", 580, 110, 150, 70, ["Rope drive, no gears", "21:1 hip and knee", "12:1 abduction"])
    d.box("out", 790, 100, 240, 90, ["Printed drum sector", "abduction: turns the carriage", "hip: thigh; knee: rod to the shank"])
    d.box("mnt", 790, 230, 240, 60, ["Inside the body", "hip + knee motors in a carriage", "abduction motors in the core"], size=11)
    d.box("rod", 400, 230, 330, 60, ["Knee rod beside the thigh", "knee motor at the hip drives the shank", "through a rod, so the shank stays light"], size=11)
    d.connect("bus", "r", "drv", "l")
    d.connect("drv", "r", "mot", "l", both=True)
    d.connect("mot", "r", "gear", "l")
    d.connect("gear", "r", "out", "l", "rope")
    d.connect("out", "b", "mnt", "t", fa=0.5, fb=0.5)
    d.route("out", "b", "rod", "t", [(850, 215), (565, 215)], fa=0.25, fb=0.5, label="knee output", lab_at=1, lab_dy=-6)
    d.note(30, 338, "Bench test with the first joint (Dec): peak and continuous torque, backdrive friction, bandwidth, temperature after 10 min of holding.")
    d.note(30, 352, "The other seven joints are ordered only after it passes. Rope: 1 mm Dyneema DM20 (low creep), tensioned at both ends of each sector.")
    d.note(30, 380, "First phase: hip pitch and knee on four legs, abduction joints held still. Drawing: cad/capstan_dog.py. Loads: sim/capstan.")
    d.save(os.path.join(HERE, "fig7-leg-actuator.svg"))


if __name__ == "__main__":
    fig_system()
    fig_electrical()
    fig_pipeline()
    fig_fetch()
    fig_identity()
    fig_memory()
    fig_actuator()
    print("done")

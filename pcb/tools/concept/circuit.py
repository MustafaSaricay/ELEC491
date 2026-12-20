"""Whole-system wiring diagrams for the two boards, read from the routed layouts.

Writes esp32_circuit_2layer.svg and esp32_circuit_1layer.svg in the repository root:
battery, EMS, step-down, Raspberry Pi, and the board (ESP32, drivers, PING dividers, capacitors)
with every connector in its real pin order and the external part wired to it.
Run with a Python that has numpy (the Pi venv):  python circuit.py
"""
import os
import pickle
import re
from html import escape

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.abspath(os.path.join(HERE, "..", "..", "..")) + "/"

GPIO = {"TX0": 1, "RX0": 3, "TX2": 17, "RX2": 16, "VP": 36, "VN": 39}
COL = {"servo": "#e8890c", "en": "#0f9d74", "step": "#9b36c9", "dir": "#5b3fd1", "i2c": "#1c6fd1",
       "ping": "#0f8a99", "pwr": "#d42a2a", "v33": "#d42a2a", "gnd": "#1d1d1d", "coil": "#8a5a00",
       "usb": "#8a8a8a"}
TMC_SIG = ["EN", "MS1", "MS2", "RX", "TX", "CLK", "STEP", "DIR"]
TMC_PWR = ["VS", "GND", "A2", "A1", "B1", "B2", "VIO", "GND"]
ROW = 26

X_ESP_R = 620     # ESP32 right pin column
X_DRV_L = 900     # driver signal pins
X_DRV_R = 1060    # driver power pins
X_NODE = 960      # PING divider node
X_CONN = 1270     # connector pins (board edge side)
X_DEV = 1390      # external device pins
X_PCB0, X_PCB1 = 300, 1320
X_RAIL = 1700     # EMS VS rail on the right


def gpio_of(pin):
    if pin in GPIO:
        return GPIO[pin]
    m = re.fullmatch(r"D(\d+)", pin)
    return int(m.group(1)) if m else None


def kind(net):
    if net == "GND" or net.startswith("PGND"):
        return "gnd"
    if net == "3V3":
        return "v33"
    if net in ("5VS", "5VP") or net.startswith("VS"):
        return "pwr"
    if net == "SERVO":
        return "servo"
    for k in ("EN", "STEP", "DIR"):
        if net.startswith(k):
            return k.lower()
    if net[:3] in ("SDA", "SCL"):
        return "i2c"
    if re.fullmatch(r"P\d[LH]", net):
        return "ping"
    if re.fullmatch(r"M\d[AB]\d", net):
        return "coil"
    return "nc"


def T(x, y, s, cls="t", anchor="start", extra=""):
    return f'<text class="{cls}" x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}"{extra}>{escape(str(s))}</text>'


class Diagram:
    def __init__(self, b, which):
        self.b, self.which = b, which
        self.two = which == "2L"
        self.o = []
        nm = lambda nid: b.nets[nid]["name"]
        self.pads = {}
        for p in b.pads:
            self.pads.setdefault(p["comp"], []).append(dict(p, net=nm(p["net"])))
        self.comp = {c["name"]: c for c in b.comps}
        self.on_net = {}
        for c, ps in self.pads.items():
            for p in ps:
                self.on_net.setdefault(p["net"], []).append((c, p["pin"]))
        self.ref = (lambda r: {"C3a": "C3", "C3b": "C4"}.get(r, r)) if self.two else (lambda r: r)
        self.ends = {}       # net -> list of (x, y) endpoints to join

    # ---- primitives -------------------------------------------------------------------
    def line(self, pts, color, w=2.4, dash=""):
        d = "M" + " L".join(f"{x:.1f} {y:.1f}" for x, y in pts)
        da = f' stroke-dasharray="{dash}"' if dash else ""
        self.o.append(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{w}" stroke-linejoin="round"{da}/>')

    def dot(self, x, y, color):
        self.o.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="4" fill="{color}"/>')

    def gnd(self, x, y):
        """Ground symbol hanging from (x, y)."""
        self.line([(x, y), (x, y + 8)], COL["gnd"], 2)
        for i, hw in enumerate((9, 6, 3)):
            self.line([(x - hw, y + 8 + 4 * i), (x + hw, y + 8 + 4 * i)], COL["gnd"], 1.8)

    def tag(self, x, y, net, side="left"):
        """Power label at the end of a short stub."""
        k = kind(net)
        txt = {"5VS": "+5.1 V", "5VP": "+5.1 V", "3V3": "3V3", "GND": "GND"}.get(net, net)
        dx = -26 if side == "left" else 26
        self.line([(x, y), (x + dx, y)], COL[k], 2.2)
        anchor = "end" if side == "left" else "start"
        self.o.append(T(x + dx + (-4 if side == "left" else 4), y + 4, txt, "lab", anchor, f' style="fill:{COL[k]}"'))

    def res_h(self, x1, x2, y, label, color):
        mid = (x1 + x2) / 2
        self.line([(x1, y), (mid - 20, y)], color)
        self.line([(mid + 20, y), (x2, y)], color)
        self.o.append(f'<rect x="{mid - 20}" y="{y - 6}" width="40" height="12" rx="2" fill="#fff" stroke="#333" stroke-width="1.6"/>')
        self.o.append(T(mid, y - 10, label, "sm", "middle"))

    def res_v(self, x, y1, y2, label, color):
        mid = (y1 + y2) / 2
        self.line([(x, y1), (x, mid - 16)], color)
        self.line([(x, mid + 16), (x, y2)], color)
        self.o.append(f'<rect x="{x - 6}" y="{mid - 16}" width="12" height="32" rx="2" fill="#fff" stroke="#333" stroke-width="1.6"/>')
        self.o.append(T(x + 10, mid + 4, label, "sm"))

    def cap_v(self, x, y1, y2, label, top_color, bot_color):
        mid = (y1 + y2) / 2
        self.line([(x, y1), (x, mid - 3)], top_color)
        self.line([(x, mid + 3), (x, y2)], bot_color)
        self.line([(x - 9, mid - 3), (x + 9, mid - 3)], "#333", 2.4)
        self.o.append(f'<path d="M{x - 9} {mid + 6} Q{x} {mid + 1} {x + 9} {mid + 6}" fill="none" stroke="#333" stroke-width="2.4"/>')
        self.o.append(T(x + 6, mid - 7, "+", "sm"))
        self.o.append(T(x + 14, mid + 4, label, "sm"))

    def pin(self, x, y, label, side, color="#185fa5", cls="pin"):
        self.o.append(f'<rect x="{x - 6}" y="{y - 6}" width="12" height="12" rx="2" fill="#fff" stroke="{color}"/>')
        if side == "in-left":       # label inside a block to the right of the pin
            self.o.append(T(x + 11, y + 4, label, cls))
        elif side == "in-right":
            self.o.append(T(x - 11, y + 4, label, cls, "end"))

    def join(self, net, cx=None):
        """Draw the net from its endpoints: straight if on one row, else through channel cx."""
        pts = self.ends.get(net, [])
        if len(pts) < 2:
            return
        c = COL[kind(net)]
        ys = sorted({y for _, y in pts})
        if len(ys) == 1:
            xs = [x for x, _ in pts]
            self.line([(min(xs), ys[0]), (max(xs), ys[0])], c)
            for x, y in pts:
                if min(xs) < x < max(xs):
                    self.dot(x, y, c)
            return
        for x, y in pts:
            self.line([(x, y), (cx, y)], c)
        self.line([(cx, ys[0]), (cx, ys[-1])], c)
        for x, y in pts:
            if ys[0] < y < ys[-1] or sum(1 for _, yy in pts if yy == y) > 1:
                self.dot(cx, y, c)

    def add(self, net, x, y):
        self.ends.setdefault(net, []).append((x, y))

    # ---- the diagram ------------------------------------------------------------------
    def build(self):
        b, o = self.b, self.o
        two = self.two
        conns = {c["name"]: c for c in b.comps if c["kind"] == "conn"}
        y = 200

        # right-hand column, top to bottom: rows for every connector
        rows = {}      # (ref, pin index) -> y

        def place(ref, y0):
            for i, p in enumerate(self.pads[ref]):
                rows[(ref, i)] = y0 + i * ROW
            return y0 + len(self.pads[ref]) * ROW

        sections = []
        # I2C + servo
        for ref in ("J5", "J6", "J7", "J8"):
            y = place(ref, y) + 18
        sections.append(("sensors_top_end", y))
        y += 30
        # drivers: VS pair + motor connector beside each driver, J15 under U2
        drv = {}
        pairs = [("U2", "J10" if "VS1" in [p["net"] for p in self.pads["J10"]] else "J11", "J12"),
                 ("U3", None, "J13")]
        # which terminal feeds which driver
        vs_of = {}
        for ref in ("J10", "J11"):
            nets = [p["net"] for p in self.pads[ref]]
            vs_of["U2" if "VS1" in nets else "U3"] = ref
        for u, _, mref in pairs:
            y += 34
            drv[u] = y
            place(vs_of[u], y)
            place(mref, y + 2 * ROW)
            y += 8 * ROW
            if u == "U2" and "J15" in conns:
                y += 14
                y = place("J15", y)
            y += 26
        y += 20
        ping_top = y
        ping = {}
        for ref in ("J1", "J2", "J3", "J4"):
            ping[ref] = y
            y = place(ref, y) + 36
        bottom = y

        # ---- connectors on the board edge, with external parts --------------------------
        # board outline
        o.insert(0, f'<rect x="{X_PCB0}" y="120" width="{X_PCB1 - X_PCB0}" height="{bottom - 80}" rx="14" '
                    f'fill="#f3f8f4" stroke="#2f7d4f" stroke-width="2.5"/>')
        o.insert(1, T(X_PCB0 + 18, bottom + 22, f'PCB ({"two-layer, KiCad board" if two else "single-layer concept"})',
                      "h", extra=' style="fill:#2f7d4f"'))
        for ref, c in conns.items():
            if ref in ("J9", "J14"):
                continue
            ps = self.pads[ref]
            ys = [rows[(ref, i)] for i in range(len(ps))]
            # connector body straddling the board edge
            o.append(f'<rect x="{X_CONN - 12}" y="{ys[0] - 13}" width="{X_PCB1 - X_CONN + 24}" height="{ys[-1] - ys[0] + 26}" '
                     f'rx="3" fill="#fbf3d9" stroke="#b8932b"/>')
            o.append(T(X_CONN - 16, ys[0] - 2, ref, "ref", "end"))
            for i, p in enumerate(ps):
                yy = ys[i]
                sq = i == 0
                o.append(f'<rect x="{X_CONN - 5}" y="{yy - 5}" width="10" height="10" rx="{0 if sq else 5}" fill="#b8932b"/>')
                o.append(T(X_CONN + 12, yy + 4, p["pin"], "cpin"))
                net = p["net"]
                k = kind(net)
                # outside wire to the device (motor-supply pins go to the EMS rail instead)
                if not (net.startswith("VS") or net.startswith("PGND")):
                    self.line([(X_PCB1 + 12, yy), (X_DEV, yy)], COL[k])
                # inside: power pins get a label, others are joined later
                if net in ("3V3", "GND", "5VS", "5VP"):
                    self.tag(X_CONN - 5, yy, net)
                else:
                    self.add(net, X_CONN - 5, yy)
            # external device block
            self.device(ref, c, ys)

        # ---- drivers ------------------------------------------------------------------
        for u in ("U2", "U3"):
            y0 = drv[u]
            o.append(f'<rect x="{X_DRV_L}" y="{y0 - 22}" width="{X_DRV_R - X_DRV_L}" height="{8 * ROW + 18}" rx="6" fill="#2a2a2a"/>')
            o.append(T((X_DRV_L + X_DRV_R) / 2, y0 - 30, f"{u}  TMC2209", "h", "middle"))
            # pads were added in datasheet order, so the first GND is pin 10 (motor GND)
            pw = [q for q in self.pads[u] if q["pin"] in TMC_PWR]
            ps = {p["pin"] + ("2" if p["pin"] == "GND" and i == 1 else ""): p for i, p in enumerate(pw)}
            sig = {p["pin"]: p for p in self.pads[u] if p["pin"] in TMC_SIG}
            for i, nmn in enumerate(TMC_SIG):
                yy = y0 + i * ROW
                net = sig[nmn]["net"]
                used = not net.startswith("nc:")
                self.pin(X_DRV_L, yy, nmn if used else f"{nmn} open" if nmn.startswith("MS") else f"{nmn} n.c.",
                         "in-left", "#888", "dpin" if used else "dnc")
                if used:
                    self.add(net, X_DRV_L - 6, yy)
            for i, nmn in enumerate(TMC_PWR):
                key = nmn + ("2" if nmn == "GND" and i == 1 else "")
                p = ps[key]
                yy = y0 + i * ROW
                self.pin(X_DRV_R, yy, nmn, "in-right", "#888", "dpin")
                net = p["net"]
                if kind(net) in ("v33",) or net == "GND":
                    self.tag(X_DRV_R + 6, yy, net, "right")
                else:
                    self.add(net, X_DRV_R + 6, yy)
            # bulk capacitor on VS, right beside the driver
            vsnet = ps["VS"]["net"]
            pg = ps["GND2"]["net"]
            cref = next(self.ref(c) for c, _ in self.on_net[vsnet] if c.startswith("C"))
            cx = X_DRV_R + 32
            self.cap_v(cx, y0, y0 + ROW, "", COL["pwr"], COL["gnd"])
            self.dot(cx, y0, COL["pwr"])
            self.dot(cx, y0 + ROW, COL["gnd"])
            o.append(T(cx, y0 - 9, f"{cref} 100 µF", "sm", "middle"))
            # EN pull-up
            en = sig["EN"]["net"]
            rref = next((c for c, _ in self.on_net[en] if c.startswith("R")), None)
            if rref and (two and u == "U2" or not two):
                rx = X_DRV_L - 36
                self.res_v(rx, y0 - 58, y0 - 8, f"{rref} 10k", COL["en"])
                o.append(T(rx, y0 - 63, "3V3", "lab", "middle", f' style="fill:{COL["v33"]}"'))
                self.add(en, rx, y0 - 8)

        # ---- PING dividers --------------------------------------------------------------
        for ref in ("J1", "J2", "J3", "J4"):
            y0 = ping[ref]
            sigp = next(p for p in self.pads[ref] if p["pin"] == "SIG")
            hi = sigp["net"]
            lo = hi[:-1] + "L"
            rs = sorted({c for c, _ in self.on_net[hi] if c.startswith("R")}, key=lambda r: int(r[1:]))
            rb = sorted({c for c, _ in self.on_net[lo] if c.startswith("R")} - set(rs), key=lambda r: int(r[1:]))
            nx = X_NODE
            self.dot(nx, y0, COL["ping"])
            self.res_h(nx, nx + 110, y0, f"{rs[0]} 1k", COL["ping"])
            self.add(hi, nx + 110, y0)
            self.res_v(nx, y0, y0 + 2 * ROW + 6, f"{rb[0]} 1k8", COL["ping"])
            self.gnd(nx, y0 + 2 * ROW + 6)
            self.add(lo, nx, y0)

        # ---- ESP32 --------------------------------------------------------------------
        esp = self.pads["U1"]
        used = [p for p in esp if not p["net"].startswith("nc:") and kind(p["net"]) not in ("v33", "gnd")]

        def dest_y(net):
            ys = [yy for (x, yy) in self.ends.get(net, [])]
            return min(ys) if ys else 0
        used.sort(key=lambda p: dest_y(p["net"]))
        py = {}
        last = 150
        for p in used:
            want = dest_y(p["net"])
            py[p["net"]] = max(want, last + 30)
            last = py[p["net"]]
        top_e = min(py.values()) - 70
        bot_e = max(py.values()) + 40
        ex0 = 460
        o.append(f'<rect x="{ex0}" y="{top_e}" width="{X_ESP_R - ex0}" height="{bot_e - top_e}" rx="10" fill="#e6f1fb" stroke="#185fa5" stroke-width="1.5"/>')
        o.append(T((ex0 + X_ESP_R) / 2, top_e + 24, "U1  ESP32 DevKit V1", "h", "middle"))
        o.append(T((ex0 + X_ESP_R) / 2, top_e + 40, "plugs into the socket", "sm", "middle"))
        for p in used:
            yy = py[p["net"]]
            g = gpio_of(p["pin"])
            self.pin(X_ESP_R, yy, f"GPIO{g}", "in-right")
            self.add(p["net"], X_ESP_R + 6, yy)
        # left side: USB, 3V3, GND
        ly = top_e + 80
        self.pin(ex0, ly, "USB", "in-left")
        self.usb_y = ly
        self.pin(ex0, ly + 70, "3V3", "in-left")
        self.tag(ex0 - 6, ly + 70, "3V3")
        o.append(T(ex0 - 8, ly + 88, "out → sensors,", "sm", "end"))
        o.append(T(ex0 - 8, ly + 101, "driver VIO, pull-ups", "sm", "end"))
        self.pin(ex0, ly + 120, "GND", "in-left")
        self.line([(ex0 - 6, ly + 120), (ex0 - 22, ly + 120)], COL["gnd"], 2)
        self.gnd(ex0 - 22, ly + 120)

        # ---- channels and joins ---------------------------------------------------------
        esp_nets = [p["net"] for p in sorted(used, key=lambda p: py[p["net"]])]
        n = len(esp_nets)
        for i, net in enumerate(esp_nets):
            # channels between the ESP32 and the drivers, spread out; later nets further right
            cx = 645 + i * (205 / max(1, n - 1))
            self.join(net, cx)
        others = [nt for nt in self.ends if nt not in esp_nets]
        others.sort(key=lambda nt: min(yy for _, yy in self.ends[nt]))
        k = 0
        for net in others:
            pts = self.ends[net]
            if kind(net) == "ping":       # divider top resistor -> connector SIG
                self.join(net, X_CONN - 110)
            else:
                self.join(net, X_DRV_R + 60 + (k % 8) * 16)
                k += 1

        # ---- outside the board: power -------------------------------------------------
        self.power(bottom, rows, vs_of)
        return bottom

    def device(self, ref, c, ys):
        o = self.o
        lab = c["label"]
        names = {"MPU9250": "MPU9250 IMU", "AS5600 #1": "AS5600 encoder #1", "AS5600 #2": "AS5600 encoder #2",
                 "servo": "Steering servo", "motor 1": "Stepper motor 1", "motor 2": "Stepper motor 2",
                 "motor 2 (1 driver)": "Stepper motor 2", "PING front": "PING))) front",
                 "PING rear": "PING))) rear", "PING left": "PING))) left", "PING right": "PING))) right"}
        if lab.startswith("VS"):
            return
        sub = {"motor 2": "with two drivers", "motor 2 (1 driver)": "here instead of J13, U3 left out",
               "MPU9250": "I²C bus 0, address 0x68", "AS5600 #1": "I²C bus 0, address 0x36",
               "AS5600 #2": "I²C bus 1, address 0x36", "servo": "signal from GPIO13" if True else ""}.get(lab, "")
        hdr = {"PING": "own header: GND · 5V · SIG (5V in the middle)",
               "MPU9250": "module: VCC GND SCL SDA … use jumpers",
               "AS5600": "module: VCC OUT GND DIR SCL SDA GPO",
               "servo": "plug: signal · + · − (straight in)"}
        hk = next((k for k in hdr if lab.startswith(k) or k in lab), None)
        dashed = "J15" == ref
        h = max(ys[-1] - ys[0] + 30, 46)
        top = (ys[0] + ys[-1]) / 2 - h / 2
        w = 290 if lab.startswith("motor") else 210
        o.append(f'<rect x="{X_DEV}" y="{top}" width="{w}" height="{h}" rx="7" fill="{"#fff" if dashed else "#faf3e6"}" '
                 f'stroke="#a5743a" {"stroke-dasharray=\"6 4\"" if dashed else ""}/>')
        wire = {"A2": "green", "A1": "yellow", "B1": "white", "B2": "red"} if lab.startswith("motor") else {}
        for i, p in enumerate(self.pads[ref]):
            o.append(T(X_DEV + 10, ys[i] + 4, p["pin"] + (f"  {wire[p['pin']]}" if p["pin"] in wire else ""), "dpin2"))
        o.append(T(X_DEV + w - 10, (ys[0] + ys[-1]) / 2 + (0 if sub else 4), names.get(lab, lab), "h2", "end"))
        if sub:
            o.append(T(X_DEV + w - 10, (ys[0] + ys[-1]) / 2 + 15, sub, "sm", "end"))
        if hk:
            o.append(T(X_DEV + w + 12, (ys[0] + ys[-1]) / 2 + 4, hdr[hk], "sm"))
            if hk == "AS5600":
                o.append(T(X_DEV + w + 12, (ys[0] + ys[-1]) / 2 + 18, "tie DIR to GND (or 3V3), do not leave it open", "sm"))

    def power(self, bottom, rows, vs_of):
        o = self.o
        two = self.two
        # Raspberry Pi, next to the ESP32 USB pin
        uy = self.usb_y
        o.append(f'<rect x="40" y="{uy - 50}" width="200" height="100" rx="8" fill="#eaf3de" stroke="#3b6d11"/>')
        o.append(T(140, uy - 14, "Raspberry Pi 5", "h", "middle"))
        o.append(T(140, uy + 6, "carlink server", "sm", "middle"))
        o.append(T(140, uy + 22, "+ control process", "sm", "middle"))
        self.line([(240, uy), (X_PCB0 + 154, uy)], COL["usb"], 6)
        o.append(T(270, uy - 10, "USB", "sm", "middle"))
        o.append(T(270, uy + 22, "5 V + serial", "sm", "middle"))

        # J9 (and J14) on the left board edge, fed by the step-down
        feeds = ["J9"] + (["J14"] if "J14" in self.pads else [])
        jy = uy + 250
        sd_y = jy + 10
        sd_box = len(o)          # the box is inserted here once the feed rows are known
        # step-down -> Pi power
        self.line([(140, sd_y - 40), (140, uy + 50)], COL["pwr"])
        my = (sd_y - 40 + uy + 50) / 2
        o.append(T(148, my - 30, "5 V + GND to Pi", "sm"))
        o.append(T(148, my - 16, "GPIO pins 2 (5 V), 6 (GND)", "sm"))
        cx2 = 140
        self.line([(cx2, my + 4), (cx2 + 30, my + 4)], COL["pwr"], 2)
        self.cap_v(cx2 + 30, my + 4, my + 34, "", COL["pwr"], COL["gnd"])
        self.gnd(cx2 + 30, my + 34)
        o.append(T(cx2 + 46, my + 18, "C2 470 µF", "sm"))
        o.append(T(cx2 + 46, my + 31, "+ 100 nF at the Pi", "sm"))
        y = jy - 20
        for ref in feeds:
            ps = self.pads[ref]
            ys = [y + i * ROW for i in range(len(ps))]
            o.append(f'<rect x="{X_PCB0 - 12}" y="{ys[0] - 13}" width="34" height="{ys[-1] - ys[0] + 26}" rx="3" fill="#fbf3d9" stroke="#b8932b"/>')
            o.append(T(X_PCB0 - 14, ys[0] - 20, f'{ref}  {self.comp[ref]["label"]}', "ref"))
            for i, p in enumerate(ps):
                yy = ys[i]
                sq = p["pin"] == "−" if (two and ref == "J9") else i == 0   # KiCad J9: pad 1 is −
                o.append(f'<rect x="{X_PCB0 - 5}" y="{yy - 5}" width="10" height="10" rx="{0 if sq else 5}" fill="#b8932b"/>')
                net = p["net"]
                k = kind(net)
                # outside: from the step-down
                self.line([(240, yy), (X_PCB0 - 5, yy)], COL[k])
                o.append(T(X_PCB0 - 18, yy - 5, p["pin"], "cpin", "end"))
                # inside: label
                self.line([(X_PCB0 + 5, yy), (X_PCB0 + 40, yy)], COL[k], 2.2)
                txt = "+5.1 V" if k == "pwr" else "GND"
                o.append(T(X_PCB0 + 44, yy + 4, txt, "lab", extra=f' style="fill:{COL[k]}"'))
            # C1 on the servo feed
            if ref == "J9":
                plus = next(ys[i] for i, p in enumerate(ps) if kind(p["net"]) == "pwr")
                cx = X_PCB0 + 110
                self.cap_v(cx, plus + 22, plus + 56, "C1 1000 µF", COL["pwr"], COL["gnd"])
                o.append(T(cx, plus + 17, "+5.1 V", "lab", "middle", f' style="fill:{COL["pwr"]}"'))
                self.gnd(cx, plus + 56)
            last_feed = ys[-1]
            y = ys[-1] + 110
        sd_h = max(90, last_feed + 30 - (sd_y - 40))
        o[sd_box:sd_box] = [
            f'<rect x="40" y="{sd_y - 40}" width="200" height="{sd_h}" rx="8" fill="#fbe9e9" stroke="#b33"/>',
            T(140, sd_y - 8, "Step-down 5.1 V", "h", "middle"),
            T(140, sd_y + 12, "Pi 5 + servo + PINGs", "sm", "middle")]
        sd_bottom = sd_y - 40 + sd_h
        # battery + EMS at the bottom left
        by = bottom + 70
        o.append(f'<rect x="40" y="{by}" width="160" height="80" rx="8" fill="#fbe9e9" stroke="#b33"/>')
        o.append(T(120, by + 36, "Battery", "h", "middle"))
        o.append(T(120, by + 56, "main pack", "sm", "middle"))
        o.append(f'<rect x="260" y="{by}" width="190" height="80" rx="8" fill="#fbe9e9" stroke="#b33"/>')
        o.append(T(355, by + 36, "EMS", "h", "middle"))
        o.append(T(355, by + 56, "battery management", "sm", "middle"))
        self.line([(200, by + 40), (260, by + 40)], COL["pwr"])
        # EMS -> step-down input
        self.line([(300, by), (300, by - 30), (210, by - 30), (210, sd_bottom)], COL["pwr"])
        o.append(T(215, by - 36, "step-down input", "sm"))
        # EMS VS rail up the right side to J10 / J11
        ry = by + 24
        self.line([(450, ry), (X_RAIL, ry)], COL["pwr"])
        self.line([(450, ry + 30), (X_RAIL + 30, ry + 30)], COL["gnd"])
        tops = []
        for u, ref in vs_of.items():
            for i, p in enumerate(self.pads[ref]):
                yy = rows[(ref, i)]
                if p["net"].startswith("VS"):
                    self.line([(X_PCB1 + 12, yy), (X_RAIL, yy)], COL["pwr"])
                    tops.append((X_RAIL, yy, "pwr"))
                else:
                    self.line([(X_PCB1 + 12, yy), (X_RAIL + 30, yy)], COL["gnd"])
                    tops.append((X_RAIL + 30, yy, "gnd"))
        for k, x in (("pwr", X_RAIL), ("gnd", X_RAIL + 30)):
            yy = [t[1] for t in tops if t[2] == k]
            self.line([(x, min(yy)), (x, ry if k == "pwr" else ry + 30)], COL[k])
            for v in yy:
                if v != min(yy):
                    self.dot(x, v, COL[k])
        o.append(T(470, ry - 8, "VS (motor supply), one wire pair to each driver terminal", "sm"))
        o.append(T(X_RAIL - 10, min(t[1] for t in tops) - 40, "from the EMS", "sm", "end"))
        for u, ref in vs_of.items():
            yy = rows[(ref, 0)]
            o.append(T(X_PCB1 + 20, yy - 22 if True else yy, f'{ref}  {self.comp[ref]["label"]} → {u}', "ref"))
        return by + 110

    def render(self):
        bottom = self.build()
        H = bottom + 260
        W = 1820
        two = self.two
        title = "ELEC 491 car: complete wiring, " + ("two-layer board (KiCad)" if two else "single-layer board (concept)")
        notes = ([
            "Pins match the current config.h: servo GPIO13, STEP 25, DIR 26, EN 27 shared by both drivers; "
            "I²C bus 0 GPIO21/22, bus 1 GPIO32/33; PING 4 / 16 / 17 / 14.",
        ] if two else [
            "These pins DIFFER from the current config.h: each driver has its own STEP / DIR / EN; "
            "I²C bus 0 GPIO23/22, bus 1 GPIO26/27; PING 5 / 17 / 16 / 4. Two 5.1 V inputs (J9 servo, J14 PINGs).",
        ]) + ["Connector pins are drawn in their real order on the board (■ = pin 1). "
              "Power pins carry a label instead of a wire: every '+5.1 V', '3V3' and 'GND' label is the same net."]
        head = [T(40, 40, title, "h", extra=' style="font-size:20px"')]
        for i, n in enumerate(notes):
            head.append(T(40, 62 + 17 * i, n, "s"))
        legend = [("servo", "servo"), ("en", "EN"), ("step", "STEP"), ("dir", "DIR"), ("i2c", "I²C"),
                  ("ping", "PING"), ("pwr", "power"), ("gnd", "ground"), ("coil", "motor coil"), ("usb", "USB")]
        lx, ly = 40, H - 60
        for k, nmn in legend:
            head.append(f'<path d="M{lx} {ly} H{lx + 36}" stroke="{COL[k]}" stroke-width="4"/>')
            head.append(T(lx + 44, ly + 4, nmn, "s"))
            lx += 60 + 9 * len(nmn) + 20
        head.append(T(40, H - 30, "● = wires joined here; wires that cross without a dot are not connected. "
                      "All grounds are common (EMS −, step-down −, Pi and board GND).", "s"))
        style = """<style>
 .h { font-size: 15px; font-weight: bold; fill: #1d1d1d; }
 .h2 { font-size: 13.5px; font-weight: bold; fill: #1d1d1d; }
 .t { font-size: 13px; fill: #1d1d1d; }
 .s { font-size: 12px; fill: #555; }
 .sm { font-size: 11px; fill: #555; }
 .pin { font-size: 12px; font-family: Menlo, Consolas, monospace; fill: #1d1d1d; }
 .dpin { font-size: 12px; font-family: Menlo, Consolas, monospace; fill: #fff; }
 .dnc { font-size: 12px; font-family: Menlo, Consolas, monospace; fill: #9a9a9a; }
 .dpin2 { font-size: 12px; font-family: Menlo, Consolas, monospace; fill: #1d1d1d; }
 .cpin { font-size: 11px; font-family: Menlo, Consolas, monospace; fill: #6b5413; }
 .ref { font-size: 12px; font-weight: bold; fill: #6b5413; }
 .lab { font-size: 11.5px; font-weight: bold; }
</style>"""
        return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H:.0f}" viewBox="0 0 {W} {H:.0f}" '
                f'font-family="Helvetica, Arial, sans-serif">\n<title>{escape(title)}</title>\n{style}\n'
                f'<rect width="{W}" height="{H:.0f}" fill="#fff"/>\n' + "\n".join(head + self.o) + "\n</svg>\n")


def main():
    for which, name in (("2L", "esp32_circuit_2layer.svg"), ("1L", "esp32_circuit_1layer.svg")):
        b = pickle.load(open(os.path.join(HERE, f"best_{which}.pkl"), "rb"))
        open(OUT + name, "w").write(Diagram(b, which).render())
        print("wrote", OUT + name)


if __name__ == "__main__":
    main()

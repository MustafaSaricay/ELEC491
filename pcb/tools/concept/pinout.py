"""Pinout sheets for the two boards, read from the routed layouts (best_1L.pkl / best_2L.pkl).

Writes esp32_pinout_1layer.svg and esp32_pinout_2layer.svg in the repository root:
a board map (where each connector is, pin 1 marked), the ESP32 socket with every pin's job,
and one card per connector listing its pins in physical order.
Run with a Python that has numpy (the Pi venv):  python pinout.py
"""
import os
import pickle
import re
from html import escape

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.abspath(os.path.join(HERE, "..", "..", "..")) + "/"
CELL = 0.635

GPIO = {"TX0": 1, "RX0": 3, "TX2": 17, "RX2": 16, "VP": 36, "VN": 39}

COLOR = {"servo": "#e8890c", "en": "#0f9d74", "step": "#9b36c9", "dir": "#5b3fd1", "i2c": "#1c6fd1",
         "ping": "#0f8a99", "pwr": "#d42a2a", "gnd": "#1d1d1d", "coil": "#8a5a00", "nc": "#9a9a9a"}

DEVICE_NOTE = {
    "MPU9250": "Module pins of the same name. AD0 to GND on the module: I²C address 0x68.",
    "AS5600 #1": "Module pins of the same name. Fixed address 0x36; DIR pin set on the module.",
    "AS5600 #2": "Module pins of the same name, on the second I²C bus (same 0x36 address).",
    "servo": "S = signal (orange/yellow wire), + = red, − = brown/black.",
    "PING front": "PING))) pins SIG / 5V / GND, same names. SIG is 5 V on this side.",
    "PING rear": "PING))) pins SIG / 5V / GND, same names. SIG is 5 V on this side.",
    "PING left": "PING))) pins SIG / 5V / GND, same names. SIG is 5 V on this side.",
    "PING right": "PING))) pins SIG / 5V / GND, same names. SIG is 5 V on this side.",
    "motor 1": "A1 + A2 = one coil, B1 + B2 = the other. Swap A1/A2 to reverse direction.",
    "motor 2": "A1 + A2 = one coil, B1 + B2 = the other. Swap A1/A2 to reverse direction.",
    "motor 2 (1 driver)": "Parallel to J12 (U2). For one-driver use: leave U3 out, plug motor 2 here.",
    "5.1 V in": "From the 5.1 V step-down: servo, C1 and all four PINGs.",
    "5.1 V in (servo)": "From the 5.1 V step-down: servo and C1.",
    "5.1 V in (PINGs)": "Second 5.1 V pair from the step-down: the four PINGs.",
    "VS 1 (EMS)": "Motor supply for U2 (motor 1), from the EMS.",
    "VS 2 (EMS)": "Motor supply for U3 (motor 2), from the EMS. Unused in one-driver mode.",
}


def gpio_of(pin):
    if pin in GPIO:
        return f"GPIO{GPIO[pin]}"
    m = re.fullmatch(r"D(\d+)", pin)
    return f"GPIO{m.group(1)}" if m else pin


def kind_of(net):
    if net in ("GND",) or net.startswith("PGND"):
        return "gnd"
    if net in ("3V3", "5VS", "5VP") or net.startswith("VS"):
        return "pwr"
    if net == "SERVO":
        return "servo"
    if net.startswith("EN"):
        return "en"
    if net.startswith("STEP"):
        return "step"
    if net.startswith("DIR"):
        return "dir"
    if net[:3] in ("SDA", "SCL"):
        return "i2c"
    if re.fullmatch(r"P\d[LH]", net):
        return "ping"
    if re.fullmatch(r"M\d[AB]\d", net):
        return "coil"
    return "nc"


def T(x, y, s, cls="t", anchor="start", extra=""):
    return f'<text class="{cls}" x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}"{extra}>{escape(str(s))}</text>'


class Sheet:
    def __init__(self, b, which):
        self.b, self.which = b, which
        self.netname = lambda nid: b.nets[nid]["name"]
        self.pads_of = {}
        for p in b.pads:
            self.pads_of.setdefault(p["comp"], []).append(p)
        self.comp = {c["name"]: c for c in b.comps}
        # net -> list of (comp, pin)
        self.on_net = {}
        for p in b.pads:
            self.on_net.setdefault(self.netname(p["net"]), []).append((p["comp"], p["pin"]))
        self.esp = {self.netname(p["net"]): gpio_of(p["pin"]) for p in self.pads_of["U1"]
                    if not self.netname(p["net"]).startswith("nc:")}

    def label(self, ref):
        return self.comp[ref].get("label", ref)

    def plain(self, net):
        """Human name of a net."""
        return {"5VS": "+5.1 V", "5VP": "+5.1 V", "3V3": "+3.3 V", "GND": "GND"}.get(net, net)

    def conn_role(self, net, ref):
        """What a connector pin on `net` is connected to."""
        k = kind_of(net)
        if net in self.esp and k != "pwr" and k != "gnd":
            return f"ESP32 {self.esp[net]}"
        m = re.fullmatch(r"P(\d)H", net)
        if m:
            low = f"P{m.group(1)}L"
            rs = sorted({c for c, _ in self.on_net[net] if c.startswith("R")} |
                        {c for c, _ in self.on_net[low] if c.startswith("R")}, key=lambda r: int(r[1:]))
            return f"ESP32 {self.esp.get(low, '?')} via divider {'/'.join(rs)}"
        if k == "coil":
            drv = next(f"{c} {p}" for c, p in self.on_net[net] if c.startswith("U"))
            return f"driver {drv} output"
        if net.startswith("VS"):
            drv = next(c for c, p in self.on_net[net] if c.startswith("U"))
            return f"motor supply +, to {drv} VS"
        if net.startswith("PGND"):
            drv = next(c for c, p in self.on_net[net] if c.startswith("U"))
            return f"motor supply −, to {drv} GND"
        if net == "3V3":
            return "+3.3 V from the ESP32 regulator"
        if net in ("5VS", "5VP"):
            return "+5.1 V input" if any(c in ("J9", "J14") for c, _ in [(ref, None)]) else "+5.1 V"
        if net == "GND":
            return "ground"
        return net

    def esp_role(self, net):
        """Where an ESP32 pin goes."""
        if net.startswith("nc:"):
            return "—"
        k = kind_of(net)
        if k == "gnd":
            return ""
        if net == "3V3":
            return "+3.3 V out → sensors, driver VIO"
        conns = sorted({c for c, _ in self.on_net[net] if c.startswith("J")}, key=lambda r: int(r[1:]))
        mods = sorted({f"{c} {p}" for c, p in self.on_net[net] if c in ("U2", "U3")})
        m = re.fullmatch(r"P(\d)L", net)
        if m:
            hi = f"P{m.group(1)}H"
            j = next(c for c, _ in self.on_net[hi] if c.startswith("J"))
            return f"{self.label(j)} ({j}) via divider"
        if k in ("en", "step", "dir"):
            r = [c for c, _ in self.on_net[net] if c.startswith("R")]
            return ", ".join(mods) + (f" (+{r[0]} pull-up)" if r else "")
        return ", ".join(f"{c} {self.label(c)}" for c in conns)

    # ---- drawing ------------------------------------------------------------------------
    def svg(self):
        b = self.b
        o = []
        W = 1560
        two = self.which == "2L"
        title = ("ELEC 491 car: two-layer board, pinout" if two else "ELEC 491 car: single-layer board, pinout")
        sub = ([
            "Pins match the current config.h: servo GPIO13, STEP 25, DIR 26, EN 27 (both drivers). "
            "Board: pcb/elec491_board.kicad_pcb (KiCad), drawing esp32_pcb_2layer.svg.",
        ] if two else [
            "Concept board (esp32_pcb_1layer.svg). These pins DIFFER from the current config.h: "
            "each driver has its own STEP / DIR / EN, and I²C / PING use other GPIOs.",
        ]) + ["Pin 1 of every connector is the square pad (■). Cards list pins in the order they sit on the board."]

        o.append(T(40, 40, title, "h", extra=' style="font-size:20px"'))
        for i, s in enumerate(sub):
            o.append(T(40, 62 + 17 * i, s, "s"))
        top = 62 + 17 * len(sub) + 18

        # -- ESP32 card (left) ---------------------------------------------------------
        ex, ey, ew, rh = 250, top + 40, 150, 24
        o.append(T(ex + ew / 2, top + 14, "U1  ESP32 DevKit V1 (socket)", "h", "middle"))
        o.append(T(ex + ew / 2, top + 30, "top view, antenna up, USB down", "s", "middle"))
        pads = self.pads_of["U1"]
        left = [p for p in pads if p["x"] == min(q["x"] for q in pads)]
        right = [p for p in pads if p["x"] == max(q["x"] for q in pads)]
        left.sort(key=lambda p: p["y"]); right.sort(key=lambda p: p["y"])
        o.append(f'<rect x="{ex}" y="{ey}" width="{ew}" height="{rh * 15 + 70}" rx="8" fill="#e6f1fb" stroke="#185fa5"/>')
        o.append(f'<rect x="{ex + 20}" y="{ey + 6}" width="{ew - 40}" height="34" rx="3" fill="#cfe2f6" stroke="#185fa5" stroke-dasharray="4 3"/>')
        o.append(T(ex + ew / 2, ey + 27, "antenna", "s", "middle"))
        o.append(f'<rect x="{ex + ew / 2 - 16}" y="{ey + rh * 15 + 58}" width="32" height="16" rx="2" fill="#b5d4f4" stroke="#185fa5"/>')
        o.append(T(ex + ew / 2, ey + rh * 15 + 90, "USB → Pi 5 (power + serial)", "s", "middle"))
        for side, plist in (("L", left), ("R", right)):
            for i, p in enumerate(plist):
                y = ey + 56 + i * rh
                net = self.netname(p["net"])
                k = kind_of(net) if not net.startswith("nc:") else "nc"
                col = COLOR[k]
                g = gpio_of(p["pin"])
                pinname = p["pin"] if g == p["pin"] else f'{p["pin"]}'
                if side == "L":
                    px = ex
                    o.append(f'<rect x="{px - 7}" y="{y - 7}" width="14" height="14" rx="2" fill="#fff" stroke="#185fa5"/>')
                    o.append(T(px + 12, y + 4, pinname, "pin"))
                    if k != "nc":
                        o.append(f'<path d="M{px - 7} {y} H{px - 30}" stroke="{col}" stroke-width="3"/>')
                        o.append(T(px - 36, y - 2, (g if g != p["pin"] else "") + ("  " if g != p["pin"] else "") + self.plain(net), "net", "end", f' style="fill:{col}"'))
                        o.append(T(px - 36, y + 10, self.esp_role(net), "s2", "end"))
                    else:
                        o.append(T(px - 14, y + 4, "not used", "nc", "end"))
                else:
                    px = ex + ew
                    o.append(f'<rect x="{px - 7}" y="{y - 7}" width="14" height="14" rx="2" fill="#fff" stroke="#185fa5"/>')
                    o.append(T(px - 12, y + 4, pinname, "pin", "end"))
                    if k != "nc":
                        o.append(f'<path d="M{px + 7} {y} H{px + 30}" stroke="{col}" stroke-width="3"/>')
                        o.append(T(px + 36, y - 2, (g + "  " if g != p["pin"] else "") + self.plain(net), "net", "start", f' style="fill:{col}"'))
                        o.append(T(px + 36, y + 10, self.esp_role(net), "s2"))
                    else:
                        o.append(T(px + 14, y + 4, "not used", "nc"))
        esp_bottom = ey + rh * 15 + 100

        # -- board map (right) ---------------------------------------------------------
        s = min(820 / b.W, 470 / b.H)
        bx = 700 + (820 - b.W * s) / 2
        by = top + 30
        X = lambda c: bx + c * s
        Y = lambda c: by + c * s
        o.append(T(bx + b.W * s / 2, top + 14, "Board map (component side, top view)", "h", "middle"))
        o.append(f'<rect x="{X(0)}" y="{Y(0)}" width="{b.W * s}" height="{b.H * s}" rx="6" fill="#1f4d36" stroke="#0e2a1d" stroke-width="2"/>')
        for (hx, hy) in b.holes:
            o.append(f'<circle cx="{X(hx)}" cy="{Y(hy)}" r="{2.2 * s}" fill="#fff"/>')
        for c in b.comps:
            if c["kind"] == "module":
                x0, y0, x1, y1 = c["box"]
                o.append(f'<rect x="{X(x0)}" y="{Y(y0)}" width="{(x1 - x0) * s}" height="{(y1 - y0) * s}" rx="3" fill="#2d6a4c" stroke="#cfe" stroke-dasharray="4 3"/>')
                o.append(T(X((x0 + x1) / 2), Y((y0 + y1) / 2) + 5, c["name"], "mapw", "middle"))
            elif c["kind"] in ("part", "cap"):
                x1, y1, x2, y2 = c["p"]
                o.append(f'<line x1="{X(x1)}" y1="{Y(y1)}" x2="{X(x2)}" y2="{Y(y2)}" stroke="#c9b27c" stroke-width="{1.6 * s}" stroke-linecap="round" opacity="0.8"/>')
        if getattr(b, "antenna", None):
            ax0, ay0, ax1, ay1 = b.antenna
            o.append(f'<rect x="{X(ax0)}" y="{Y(ay0)}" width="{(ax1 - ax0) * s}" height="{(ay1 - ay0) * s}" fill="none" stroke="#cfe" stroke-dasharray="2 3"/>')
        for c in b.comps:
            if c["kind"] != "conn":
                continue
            x0, y0, x1, y1 = c["box"]
            o.append(f'<rect x="{X(x0)}" y="{Y(y0)}" width="{(x1 - x0) * s}" height="{(y1 - y0) * s}" rx="2" fill="#f6d365" fill-opacity="0.25" stroke="#f6d365" stroke-width="1.5"/>')
            for i, p in enumerate(self.pads_of[c["name"]]):
                r = (1.4 if p["r"] == 1 else 2.4) * s
                if i == 0:
                    o.append(f'<rect x="{X(p["x"]) - r}" y="{Y(p["y"]) - r}" width="{2 * r}" height="{2 * r}" fill="#f6d365"/>')
                else:
                    o.append(f'<circle cx="{X(p["x"])}" cy="{Y(p["y"])}" r="{r}" fill="#f6d365"/>')
            # reference beside the connector, toward the board centre
            cx, cy = (X(x0) + X(x1)) / 2, (Y(y0) + Y(y1)) / 2
            side = c.get("side")
            if side == "inner":
                o.append(T(cx, Y(y0) - 5, c["name"], "mapb", "middle"))
            elif side == "top":
                o.append(T(cx, Y(y1) + 13, c["name"], "mapb", "middle"))
            elif side == "bottom":
                o.append(T(cx, Y(y0) - 5, c["name"], "mapb", "middle"))
            elif side == "left":
                o.append(T(X(x1) + 4, cy + 4, c["name"], "mapb"))
            else:
                o.append(T(X(x0) - 4, cy + 4, c["name"], "mapb", "end"))
        map_bottom = Y(b.H) + 20

        # -- connector cards -----------------------------------------------------------
        order = ["power", "motors", "sensors"]
        groups = {"power": [], "motors": [], "sensors": []}
        for c in b.comps:
            if c["kind"] != "conn":
                continue
            lab = c["label"]
            g = "power" if ("V in" in lab or "VS" in lab) else "motors" if "motor" in lab else "sensors"
            groups[g].append(c)
        for g in groups.values():
            g.sort(key=lambda c: int(c["name"][1:]))
        cards = [c for g in order for c in groups[g]]
        cw, gap = 365, 18
        cols = 4
        y_start = max(esp_bottom, map_bottom) + 30
        o.append(T(40, y_start - 8, "Connectors", "h", extra=' style="font-size:17px"'))
        col_y = [y_start] * cols
        for c in cards:
            ci = col_y.index(min(col_y))
            x, y = 40 + ci * (cw + gap), col_y[ci]
            pads = self.pads_of[c["name"]]
            note = DEVICE_NOTE.get(c["label"], "")
            h = 34 + 20 * len(pads) + 34
            o.append(f'<rect x="{x}" y="{y}" width="{cw}" height="{h}" rx="7" fill="#fafafa" stroke="#c8c8c8"/>')
            o.append(T(x + 12, y + 22, f'{c["name"]}  {c["label"]}', "h"))
            for i, p in enumerate(pads):
                net = self.netname(p["net"])
                k = kind_of(net)
                yy = y + 46 + 20 * i
                o.append(T(x + 14, yy, ("■ 1" if i == 0 else f"  {i + 1}"), "pin"))
                o.append(f'<rect x="{x + 48}" y="{yy - 11}" width="44" height="15" rx="3" fill="{COLOR[k]}"/>')
                o.append(T(x + 70, yy, p["pin"], "pw", "middle"))
                o.append(T(x + 100, yy, self.conn_role(net, c["name"]), "t"))
            # wrap the note to two lines
            words, lines, cur = note.split(), [], ""
            for w_ in words:
                if len(cur) + len(w_) > 58:
                    lines.append(cur); cur = w_
                else:
                    cur = (cur + " " + w_).strip()
            if cur:
                lines.append(cur)
            for i, ln in enumerate(lines[:2]):
                o.append(T(x + 14, y + 46 + 20 * len(pads) + 2 + 14 * i, ln, "s2"))
            col_y[ci] = y + h + gap
        H = max(col_y) + 70
        legend = [("servo", "servo"), ("en", "EN"), ("step", "STEP"), ("dir", "DIR"), ("i2c", "I²C"),
                  ("ping", "PING"), ("pwr", "power"), ("gnd", "ground"), ("coil", "motor coil")]
        lx = 40
        for k, name in legend:
            o.append(f'<rect x="{lx}" y="{H - 45}" width="26" height="12" rx="3" fill="{COLOR[k]}"/>')
            o.append(T(lx + 32, H - 35, name, "s"))
            lx += 40 + 9 * len(name) + 30
        o.append(T(40, H - 14, "PING dividers: 1 kΩ from SIG to the GPIO, 1.8 kΩ from the GPIO to GND, so the 5.1 V echo reaches the ESP32 as 3.28 V. "
                   "All grounds are common.", "s"))
        style = """<style>
 .h { font-size: 15px; font-weight: bold; fill: #1d1d1d; }
 .t { font-size: 12.5px; fill: #1d1d1d; }
 .s { font-size: 12px; fill: #555; }
 .s2 { font-size: 11px; fill: #666; }
 .pin { font-size: 12px; font-family: Menlo, Consolas, monospace; fill: #1d1d1d; }
 .pw { font-size: 11px; font-family: Menlo, Consolas, monospace; fill: #fff; font-weight: bold; }
 .nc { font-size: 11px; font-family: Menlo, Consolas, monospace; fill: #9a9a9a; }
 .net { font-size: 12px; font-weight: bold; font-family: Menlo, Consolas, monospace; }
 .mapw { font-size: 13px; fill: #dff; font-weight: bold; }
 .mapb { font-size: 12px; fill: #fff; font-weight: bold; }
</style>"""
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H:.0f}" viewBox="0 0 {W} {H:.0f}" '
                f'font-family="Helvetica, Arial, sans-serif">\n<title>{escape(title)}</title>\n{style}\n'
                f'<rect width="{W}" height="{H:.0f}" fill="#ffffff"/>\n')
        return head + "\n".join(o) + "\n</svg>\n"


def main():
    for which, name in (("1L", "esp32_pinout_1layer.svg"), ("2L", "esp32_pinout_2layer.svg")):
        b = pickle.load(open(os.path.join(HERE, f"best_{which}.pkl"), "rb"))
        open(OUT + name, "w").write(Sheet(b, which).svg())
        print("wrote", OUT + name)


if __name__ == "__main__":
    main()

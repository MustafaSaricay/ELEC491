"""Build elec491_board.kicad_sch from the finished board, so the two always agree.

Every symbol gets a global label (the net name) on each connected pin and a no-connect
flag on the rest. Symbol UUIDs match the footprint paths written by build_pcb.py, so
KiCad's "Update PCB from Schematic" pairs them up.
Run with KiCad's Python, after build_pcb.py.
"""
import json
import os
import re
import uuid

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
NAME = "elec491_board"
SYMDIR = "/Applications/KiCad/KiCad.app/Contents/SharedSupport/symbols/"
ROOT = str(uuid.uuid5(uuid.NAMESPACE_URL, "elec491/root-sheet"))


# ---- tiny s-expression reader / writer ----------------------------------------------
TOK = re.compile(r'\s*(?:(\()|(\))|("(?:[^"\\]|\\.)*")|([^\s()"]+))')


def parse(text):
    stack, cur = [], []
    for m in TOK.finditer(text):
        if m.group(1):
            stack.append(cur)
            cur = []
        elif m.group(2):
            done = cur
            cur = stack.pop()
            cur.append(done)
        elif m.group(3) is not None:
            cur.append(("s", m.group(3)))
        elif m.group(4) is not None:
            cur.append(m.group(4))
    return cur


def dump(x, ind=0):
    if isinstance(x, tuple):
        return x[1]
    if isinstance(x, list):
        if not any(isinstance(c, list) for c in x):
            return "(" + " ".join(dump(c) for c in x) + ")"
        head = []
        rest = []
        for c in x:
            (rest if (rest or isinstance(c, list)) else head).append(c)
        s = "(" + " ".join(dump(c) for c in head)
        for c in rest:
            s += "\n" + "\t" * (ind + 1) + dump(c, ind + 1)
        return s + "\n" + "\t" * ind + ")"
    return str(x)


def sval(x):
    return x[1][1:-1] if isinstance(x, tuple) else x


LIBS = {}


def lib_symbol(lib, name):
    """Return the symbol s-expr from a library, with `extends` resolved, renamed to lib:name."""
    if lib not in LIBS:
        path = os.path.join(PRJ, "elec491.kicad_sym") if lib == "elec491" else SYMDIR + lib + ".kicad_sym"
        LIBS[lib] = {sval(s[1]): s for s in parse(open(path).read())[0] if isinstance(s, list) and s[0] == "symbol"}
    sym = LIBS[lib][name]
    ext = next((c for c in sym if isinstance(c, list) and c[0] == "extends"), None)
    if ext:
        parent = lib_symbol(lib, sval(ext[1]))
        pname = sval(ext[1])
        body = []
        for c in parent[2:]:
            if isinstance(c, list) and c[0] == "symbol":
                c = [c[0], ("s", '"' + sval(c[1]).replace(pname, name, 1) + '"')] + c[2:]
            if isinstance(c, list) and c[0] == "property":
                own = next((o for o in sym if isinstance(o, list) and o[0] == "property" and o[1] == c[1]), None)
                c = own or c
            body.append(c)
        sym = ["symbol", ("s", f'"{lib}:{name}"')] + body
        return sym
    return ["symbol", ("s", f'"{lib}:{name}"')] + sym[2:]


PIN_NAMES = {}


def pins_of(sym):
    """[(number, x, y, angle)] of unit 1 / common pins."""
    out = []
    key = sval(sym[1])

    def walk(x):
        if isinstance(x, list):
            if x and x[0] == "pin":
                at = next(c for c in x if isinstance(c, list) and c[0] == "at")
                num = next(c for c in x if isinstance(c, list) and c[0] == "number")
                nm = next(c for c in x if isinstance(c, list) and c[0] == "name")
                PIN_NAMES[(key, sval(num[1]))] = sval(nm[1])
                out.append((sval(num[1]), float(at[1]), float(at[2]), float(at[3]) if len(at) > 3 else 0.0))
            for c in x:
                walk(c)
    walk(sym)
    return out


# ---- what goes where ----------------------------------------------------------------------
def symbol_for(ref, fpid, npads):
    if ref == "U1":
        return "elec491", "ESP32_DevKitV1_30pin"
    if ref in ("U2", "U3"):
        return "elec491", "TMC2209_StepStick"
    if ref.startswith("R"):
        return "Device", "R"
    if ref.startswith("C"):
        return "Device", "C_Polarized"
    if ref.startswith("H"):
        return "Mechanical", "MountingHole"
    if "TerminalBlock" in fpid:
        return "Connector", "Screw_Terminal_01x02"
    return "Connector_Generic", f"Conn_01x{npads:02d}"


# schematic position (mm) of each symbol, A3 sheet
POS = {
    "U1": (75, 95), "U2": (175, 65), "U3": (175, 135),
    "R2": (150, 195), "R3": (150, 210), "R4": (170, 195), "R5": (170, 210),
    "R6": (190, 195), "R7": (190, 210), "R8": (210, 195), "R9": (210, 210),
    "J5": (275, 40), "J6": (275, 68), "J7": (275, 96), "J8": (275, 124), "J9": (275, 148), "J10": (275, 168),
    "J11": (275, 188),
    "J12": (360, 40), "J15": (320, 40), "J13": (360, 72), "J1": (360, 104), "J2": (360, 128), "J3": (360, 152), "J4": (360, 176),
    "R1": (60, 232), "C1": (95, 232), "C3": (130, 232), "C4": (165, 232),
    "H1": (215, 232), "H2": (235, 232), "H3": (255, 232), "H4": (275, 232),
}

NOTES = [
    "ELEC 491 car: ESP32 motor + sensor board (two layers). Modules plug into female headers: U1 ESP32 DevKit V1, U2/U3 TMC2209 StepStick.",
    "Pins as in Android Program/esp32/carlink_esp32/config.h: servo GPIO13, STEP 25, DIR 26, EN 27 (both drivers). New: I2C0 SDA 21 / SCL 22 (MPU9250 J5, AS5600 #1 J6),",
    "I2C1 SDA 32 / SCL 33 (AS5600 #2 J7); PING))) front GPIO4, rear 16, left 17, right 14, each through a 1k (SIG) / 1k8 (GND) divider: 5.1 V echo -> 3.28 V. U2/U3 GND pins 10 and 16 are joined inside each module",
    "(motor ground PGNDx returns through J10/J11). R1 keeps both drivers off while the ESP32 boots. AS5600 DIR pins and the MPU's AD0 are set on the sensor boards, not here.",
    "J15 (M2 alt) is wired in parallel with J12: to run both motors from U2 alone, leave U3 out and plug motor 2 into J15 instead of J13.",
]


def u(seed):
    return str(uuid.uuid5(uuid.NAMESPACE_URL, "elec491/sch/" + seed))


def fmt(v):
    return f"{v:.2f}".rstrip("0").rstrip(".")


def main():
    board = pcbnew.LoadBoard(os.path.join(PRJ, NAME + ".kicad_pcb"))
    sym_uuid = json.load(open(os.path.join(HERE, "symbol_uuids.json")))
    parts = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        pads = {p.GetNumber(): p.GetNetname() for p in fp.Pads() if p.GetNumber()}
        parts.append((ref, fp.GetFPIDAsString(), fp.GetValue(), pads))
    parts.sort(key=lambda p: (p[0][0], int(re.sub(r"\D", "", p[0]) or 0)))

    used = {}
    items = []
    nc_nets = {}
    for ref, fpid, value, pads in parts:
        lib, sname = symbol_for(ref, fpid, len(pads))
        key = f"{lib}:{sname}"
        if key not in used:
            used[key] = lib_symbol(lib, sname)
        sym = used[key]
        sx, sy = (round(v / 2.54) * 2.54 for v in POS[ref])   # symbols on the 2.54 mm grid
        pins = pins_of(sym)
        ys = [-py for (_, _, py, _) in pins] or [0]
        top, bot = sy + min(ys) - 2.54, sy + max(ys) + 2.54
        small = len(pins) == 2 and ref[0] in "RC"     # vertical two-pin parts: text beside the body
        props = [
            ("Reference", ref, (sx + 3, sy - 1.3) if small else (sx, top - 1.5 if pins else sy - 4), False),
            ("Value", value, (sx + 3, sy + 1.3) if small else (sx, bot + 1.5 if pins else sy + 4), False),
            ("Footprint", fpid, (sx, sy), True),
            ("Datasheet", "", (sx, sy), True),
        ]
        bom = "no" if ref.startswith("H") else "yes"
        lines = [f'(symbol (lib_id "{key}") (at {fmt(sx)} {fmt(sy)} 0) (unit 1) (exclude_from_sim no) (in_bom {bom}) '
                 f'(on_board yes) (dnp no) (uuid "{sym_uuid[ref]}")']
        for (pn, pv, (px, py), hide) in props:
            h = " (hide yes)" if hide else ""
            j = " (justify left)" if small and pn in ("Reference", "Value") else ""
            lines.append(f'\t(property "{pn}" "{pv}" (at {fmt(px)} {fmt(py)} 0) (effects (font (size 1.27 1.27)){j}{h}))')
        for (num, _, _, _) in pins:
            lines.append(f'\t(pin "{num}" (uuid "{u(ref + "/pin/" + num)}"))')
        lines.append(f'\t(instances (project "{NAME}" (path "/{ROOT}" (reference "{ref}") (unit 1))))')
        lines.append(")")
        items.append("\n".join(lines))
        # labels / no-connects at the pin ends
        for (num, px, py, ang) in pins:
            ax, ay = sx + px, sy - py
            netname = pads.get(num, "")
            if not netname or netname.startswith("unconnected"):
                items.append(f'(no_connect (at {fmt(ax)} {fmt(ay)}) (uuid "{u(ref + "/nc/" + num)}"))')
                pn = PIN_NAMES.get((key, num), "")
                pn = "" if pn == "~" else pn.replace("/", "{slash}")
                nc_nets[(ref, num)] = f"unconnected-({ref}-{pn + '-' if pn else ''}Pad{num})"
                continue
            lang = {0: 180, 180: 0, 90: 270, 270: 90}[int(ang) % 360]
            just = "right" if lang in (180, 270) else "left"
            items.append(
                f'(global_label "{netname}" (shape passive) (at {fmt(ax)} {fmt(ay)} {lang}) (fields_autoplaced yes) '
                f'(effects (font (size 1.27 1.27)) (justify {just})) (uuid "{u(ref + "/lbl/" + num)}") '
                f'(property "Intersheetrefs" "${{INTERSHEET_REFS}}" (at {fmt(ax)} {fmt(ay)} 0) '
                f'(effects (font (size 1.27 1.27)) (hide yes))))')

    for i, line in enumerate(NOTES):
        items.append(f'(text "{line}" (exclude_from_sim no) (at 20 {252 + 5 * i} 0) '
                     f'(effects (font (size 1.6 1.6)) (justify left)) (uuid "{u("note" + str(i))}"))')

    head = [
        "(kicad_sch",
        "\t(version 20250114)",
        '\t(generator "elec491_build_sch")',
        '\t(generator_version "9.0")',
        f'\t(uuid "{ROOT}")',
        '\t(paper "A3")',
        '\t(title_block (title "ELEC 491 car: ESP32 motor + sensor board") (rev "0.1") '
        '(comment 1 "Generated from the routed board; edit freely in KiCad from here on"))',
        "\t(lib_symbols",
    ]
    body = "\n".join("\t\t" + dump(s, 2) for s in used.values())
    tail = "\t)\n" + "\n".join("\t" + it.replace("\n", "\n\t") for it in items) + \
        '\n\t(sheet_instances (path "/" (page "1")))\n\t(embedded_fonts no)\n)\n'
    with open(os.path.join(PRJ, NAME + ".kicad_sch"), "w") as f:
        f.write("\n".join(head) + "\n" + body + "\n" + tail)
    # give the board's unused pads the net names KiCad derives from the no-connect pins
    for fp in board.GetFootprints():
        for p in fp.Pads():
            nn = nc_nets.get((fp.GetReference(), p.GetNumber()))
            if nn:
                ni = board.FindNet(nn)
                if ni is None:
                    ni = pcbnew.NETINFO_ITEM(board, nn)
                    board.Add(ni)
                p.SetNet(ni)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(os.path.join(PRJ, NAME + ".kicad_pcb"), board)
    print("schematic written:", len(parts), "symbols;", len(nc_nets), "unused pins")


if __name__ == "__main__":
    main()

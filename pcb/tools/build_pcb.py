"""Build elec491_board.kicad_pcb from the routed concept layout (tools/layout_2L.json).

Run with KiCad's own Python (it has the pcbnew module):
  /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 tools/build_pcb.py

Places every footprint so its pads land on the routed layout, adds the tracks and vias,
the board outline, the ESP32 antenna keep-out and a GND pour on the bottom layer.
Rerunning overwrites the board: after you start editing it in KiCad, stop using this script.
"""
import json
import math
import os
import uuid

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
NAME = "elec491_board"
STOCK = "/Applications/KiCad/KiCad.app/Contents/SharedSupport/footprints/"
OX, OY = 100.0, 50.0          # board origin on the page, mm

L = json.load(open(os.path.join(HERE, "layout_2L.json")))
CELL = L["cell"]

# routed net name -> KiCad net name
NETS = {"5VS": "+5V", "5VP": "+5V", "3V3": "+3V3"}
# routed reference -> KiCad reference
REFS = {"C3a": "C3", "C3b": "C4"}
WIDTH = {"sig": 0.3, "thin": 0.4, "pwr": 0.8, "coil": 1.2, "big": 2.0}

VALUES = {
    "U1": "ESP32 DevKit V1 (socket)", "U2": "TMC2209 (socket)", "U3": "TMC2209 (socket)",
    "J15": "M2 alt",   # motor 2 when one driver runs both (J15 is in parallel with J12)
    "R1": "10k", "C1": "1000uF 16V", "C3": "100uF 35V", "C4": "100uF 35V",
    **{f"R{n}": "1k" for n in (2, 4, 6, 8)}, **{f"R{n}": "1k8" for n in (3, 5, 7, 9)},
}


def net_of(n):
    return None if n is None else NETS.get(n, n)


def mm(x):
    return pcbnew.FromMM(x)


def pt(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))


def cell_xy(x, y):
    return OX + x * CELL, OY + y * CELL


def footprint_for(ref, c):
    n = len(c["pads"])
    if ref == "U1":
        return PRJ + "/elec491.pretty", "ESP32_DevKitV1_30pin_Socket", "elec491"
    if ref in ("U2", "U3"):
        return PRJ + "/elec491.pretty", "TMC2209_StepStick_Socket", "elec491"
    if ref.startswith("R"):
        return STOCK + "Resistor_THT.pretty", "R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal", "Resistor_THT"
    if ref == "C1":
        return STOCK + "Capacitor_THT.pretty", "CP_Radial_D10.0mm_P5.00mm", "Capacitor_THT"
    if ref.startswith("C"):
        return STOCK + "Capacitor_THT.pretty", "CP_Radial_D6.3mm_P2.50mm", "Capacitor_THT"
    if c["pads"][0]["r"] == 2:
        return (STOCK + "TerminalBlock_Phoenix.pretty", "TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal",
                "TerminalBlock_Phoenix")
    return STOCK + "Connector_PinHeader_2.54mm.pretty", f"PinHeader_1x{n:02d}_P2.54mm_Vertical", "Connector_PinHeader_2.54mm"


def place_terminal(board, fp, want, centre):
    """Two-pin screw terminal: either pad order, whichever puts the body farthest outward
    (wire entry facing off the board). Returns True if the pads were swapped."""
    best = None
    for swap in (False, True):
        w = {"1": want["2"], "2": want["1"]} if swap else want
        err, rot = place(board, fp, w, check=False)
        if err > 0.2:
            continue
        bb = fp.GetBoundingBox(False)
        cx, cy = pcbnew.ToMM(bb.GetCenter().x), pcbnew.ToMM(bb.GetCenter().y)
        out = math.hypot(cx - centre[0], cy - centre[1])
        if best is None or out > best[0]:
            best = (out, swap)
    swap = best[1]
    place(board, fp, {"1": want["2"], "2": want["1"]} if swap else want)
    return swap


def place(board, fp, want, check=True):
    """Rotate and move fp so that its pads (by number) land on `want` {num: (x, y)}."""
    best = None
    for rot in (0, 90, 180, 270):
        fp.SetOrientationDegrees(rot)
        fp.SetPosition(pt(0, 0))
        pads = {p.GetNumber(): p for p in fp.Pads()}
        p1 = pads["1"].GetPosition()
        ox, oy = want["1"][0] - pcbnew.ToMM(p1.x), want["1"][1] - pcbnew.ToMM(p1.y)
        err = 0.0
        for num, (x, y) in want.items():
            q = pads[num].GetPosition()
            err = max(err, math.hypot(pcbnew.ToMM(q.x) + ox - x, pcbnew.ToMM(q.y) + oy - y))
        if best is None or err < best[0]:
            best = (err, rot, ox, oy)
    err, rot, ox, oy = best
    fp.SetOrientationDegrees(rot)
    fp.SetPosition(pt(ox, oy))
    if check:
        assert err < 0.2, f"{fp.GetReference()}: pads do not fit the layout ({err:.2f} mm)"
    return err, rot


def main():
    board = pcbnew.CreateEmptyBoard()
    board.SetCopperLayerCount(2)
    ds = board.GetDesignSettings()
    ds.SetCopperLayerCount(2)
    tb = board.GetTitleBlock()
    tb.SetTitle("ELEC 491 car: ESP32 motor + sensor board")
    tb.SetRevision("0.1")
    tb.SetComment(0, "Two layers. Generated from the routed concept layout (esp32_pcb_2layer.svg).")

    nets = {}

    def net(name):
        if name not in nets:
            ni = pcbnew.NETINFO_ITEM(board, name)
            board.Add(ni)
            nets[name] = ni
        return nets[name]

    # ---- footprints -----------------------------------------------------------
    pad_index = []   # (net, x, y, radius_mm) for snapping track ends
    sym_uuid = {}
    for ref0, c in L["comps"].items():
        ref = REFS.get(ref0, ref0)
        lib, name, libname = footprint_for(ref, c)
        fp = pcbnew.FootprintLoad(lib, name)
        assert fp is not None, name
        fp.SetFPID(pcbnew.LIB_ID(libname, name))
        fp.SetReference(ref)
        fp.SetValue(VALUES.get(ref, c.get("label", "")))
        u = str(uuid.uuid5(uuid.NAMESPACE_URL, "elec491/" + ref))
        sym_uuid[ref] = u
        fp.SetPath(pcbnew.KIID_PATH("/" + u))
        board.Add(fp)
        want = {}
        for i, p in enumerate(c["pads"], 1):
            want[str(i)] = cell_xy(p["x"], p["y"])
        swapped = False
        if "TerminalBlock" in name:
            swapped = place_terminal(board, fp, want, (OX + L["W"] * CELL / 2, OY + L["H"] * CELL / 2))
        else:
            place(board, fp, want)
        for i, p in enumerate(c["pads"], 1):
            num = str(3 - i) if swapped else str(i)
            pad = next(q for q in fp.Pads() if q.GetNumber() == num)
            n = net_of(p["net"])
            if n:
                pad.SetNet(net(n))
                q = pad.GetPosition()
                pad_index.append((n, pcbnew.ToMM(q.x), pcbnew.ToMM(q.y), pcbnew.ToMM(pad.GetSize(pcbnew.F_Cu).x) / 2))
        # keep reference text readable and off the pads
        fp.Reference().SetTextSize(pcbnew.VECTOR2I(mm(1.0), mm(1.0)))
        fp.Reference().SetTextThickness(mm(0.15))
        if c["kind"] == "conn":
            fp.Value().SetLayer(pcbnew.F_SilkS)
            fp.Value().SetTextSize(pcbnew.VECTOR2I(mm(1.0), mm(1.0)))
            fp.Value().SetTextThickness(mm(0.13))
            fp.SetValue(VALUES.get(ref, c["label"]))

    # mounting holes
    for k, (x, y) in enumerate(L["holes"], 1):
        fp = pcbnew.FootprintLoad(STOCK + "MountingHole.pretty", "MountingHole_3.2mm_M3")
        fp.SetFPID(pcbnew.LIB_ID("MountingHole", "MountingHole_3.2mm_M3"))
        fp.SetReference(f"H{k}")
        fp.SetValue("M3")
        u = str(uuid.uuid5(uuid.NAMESPACE_URL, f"elec491/H{k}"))
        sym_uuid[f"H{k}"] = u
        fp.SetPath(pcbnew.KIID_PATH("/" + u))
        fp.SetPosition(pt(*cell_xy(x, y)))
        board.Add(fp)

    # ---- tracks and vias ------------------------------------------------------------
    def snap(n, x, y):
        for (pn, px, py, r) in pad_index:
            if pn == n and math.hypot(px - x, py - y) <= r + 0.95:
                return px, py
        return None

    necked = []   # tracks that neck down near pads: widened later as far as clearance allows

    def add_track(n, layer, a, b, w, neck=False):
        if a == b:
            return
        t = pcbnew.PCB_TRACK(board)
        t.SetStart(pt(*a))
        t.SetEnd(pt(*b))
        t.SetWidth(mm(w))
        t.SetLayer(layer)
        t.SetNet(net(n))
        board.Add(t)
        if neck:
            necked.append(t)

    ntrack = 0
    for p in L["paths"]:
        n = net_of(p["net"])
        layer = pcbnew.B_Cu if p["layer"] == 0 else pcbnew.F_Cu
        w = WIDTH[p["cls"]]
        cells = p["cells"]
        thin = p["thin"]
        # corner points, keeping width changes (wide traces neck down near pads)
        pts = []
        for i, (y, x) in enumerate(cells):
            wi = min(w, 0.8) if thin[i] else w
            if i in (0, len(cells) - 1):
                pts.append((x, y, wi))
                continue
            (y0, x0), (y1, x1) = cells[i - 1], cells[i + 1]
            wprev = min(w, 0.8) if thin[i - 1] else w
            if (y - y0, x - x0) != (y1 - y, x1 - x) or wi != wprev:
                pts.append((x, y, wi))
        for (x0, y0, w0), (x1, y1, w1) in zip(pts, pts[1:]):
            ww = min(w0, w1)
            add_track(n, layer, cell_xy(x0, y0), cell_xy(x1, y1), ww, neck=(ww < w))
            ntrack += 1
        # run the ends into the pad centres
        for (x, y, wi) in (pts[0], pts[-1]):
            a = cell_xy(x, y)
            s = snap(n, *a)
            if s and math.hypot(s[0] - a[0], s[1] - a[1]) > 0.01:
                add_track(n, layer, a, s, min(wi, 0.8), neck=(min(wi, 0.8) < w or wi > 0.4))
    for v in L["vias"]:
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(pt(*cell_xy(v["x"], v["y"])))
        via.SetDrill(mm(0.3))
        via.SetWidth(pcbnew.F_Cu, mm(0.6)) if hasattr(via, "SetWidth") else None
        via.SetNet(net(net_of(v["net"])))
        via.SetLocked(True)          # routed via: stitch_gnd.py leaves locked vias alone
        board.Add(via)

    # ---- neck-downs: widest of 0.8 / 0.6 / 0.4 mm that keeps 0.2 mm from other nets ----
    CLR = mm(0.2)
    others = []
    for fp in board.GetFootprints():
        for p in fp.Pads():
            others.append(p)
    for t in board.GetTracks():
        others.append(t)
    for t in necked:
        layer = t.GetLayer()
        for w in (0.8, 0.6, 0.4):
            t.SetWidth(mm(w))
            shape = t.GetEffectiveShape(layer)
            bad = False
            for o in others:
                if o is t or o.GetNetCode() == t.GetNetCode():
                    continue
                if not o.IsOnLayer(layer):
                    continue
                if shape.Collide(o.GetEffectiveShape(layer), CLR):
                    bad = True
                    break
            if not bad:
                break

    # ---- outline, keep-out, GND pour ---------------------------------------------------
    W, H = L["W"] * CELL, L["H"] * CELL
    edge = pcbnew.PCB_SHAPE(board)
    edge.SetShape(pcbnew.SHAPE_T_RECT)
    edge.SetStart(pt(OX, OY))
    edge.SetEnd(pt(OX + W, OY + H))
    edge.SetLayer(pcbnew.Edge_Cuts)
    edge.SetWidth(mm(0.1))
    board.Add(edge)

    def rect_zone(x0, y0, x1, y1):
        z = pcbnew.ZONE(board)
        ol = z.Outline()
        ol.NewOutline()
        for (x, y) in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            ol.Append(mm(x), mm(y))
        return z

    ax0, ay0, ax1, ay1 = L["antenna"]
    # the router blocked cell centres ax0..ax1-1 / ay0..ay1-1: keep the rule area inside them
    (kx0, ky0), (kx1, ky1) = cell_xy(ax0, ay0), cell_xy(ax1 - 1, ay1 - 1)
    keep = rect_zone(kx0, ky0, kx1, ky1)
    keep.SetIsRuleArea(True)
    ls = pcbnew.LSET()
    ls.AddLayer(pcbnew.F_Cu)
    ls.AddLayer(pcbnew.B_Cu)
    keep.SetLayerSet(ls)
    keep.SetDoNotAllowTracks(True)
    keep.SetDoNotAllowVias(True)
    for fn in ("SetDoNotAllowZoneFills", "SetDoNotAllowCopperPour"):
        if hasattr(keep, fn):
            getattr(keep, fn)(True)
    keep.SetDoNotAllowPads(False)
    keep.SetDoNotAllowFootprints(False)
    keep.SetZoneName("ESP32 antenna")
    board.Add(keep)

    gnd = rect_zone(OX + 0.3, OY + 0.3, OX + W - 0.3, OY + H - 0.3)
    gnd.SetLayer(pcbnew.B_Cu)
    gnd.SetNet(net("GND"))
    gnd.SetLocalClearance(mm(0.3))
    gnd.SetMinThickness(mm(0.25))
    gnd.SetThermalReliefGap(mm(0.4))
    gnd.SetThermalReliefSpokeWidth(mm(0.5))
    gnd.SetZoneName("GND pour")
    board.Add(gnd)

    # ---- silkscreen notes -------------------------------------------------------------
    def silk(text, x, y, size=1.0, angle=0):
        t = pcbnew.PCB_TEXT(board)
        t.SetText(text)
        t.SetLayer(pcbnew.F_SilkS)
        t.SetPosition(pt(x, y))
        t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
        t.SetTextThickness(mm(size * 0.15))
        t.SetTextAngleDegrees(angle)
        board.Add(t)

    silk("ELEC 491 car  rev 0.1", OX + 63, OY + 2.6, 1.0)
    # pin names next to every connector pin
    for ref0, c in L["comps"].items():
        if c["kind"] != "conn":
            continue
        for p in c["pads"]:
            x, y = cell_xy(p["x"], p["y"])
            side = c["side"]
            if side in ("out", "inner"):
                silk(p["pin"], x - 3.2, y, 1.0)
            elif side == "left":
                silk(p["pin"], x + 3.2, y, 1.0)
            elif side == "top":
                silk(p["pin"], x, y + 3.0 + (1.0 if p["r"] == 2 else 0), 0.9, 90)
            else:
                silk(p["pin"], x, y - 3.0, 0.9, 90)

    out = os.path.join(PRJ, NAME + ".kicad_pcb")
    pcbnew.SaveBoard(out, board)
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())
    pcbnew.SaveBoard(out, board)
    json.dump(sym_uuid, open(os.path.join(HERE, "symbol_uuids.json"), "w"), indent=1)
    print(f"saved {out}: {len(board.GetFootprints())} footprints, {ntrack} track runs, {len(L['vias'])} vias")


if __name__ == "__main__":
    main()

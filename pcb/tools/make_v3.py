"""Make version 3 of the board in pcb/v3/ from version 2 (which is only read).

Each motor driver gets its own STEP and DIR line; EN stays shared, so one pin turns both motors off.
  motor 1 (U2): STEP1 GPIO25, DIR1 GPIO26   (same pins as v2)
  motor 2 (U3): STEP2 GPIO19, DIR2 GPIO18   (new)
Placement and every other track stay as in v2.
Run with KiCad's Python, then stitch_gnd.py and make_fab.py with v3's board (see README).
Running it again replaces the KiCad files in pcb/v3/, including any manual edits there.
"""
import json
import os
import re
import shutil
import uuid

import pcbnew

PRJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V2, V3 = os.path.join(PRJ, "v2"), os.path.join(PRJ, "v3")
OLD, NEW = "elec491_board_v2", "elec491_board_v3"
VIA_D, VIA_DRILL, TRACK_W = 0.8, 0.3, 0.3

# (reference, pad) -> net, for every pad whose net changes
PADS = {
    ("U1", "8"): "STEP1", ("U2", "7"): "STEP1",
    ("U1", "9"): "DIR1", ("U2", "8"): "DIR1",
    ("U1", "21"): "STEP2", ("U3", "7"): "STEP2",
    ("U1", "22"): "DIR2", ("U3", "8"): "DIR2",
}
# new tracks: net, layer, points (mm). STEP2 and DIR2 stay on the top layer; STEP1 passes under them.
ROUTES = [
    ("STEP1", "F", [(115.24, 127.47), (115.24, 126.2), (148.0, 126.2)]),
    ("STEP1", "B", [(148.0, 126.2), (148.0, 78.58), (155.6, 78.58)]),
    ("STEP1", "F", [(155.6, 78.58), (157.78, 78.58), (158.42, 77.94)]),
    ("STEP2", "F", [(140.64, 122.39), (149.6, 122.39), (150.5, 121.49), (150.5, 105.51), (151.4, 104.61),
                    (158.42, 104.61)]),
    ("DIR2", "F", [(140.64, 124.93), (151.5, 124.93), (152.4, 124.03), (152.4, 108.05), (153.3, 107.15),
                   (158.42, 107.15)]),
]
VIAS = [("STEP1", 148.0, 126.2), ("STEP1", 155.6, 78.58)]


def pt(x, y):
    return pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))


def once(text, old, new):
    assert text.count(old) == 1, f"{text.count(old)} matches for {old!r}"
    return text.replace(old, new)


def label(net, x, y, seed):
    u = uuid.uuid5(uuid.NAMESPACE_URL, "elec491/v3/" + seed)
    return (f'(global_label "{net}" (shape passive) (at {x} {y} 0) (fields_autoplaced yes) '
            f'(effects (font (size 1.27 1.27)) (justify left)) (uuid "{u}") '
            f'(property "Intersheetrefs" "${{INTERSHEET_REFS}}" (at {x} {y} 0) '
            f'(effects (font (size 1.27 1.27)) (hide yes))))')


def schematic():
    s = open(os.path.join(V2, OLD + ".kicad_sch"), encoding="utf-8").read()
    s = s.replace(f'(project "{OLD}"', f'(project "{NEW}"')
    # labels, found by the pin they sit on
    for old, new, at in (("STEP", "STEP1", "58.42 93.98 180"), ("DIR", "DIR1", "58.42 96.52 180"),
                         ("STEP", "STEP1", "166.37 72.39 180"), ("DIR", "DIR1", "166.37 74.93 180"),
                         ("STEP", "STEP2", "166.37 140.97 180"), ("DIR", "DIR2", "166.37 143.51 180")):
        s = once(s, f'(global_label "{old}" (shape passive) (at {at})', f'(global_label "{new}" (shape passive) (at {at})')
    # GPIO19 and GPIO18 were marked unused
    for net, x, y in (("STEP2", "93.98", "88.9"), ("DIR2", "93.98", "91.44")):
        s, n = re.subn(rf'\(no_connect \(at {re.escape(x)} {re.escape(y)}\) \(uuid "[^"]*"\)\)',
                       lambda m: label(net, x, y, net), s)
        assert n == 1, (net, n)
    s = once(s, "servo GPIO13, STEP 25, DIR 26, EN 27 (both drivers).",
             "servo GPIO13, EN 27 (both drivers), motor 1 STEP 25 / DIR 26. New in v3: motor 2 STEP 19 / DIR 18.")
    s = once(s, '(rev "0.1")', '(rev "0.3")')
    open(os.path.join(V3, NEW + ".kicad_sch"), "w", encoding="utf-8").write(s)


def pcb():
    path = os.path.join(V3, NEW + ".kicad_pcb")
    shutil.copy(os.path.join(V2, OLD + ".kicad_pcb"), path)
    board = pcbnew.LoadBoard(path)
    # before any Remove(): KiCad's Python loses the drawings list after it
    for d in board.GetDrawings():
        if isinstance(d, pcbnew.PCB_TEXT) and "rev 0.2b" in d.GetText():
            d.SetText(d.GetText().replace("rev 0.2b", "rev 0.3"))
    nets = {}
    for name in ("STEP1", "DIR1", "STEP2", "DIR2"):
        nets[name] = pcbnew.NETINFO_ITEM(board, name)
        board.Add(nets[name])
    for (ref, num), name in PADS.items():
        board.FindFootprintByReference(ref).FindPadByNumber(num).SetNet(nets[name])
    for t in list(board.GetTracks()):
        if t.GetNetname() == "STEP":
            board.Remove(t)                     # routed again below
        elif t.GetNetname() == "DIR":
            # keep the line to U2, drop the short branch into U3's DIR pad (x < 159.6 near y 107)
            ends = [(pcbnew.ToMM(p.x), pcbnew.ToMM(p.y)) for p in (t.GetStart(), t.GetEnd())]
            if any(x < 159.6 and 106 < y < 109 for x, y in ends):
                board.Remove(t)
            else:
                t.SetNet(nets["DIR1"])
    for name, side, pts in ROUTES:
        for a, b in zip(pts, pts[1:]):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(pt(*a))
            t.SetEnd(pt(*b))
            t.SetWidth(pcbnew.FromMM(TRACK_W))
            t.SetLayer(pcbnew.F_Cu if side == "F" else pcbnew.B_Cu)
            t.SetNet(nets[name])
            board.Add(t)
    for name, x, y in VIAS:
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(pt(x, y))
        v.SetWidth(pcbnew.FromMM(VIA_D))
        v.SetDrill(pcbnew.FromMM(VIA_DRILL))
        v.SetNet(nets[name])
        board.Add(v)
    pcbnew.SaveBoard(path, board)


def main():
    os.makedirs(V3, exist_ok=True)
    for f in ("fp-lib-table", "sym-lib-table", "elec491.kicad_sym"):
        shutil.copy(os.path.join(V2, f), V3)
    shutil.copytree(os.path.join(V2, "elec491.pretty"), os.path.join(V3, "elec491.pretty"), dirs_exist_ok=True)
    shutil.copy(os.path.join(V2, OLD + ".kicad_dru"), os.path.join(V3, NEW + ".kicad_dru"))
    pro = json.load(open(os.path.join(V2, OLD + ".kicad_pro"), encoding="utf-8"))
    pro["meta"]["filename"] = NEW + ".kicad_pro"
    json.dump(pro, open(os.path.join(V3, NEW + ".kicad_pro"), "w", encoding="utf-8"), indent=2)
    schematic()
    pcb()
    print("v3 written")


if __name__ == "__main__":
    main()

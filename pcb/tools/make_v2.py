"""Make version 2 of the board in pcb/v2/ from version 1 (which is only read).

Same circuit and placement. Every via pad grows from 0.6 to 0.8 mm (drill stays 0.3 mm)
because the board maker needs at least 0.8 mm. The maker's limits become v2's design rules.
The polarity labels of the screw terminals move out from under the terminals, and the thin first
piece of the PGND1 track (motor current) becomes as wide as the rest.
Run with KiCad's Python, then stitch_gnd.py and make_fab.py with v2's board (see README).
Running it again replaces the KiCad files in pcb/v2/, including any manual edits there.
"""
import json
import os
import shutil

import pcbnew

PRJ = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V2 = os.path.join(PRJ, "v2")
OLD, NEW = "elec491_board", "elec491_board_v2"
VIA_D = 0.8
REV = "rev 0.2b"

# polarity labels hidden by the terminal bodies in v1: (old text, old x, old y) -> (new text, x, y), mm
LABELS = {
    ("+", 107.0, 81.8): ("+5V", 112.2, 81.75),
    ("\u2212", 107.0, 86.8): ("GND", 112.2, 86.83),
    ("VS", 176.2, 58.4): ("+VS", 170.6, 56.2),
    ("GND", 181.3, 58.4): ("GND", 187.0, 54.45),
    ("VS", 190.8, 80.5): ("+VS", 186.5, 79.75),
    ("GND", 190.8, 85.6): ("GND", 193.98, 89.75),
}
# names of the same terminals, and of J12, half hidden by J11 (footprint value text): reference -> (x, y, angle)
NAMES = {"J9": (115.2, 84.3, 90), "J10": (189.3, 59.4, 0), "J11": (182.6, 89.9, 0),
         "J12": (193.98, 63.6, 0)}
# PGND1 from U2 pin 10 to the wide track: straight out of the pad, midway between its neighbours
PGND1_PATH = [(171.12, 65.24), (173.02, 65.24), (174.29, 66.51)]
PGND1_W = 2.0

RULES = """(version 1)
# Board maker's limits for plated two-sided boards
(rule "copper to copper 0.20 mm"
	(constraint clearance (min 0.2mm)))
(rule "GND pour to pads and tracks 0.25 mm"
	(condition "A.Type == 'Zone'")
	(constraint clearance (min 0.25mm)))
(rule "via pad 0.80 mm"
	(condition "A.Type == 'Via'")
	(constraint via_diameter (min 0.8mm)))
(rule "pad at least 0.50 mm wider than its hole"
	(condition "A.Type == 'Pad' && A.Pad_Type == 'Through-hole'")
	(constraint annular_width (min 0.25mm)))
"""


def pt(x, y):
    return pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y))


def move_labels(board):
    left = dict(LABELS)
    for d in board.GetDrawings():
        if not isinstance(d, pcbnew.PCB_TEXT):
            continue
        p = d.GetPosition()
        for (text, x, y), (new, nx, ny) in list(left.items()):
            if d.GetText() == text and abs(pcbnew.ToMM(p.x) - x) < 0.1 and abs(pcbnew.ToMM(p.y) - y) < 0.1:
                d.SetText(new)
                d.SetPosition(pt(nx, ny))
                d.SetTextAngleDegrees(0)
                d.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(1.0), pcbnew.FromMM(1.0)))
                del left[(text, x, y)]
                break
    assert not left, f"labels not found: {left}"
    for ref, (x, y, angle) in NAMES.items():
        v = board.FindFootprintByReference(ref).Value()
        v.SetPosition(pt(x, y))
        v.SetTextAngleDegrees(angle)
    board.FindFootprintByReference("C3").Reference().SetPosition(pt(185.0, 62.4))    # was under J10


def widen_pgnd1(board):
    thin = [t for t in board.GetTracks() if t.Type() == pcbnew.PCB_TRACE_T and t.GetNetname() == "PGND1"
            and pcbnew.ToMM(t.GetWidth()) < 0.5]
    assert len(thin) == 2, f"expected 2 thin PGND1 pieces, found {len(thin)}"
    layer, net = thin[0].GetLayer(), thin[0].GetNetCode()
    for t in thin:
        board.Remove(t)
    for a, b in zip(PGND1_PATH, PGND1_PATH[1:]):
        t = pcbnew.PCB_TRACK(board)
        t.SetStart(pt(*a))
        t.SetEnd(pt(*b))
        t.SetWidth(pcbnew.FromMM(PGND1_W))
        t.SetLayer(layer)
        t.SetNetCode(net)
        board.Add(t)


def main():
    os.makedirs(V2, exist_ok=True)
    for f in ("fp-lib-table", "sym-lib-table", "elec491.kicad_sym"):
        shutil.copy(os.path.join(PRJ, f), V2)
    shutil.copytree(os.path.join(PRJ, "elec491.pretty"), os.path.join(V2, "elec491.pretty"), dirs_exist_ok=True)

    sch = open(os.path.join(PRJ, OLD + ".kicad_sch"), encoding="utf-8").read()
    open(os.path.join(V2, NEW + ".kicad_sch"), "w", encoding="utf-8").write(
        sch.replace(f'(project "{OLD}"', f'(project "{NEW}"'))

    pro = json.load(open(os.path.join(PRJ, OLD + ".kicad_pro"), encoding="utf-8"))
    pro["meta"]["filename"] = NEW + ".kicad_pro"
    pro["board"]["design_settings"]["rules"].update(
        min_via_diameter=VIA_D, min_through_hole_diameter=0.3, min_clearance=0.2, min_track_width=0.2,
        min_via_annular_width=0.25)
    for c in pro["net_settings"]["classes"]:
        c["via_diameter"] = VIA_D
    json.dump(pro, open(os.path.join(V2, NEW + ".kicad_pro"), "w", encoding="utf-8"), indent=2)
    open(os.path.join(V2, NEW + ".kicad_dru"), "w", encoding="utf-8").write(RULES)

    path = os.path.join(V2, NEW + ".kicad_pcb")
    shutil.copy(os.path.join(PRJ, OLD + ".kicad_pcb"), path)
    board = pcbnew.LoadBoard(path)
    vias = [t for t in board.GetTracks() if t.Type() == pcbnew.PCB_VIA_T]
    for v in vias:
        v.SetWidth(pcbnew.FromMM(VIA_D))
    for d in board.GetDrawings():
        if isinstance(d, pcbnew.PCB_TEXT) and "rev 0.1" in d.GetText():
            d.SetText(d.GetText().replace("rev 0.1", REV))
    move_labels(board)
    widen_pgnd1(board)
    board.Save(path)
    print("vias set to", VIA_D, "mm:", len(vias))


if __name__ == "__main__":
    main()

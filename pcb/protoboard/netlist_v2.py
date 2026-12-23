"""Dump the v2 KiCad board's pad nets and positions to netlist_v2.json. Run with KiCad's Python."""
import json, os
import pcbnew
HERE = os.path.dirname(os.path.abspath(__file__))
b = pcbnew.LoadBoard(os.path.join(HERE, "..", "v2", "elec491_board_v2.kicad_pcb"))
out = {}
for f in b.GetFootprints():
    out[f.GetReference()] = {p.GetNumber(): [p.GetNetname(), pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y)]
                             for p in f.Pads() if p.GetNumber()}
json.dump(out, open(os.path.join(HERE, "netlist_v2.json"), "w"), indent=1)

import json, pickle, sys
from route import CLASSES
b = pickle.load(open("best_2L.pkl", "rb"))
name = lambda nid: b.nets[nid]["name"]
out = {"W": b.W, "H": b.H, "cell": 0.635, "holes": b.holes, "antenna": b.antenna, "comps": {}, "paths": [], "vias": []}
for c in b.comps:
    out["comps"][c["name"]] = {k: v for k, v in c.items() if k in ("label", "kind", "box", "sub", "side", "vertical", "p")}
    out["comps"][c["name"]]["pads"] = []
for p in b.pads:
    n = name(p["net"])
    out["comps"][p["comp"]]["pads"].append({"pin": p["pin"], "x": p["x"], "y": p["y"], "r": p["r"],
                                            "net": None if n.startswith("nc:") else n})
for nid, cells, thin in b.paths:
    out["paths"].append({"net": name(nid), "cls": b.nets[nid]["cls"], "layer": cells[0][0],
                         "cells": [[y, x] for (_, y, x) in cells], "thin": thin})
for nid, y, x in b.vias:
    out["vias"].append({"net": name(nid), "y": y, "x": x})
json.dump(out, open("../layout_2L.json", "w"), indent=1)
print(len(out["comps"]), "comps", len(out["paths"]), "paths", len(out["vias"]), "vias")

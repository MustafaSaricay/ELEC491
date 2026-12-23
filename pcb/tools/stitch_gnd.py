"""Add a top-layer GND pour and GND stitching vias to elec491_board.kicad_pcb.

The bottom GND pour is cut into islands by the bottom-layer traces; KiCad drops every
island that no GND pad reaches. This script pours GND on the top layer too, then puts
vias where both pours overlap so every island (top or bottom) ties back to a GND pad,
plus a loose grid of extra vias for a low-impedance ground.

Run with KiCad's Python, after build_pcb.py and build_sch.py. Safe to run again: it
removes the vias and top pour it added before.
"""
import math
import os
import sys

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
# optional arguments: board file, via pad diameter (mm)
PCB = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(PRJ, "elec491_board.kicad_pcb")

VIA_D, VIA_DRILL = float(sys.argv[2]) if len(sys.argv) > 2 else 0.6, 0.3
STEP = 0.635          # candidate grid (mm)
RING = VIA_D / 2 + 0.15   # via centre must sit this far inside both pours (via radius + margin)
PAD_KEEP = 1.3 + VIA_D / 2   # no via closer than this to any pad centre (mm)
VIA_KEEP = 4.0        # stitching vias at least this far apart (mm)
GRID = 12.0           # extra stitching: one via per GRID x GRID mm cell where possible
MIN_ISLAND = 3.0      # ignore pour slivers smaller than this (mm^2)

mm = pcbnew.FromMM
to_mm = pcbnew.ToMM


def main():
    board = pcbnew.LoadBoard(PCB)
    gndnet = board.FindNet("GND")

    # ---- undo a previous run ----------------------------------------------------------
    # unlocked GND vias are ours; build_pcb.py locks the routed ones
    zones_now = [board.GetArea(i) for i in range(board.GetAreaCount())]
    for z in zones_now:
        if z.GetZoneName() == "GND pour top":
            board.Remove(z)
    old = [t for t in board.GetTracks()
           if t.Type() == pcbnew.PCB_VIA_T and t.GetNetname() == "GND" and not t.IsLocked()]
    for t in old:
        board.Remove(t)

    bot = next(board.GetArea(i) for i in range(board.GetAreaCount())
               if board.GetArea(i).GetZoneName() == "GND pour")
    top = pcbnew.ZONE(board)
    top.SetLayer(pcbnew.F_Cu)
    top.Outline().Append(bot.Outline())
    top.SetNet(gndnet)
    top.SetLocalClearance(bot.GetLocalClearance())
    top.SetMinThickness(bot.GetMinThickness())
    top.SetThermalReliefGap(bot.GetThermalReliefGap())
    top.SetThermalReliefSpokeWidth(bot.GetThermalReliefSpokeWidth())
    top.SetZoneName("GND pour top")
    board.Add(top)

    # ---- fill with every island kept, so we can see them ------------------------------
    zones = (bot, top)
    for z in zones:
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_NEVER)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())

    def islands(zone, layer):
        ps = zone.GetFilledPolysList(layer)
        out = []
        for i in range(ps.OutlineCount()):
            one = pcbnew.SHAPE_POLY_SET()
            one.AddOutline(ps.Outline(i))
            for h in range(ps.HoleCount(i)):
                one.AddHole(ps.Hole(i, h))
            area = to_mm(to_mm(one.Area()))
            if area >= MIN_ISLAND:
                out.append((one, one.BBox(), area))
        return out

    isl = {"B": islands(bot, pcbnew.B_Cu), "F": islands(top, pcbnew.F_Cu)}

    def which(side, p):
        for k, (poly, bb, _) in enumerate(isl[side]):
            if bb.Contains(p) and poly.Contains(p):
                return k
        return None

    def deep_inside(side, k, p):
        poly = isl[side][k][0]
        r = mm(RING)
        return all(poly.Contains(pcbnew.VECTOR2I(p.x + int(r * math.cos(a)), p.y + int(r * math.sin(a))))
                   for a in [i * math.pi / 4 for i in range(8)])

    pads = [p for f in board.GetFootprints() for p in f.Pads()]
    pad_pts = [(to_mm(p.GetPosition().x), to_mm(p.GetPosition().y)) for p in pads]
    old_vias = [(to_mm(t.GetPosition().x), to_mm(t.GetPosition().y))
                for t in board.GetTracks() if t.Type() == pcbnew.PCB_VIA_T]

    # every grid point where a via could go, and the two islands it would join
    bb = board.GetBoardEdgesBoundingBox()
    x0, y0, x1, y1 = to_mm(bb.GetLeft()), to_mm(bb.GetTop()), to_mm(bb.GetRight()), to_mm(bb.GetBottom())
    cands = []
    y = y0 + 1.0
    while y < y1 - 1.0:
        x = x0 + 1.0
        while x < x1 - 1.0:
            if all((x - px) ** 2 + (y - py) ** 2 >= PAD_KEEP ** 2 for px, py in pad_pts + old_vias):
                p = pcbnew.VECTOR2I(mm(x), mm(y))
                b, f = which("B", p), which("F", p)
                if b is not None and f is not None and deep_inside("B", b, p) and deep_inside("F", f, p):
                    cands.append((x, y, b, f))
            x += STEP
        y += STEP

    # ---- union-find over islands: which ones already reach a GND pad -------------------
    parent = {}

    def find(n):
        parent.setdefault(n, n)
        while parent[n] != n:
            parent[n] = parent[parent[n]]
            n = parent[n]
        return n

    def union(a, b):
        parent[find(a)] = find(b)

    ROOT = ("pad", 0)
    for p in pads:
        if p.GetNetname() != "GND":
            continue
        for side, layer in (("B", pcbnew.B_Cu), ("F", pcbnew.F_Cu)):
            if p.IsOnLayer(layer):
                for k, (poly, _, _) in enumerate(isl[side]):
                    # thermal spokes reach the pad: islands touching the pad's clearance ring
                    if poly.Collide(p.GetEffectiveShape(layer), mm(1.0)):
                        union((side, k), ROOT)

    placed = []

    def far_enough(x, y, d):
        return all((x - a) ** 2 + (y - b) ** 2 >= d * d for a, b in placed)

    def place(x, y, b, f):
        placed.append((x, y))
        union(("B", b), ("F", f))

    # 1) tie every island to the root, biggest first; repeat because each tie can enable others
    changed = True
    while changed:
        changed = False
        for side in ("B", "F"):
            order = sorted(range(len(isl[side])), key=lambda k: -isl[side][k][2])
            for k in order:
                if find((side, k)) == find(ROOT):
                    continue
                other = "F" if side == "B" else "B"
                best = None
                for (x, y, b, f) in cands:
                    mine, theirs = (b, f) if side == "B" else (f, b)
                    if mine == k and find((other, theirs)) == find(ROOT) and far_enough(x, y, VIA_D + 0.6):
                        best = (x, y, b, f)
                        break
                if best:
                    place(*best)
                    changed = True

    # 2) loose stitching grid: one via per GRID cell, the candidate nearest the cell centre
    gx = x0
    while gx < x1:
        gy = y0
        while gy < y1:
            cx, cy = gx + GRID / 2, gy + GRID / 2
            inside = [c for c in cands if gx <= c[0] < gx + GRID and gy <= c[1] < gy + GRID
                      and far_enough(c[0], c[1], VIA_KEEP)]
            if inside:
                place(*min(inside, key=lambda c: (c[0] - cx) ** 2 + (c[1] - cy) ** 2))
            gy += GRID
        gx += GRID

    for (x, y) in placed:
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))
        v.SetWidth(mm(VIA_D))
        v.SetDrill(mm(VIA_DRILL))
        v.SetNet(gndnet)
        board.Add(v)

    loose = [(s, k, round(isl[s][k][2], 1)) for s in ("B", "F") for k in range(len(isl[s]))
             if find((s, k)) != find(ROOT)]

    # ---- final fill: drop whatever is still unreachable --------------------------------
    for z in zones:
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(PCB, board)
    print(f"{len(placed)} stitching vias; islands B={len(isl['B'])} F={len(isl['F'])}; "
          f"still unreachable (removed): {loose}")


if __name__ == "__main__":
    main()

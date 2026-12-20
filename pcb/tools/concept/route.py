"""Concept PCB router + SVG renderer for the ELEC 491 ESP32 board.

Grid router (A*) on a 0.635 mm grid (a quarter of the 2.54 mm pitch), Manhattan
traces, clearances per trace class. Mode "1L": bottom copper only; a net that
cannot get through is allowed to hop over other traces with a straight wire
link on the component side (a jumper, drawn as W1, W2, ...). Mode "2L": top and
bottom copper with vias.
"""
from __future__ import annotations

import heapq
import itertools
import random
import sys

import numpy as np

CELL = 0.635  # mm

# trace classes: copper radius (cells), halo (cells of extra clearance), drawn width mm
CLASSES = {
    "sig": (0, 0, 0.3),
    "pwr": (0, 1, 0.8),
    "thin": (0, 0, 0.4),
    "coil": (0, 2, 1.2),
    "big": (1, 2, 2.0),
}

DIRS = [(1, 0), (-1, 0), (0, 1), (0, -1)]


def dilate(m: np.ndarray, r: int) -> np.ndarray:
    if r <= 0:
        return m.copy()
    out = m.copy()
    H, W = m.shape
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx == 0 and dy == 0:
                continue
            ys0, ys1 = max(0, dy), H + min(0, dy)
            xs0, xs1 = max(0, dx), W + min(0, dx)
            out[ys0:ys1, xs0:xs1] |= m[ys0 - dy:ys1 - dy, xs0 - dx:xs1 - dx]
    return out


class Board:
    def __init__(self, W, H, mode):
        self.W, self.H, self.mode = W, H, mode
        self.copper = np.full((2, H, W), -1, np.int32)
        self.halo = np.zeros((2, H, W), np.int8)
        self.keep = np.zeros((2, H, W), bool)
        self.body = np.zeros((H, W), bool)
        e = np.zeros((H, W), bool)
        e[:1, :] = e[-1:, :] = True
        e[:, :1] = e[:, -1:] = True
        self.keep[0] |= e
        self.keep[1] |= e
        self.nets: list[dict] = []   # {name, cls, pins:[[pad,...],...], routed}
        self.net_id: dict[str, int] = {}
        self.pads: list[dict] = []
        self.comps: list[dict] = []
        self.paths: list[tuple[int, list]] = []   # (net, [(L,y,x),...])
        self.vias: list[tuple[int, int, int]] = []  # (net, y, x)
        self.jumpers: list[tuple[int, list]] = []
        self.holes: list[tuple[int, int]] = []
        self.aliases: dict[int, set] = {}

    def alias(self, a, b):
        ia, ib = self.net(a), self.net(b)
        self.aliases.setdefault(ia, {ia}).add(ib)
        self.aliases.setdefault(ib, {ib}).add(ia)

    def same(self, nid):
        return list(self.aliases.get(nid, {nid}))

    # ---- netlist ---------------------------------------------------------------
    def net(self, name, cls="sig"):
        if name not in self.net_id:
            self.net_id[name] = len(self.nets)
            self.nets.append({"name": name, "cls": cls, "pins": []})
        return self.net_id[name]

    def pad(self, comp, pin, x, y, net, r=1, square=False, halo=0):
        """halo=1 keeps other nets one extra cell away (pads larger than a 1.7 mm header pad)."""
        nid = self.net(net) if net else self.net(f"nc:{comp}.{pin}:{len(self.pads)}", "sig")
        p = {"comp": comp, "pin": pin, "x": x, "y": y, "net": nid, "r": r, "sq": square}
        self.pads.append(p)
        for L in range(2):
            ys, xs = slice(y - r, y + r + 1), slice(x - r, x + r + 1)
            assert (self.copper[L, ys, xs] == -1).all(), f"pad overlap {comp}.{pin}"
            self.copper[L, ys, xs] = nid
            self.halo[L, ys, xs] = halo
        return p

    def connect(self, net, *pins):
        """Each argument is a pad or a list of pads that are already joined inside a module."""
        n = self.nets[self.net_id[net]]
        for p in pins:
            n["pins"].append(p if isinstance(p, list) else [p])

    def hole(self, x, y, r=6):
        self.holes.append((x, y))
        yy, xx = np.ogrid[: self.H, : self.W]
        m = (yy - y) ** 2 + (xx - x) ** 2 <= r * r
        self.keep[0] |= m
        self.keep[1] |= m

    def keepout(self, x0, y0, x1, y1):
        self.keep[:, y0:y1, x0:x1] = True

    # ---- masks -------------------------------------------------------------------
    def mask(self, nid, L, r):
        """Cells where net nid may put copper of radius r on layer L."""
        cls = self.nets[nid]["cls"]
        _, h, _ = CLASSES[cls]
        cu = self.copper[L]
        other = (cu != -1) & ~np.isin(cu, self.same(nid))
        blocked = self.keep[L].copy()
        for k in (0, 1, 2):
            m = other & (self.halo[L] == k)
            if m.any():
                blocked |= dilate(m, r + max(h, k))
        free = ~blocked
        if r == 0 and h == 0:
            return free
        # Near its own pads a wide trace necks down to signal rules (pads are 2.54 mm apart).
        relaxed = self.mask_rule(nid, L, 0, 0)
        return free | (relaxed & self.escape(nid))

    def escape(self, nid):
        m = np.zeros((self.H, self.W), bool)
        for p in self.pads:
            if p["net"] in self.same(nid):
                m[p["y"], p["x"]] = True
        return dilate(m, 4)

    def mask_rule(self, nid, L, r, h):
        cu = self.copper[L]
        other = (cu != -1) & ~np.isin(cu, self.same(nid))
        blocked = self.keep[L].copy()
        for k in (0, 1, 2):
            m = other & (self.halo[L] == k)
            if m.any():
                blocked |= dilate(m, r + max(h, k))
        return ~blocked

    def jumper_mask(self):
        cu = self.copper[1]
        pads = np.zeros_like(self.body)
        for p in self.pads:
            pads[p["y"] - 1: p["y"] + 2, p["x"] - 1: p["x"] + 2] = True
        return ~(self.body | pads | dilate(cu != -1, 1) | self.keep[1])

    # ---- routing -----------------------------------------------------------------
    def route_net(self, nid, jumper_ok=True):
        n = self.nets[nid]
        if len(n["pins"]) < 2:
            return True
        r, _, _ = CLASSES[n["cls"]]
        two = self.mode == "2L"
        pins = [list(p) for p in n["pins"]]
        tree = set()
        for p in pins[0]:
            for L in (0, 1) if two else (0,):
                tree.add((L, p["y"], p["x"]))
        todo = pins[1:]
        ok_all = True
        while todo:
            # nearest pin to the tree
            def d(pin):
                return min(abs(p["x"] - x) + abs(p["y"] - y) for p in pin for (_, y, x) in tree)
            todo.sort(key=d)
            pin = todo.pop(0)
            m0 = self.mask(nid, 0, r)
            m1 = self.mask(nid, 1, r) if two else (self.jumper_mask() if jumper_ok else None)
            via0 = self.mask(nid, 0, 1) if not two else (self.mask_rule(nid, 0, 1, 0) & self.mask_rule(nid, 1, 1, 0))
            path = self.astar(nid, tree, pin, m0, m1, via0)
            if path is None:
                ok_all = False
                self.failed = getattr(self, "failed", []) + [(n["name"], pin[0]["comp"], pin[0]["pin"])]
                continue
            self.commit(nid, path, r)
            for c in path:
                tree.add(c)
            for p in pin:
                for L in (0, 1) if two else (0,):
                    tree.add((L, p["y"], p["x"]))
        return ok_all

    def astar(self, nid, tree, pin, m0, m1, via0):
        two = self.mode == "2L"
        H, W = self.H, self.W
        tgt = set()
        for p in pin:
            rr = p["r"]
            for y in range(p["y"] - rr, p["y"] + rr + 1):
                for x in range(p["x"] - rr, p["x"] + rr + 1):
                    tgt.add((y, x))
        tx = [p["x"] for p in pin]
        ty = [p["y"] for p in pin]

        def hfun(y, x):
            return min(abs(x - a) + abs(y - b) for a, b in zip(tx, ty)) - 1

        STEP0, BEND = 1.0, 0.6
        if two:
            STEP1, VIA = 1.0, 6.0
        else:
            STEP1, VIA = 3.0, 60.0
        heap = []
        best = {}
        cnt = itertools.count()
        for (L, y, x) in tree:
            if not two and L != 0:
                continue
            s = (L, y, x, 4)
            best[s] = 0.0
            heapq.heappush(heap, (hfun(y, x), next(cnt), 0.0, s, None))
        parent = {}
        own = np.isin(self.copper, self.same(nid))
        while heap:
            f, _, g, s, par = heapq.heappop(heap)
            if s in parent:
                continue
            parent[s] = par
            L, y, x, d = s
            if (y, x) in tgt and (L == 0 or two):
                # reconstruct
                out = []
                cur = s
                while cur is not None:
                    out.append((cur[0], cur[1], cur[2]))
                    cur = parent[cur]
                return out[::-1]
            # moves in plane
            for k, (dx, dy) in enumerate(DIRS):
                ny, nx = y + dy, x + dx
                if not (0 <= ny < H and 0 <= nx < W):
                    continue
                if L == 1 and not two:
                    if d != 4 and k != d:
                        continue  # jumpers are straight
                    if not m1[ny, nx]:
                        continue
                    cost = STEP1
                else:
                    mm = m0 if L == 0 else m1
                    if not (mm[ny, nx] or own[L, ny, nx]):
                        continue
                    cost = (STEP0 if L == 0 else STEP1) + (BEND if (d != 4 and k != d) else 0)
                ns = (L, ny, nx, k)
                ng = g + cost
                if ng < best.get(ns, 1e18):
                    best[ns] = ng
                    heapq.heappush(heap, (ng + hfun(ny, nx), next(cnt), ng, ns, s))
            # layer change
            if two:
                if via0[y, x] or (own[0, y, x] and own[1, y, x]):
                    ns = (1 - L, y, x, 4)
                    ng = g + VIA
                    if ng < best.get(ns, 1e18):
                        best[ns] = ng
                        heapq.heappush(heap, (ng + hfun(y, x), next(cnt), ng, ns, s))
            elif m1 is not None:
                if L == 0 and via0[y, x] and m1[y, x]:
                    ns = (1, y, x, 4)
                    ng = g + VIA
                    if ng < best.get(ns, 1e18):
                        best[ns] = ng
                        heapq.heappush(heap, (ng + hfun(y, x), next(cnt), ng, ns, s))
                elif L == 1 and d != 4 and via0[y, x]:
                    ns = (0, y, x, 4)
                    ng = g + VIA
                    if ng < best.get(ns, 1e18):
                        best[ns] = ng
                        heapq.heappush(heap, (ng + hfun(y, x), next(cnt), ng, ns, s))
        return None

    def commit(self, nid, path, r):
        _, h, _ = CLASSES[self.nets[nid]["cls"]]
        two = self.mode == "2L"
        seg = []
        segs = []
        for i, c in enumerate(path):
            if seg and c[0] != seg[-1][0]:
                segs.append(seg)
                # a layer change happens at (y, x)
                if two:
                    self.vias.append((nid, c[1], c[2]))
                    for L in (0, 1):
                        if self.copper[L, c[1], c[2]] in (-1, nid):
                            self.copper[L, c[1], c[2]] = nid
                else:
                    self.vias.append((nid, c[1], c[2]))
                    ys, xs = slice(c[1] - 1, c[1] + 2), slice(c[2] - 1, c[2] + 2)
                    self.copper[0, ys, xs] = nid
                    self.halo[0, ys, xs] = 0
                seg = [c]
                continue
            seg.append(c)
        if seg:
            segs.append(seg)
        esc = self.escape(nid)
        for s in segs:
            L = s[0][0]
            if L == 1 and not two:
                self.jumpers.append((nid, s))
                for (_, y, x) in s:
                    self.copper[1, y, x] = nid
                continue
            self.paths.append((nid, s, [bool(esc[y, x]) for (_, y, x) in s]))
            for (_, y, x) in s:
                rr, hh = (0, 0) if esc[y, x] else (r, h)
                ys, xs = slice(y - rr, y + rr + 1), slice(x - rr, x + rr + 1)
                cur = self.copper[L, ys, xs]
                free = (cur == -1) | (cur == nid)
                cur[free] = nid
                self.halo[L, ys, xs][free] = hh
        if two:   # a 0.6 mm via ring is wider than a trace: keep other nets one cell further away
            for (vn, y, x) in self.vias:
                if vn == nid:
                    for L in (0, 1):
                        self.halo[L, y, x] = max(self.halo[L, y, x], 1)


# ---------------------------------------------------------------------------------
# Components
ESP_L = ["EN", "VP", "VN", "D34", "D35", "D32", "D33", "D25", "D26", "D27", "D14", "D12", "D13", "GND", "VIN"]
ESP_R = ["D23", "D22", "TX0", "RX0", "D21", "D19", "D18", "D5", "TX2", "RX2", "D4", "D2", "D15", "GND", "3V3"]
TMC_SIG = ["EN", "MS1", "MS2", "RX", "TX", "CLK", "STEP", "DIR"]
TMC_PWR = ["VS", "GND", "A2", "A1", "B1", "B2", "VIO", "GND"]
LS_LV = ["LV1", "LV2", "LV", "GND", "LV3", "LV4"]
LS_HV = ["HV1", "HV2", "HV", "GND", "HV3", "HV4"]


def add_comp(b, name, label, x0, y0, x1, y1, kind="module", sub=""):
    b.comps.append({"name": name, "label": label, "box": (x0, y0, x1, y1), "kind": kind, "sub": sub})
    if kind == "module":
        b.body[y0:y1, x0:x1] = True


def esp32(b, xl, y0, netmap):
    """DOIT DevKit V1 30-pin, antenna up, USB down. xl = left column x."""
    pads = {}
    for i, nm in enumerate(ESP_L):
        pads["L" + nm] = b.pad("U1", nm, xl, y0 + 4 * i, netmap.get(nm + "L", netmap.get(nm)), square=(i == 0))
    for i, nm in enumerate(ESP_R):
        pads["R" + nm] = b.pad("U1", nm, xl + 40, y0 + 4 * i, netmap.get(nm + "R", netmap.get(nm)))
    add_comp(b, "U1", "ESP32 DevKit V1", xl - 3, y0 - 19, xl + 44, y0 + 60, sub="(socket)")
    return pads


def tmc(b, name, xs, y0, rot, netmap):
    """rot 0: signal column at xs (left), power column at xs+20.
    rot 180: signal column at xs (right side, facing left neighbour... ) power column at xs-20, pin order reversed."""
    pads = {}
    if rot == 0:
        for i, nm in enumerate(TMC_SIG):
            pads["S" + nm] = b.pad(name, nm, xs, y0 + 4 * i, netmap.get(nm), square=(i == 0))
        for i, nm in enumerate(TMC_PWR):
            key = nm + ("2" if (nm == "GND" and i == 1) else "")
            pads["P" + key] = b.pad(name, nm, xs + 20, y0 + 4 * i, netmap.get(key))
        add_comp(b, name, "TMC2209", xs - 2, y0 - 3, xs + 22, y0 + 31, sub=name)
    else:
        for i, nm in enumerate(TMC_SIG):
            pads["S" + nm] = b.pad(name, nm, xs, y0 + 4 * (7 - i), netmap.get(nm), square=(i == 0))
        for i, nm in enumerate(TMC_PWR):
            key = nm + ("2" if (nm == "GND" and i == 1) else "")
            pads["P" + key] = b.pad(name, nm, xs - 20, y0 + 4 * (7 - i), netmap.get(key))
        add_comp(b, name, "TMC2209", xs - 22, y0 - 3, xs + 2, y0 + 31, sub=name)
    return pads


def shifter(b, xl, y0, netmap):
    pads = {}
    for i, nm in enumerate(LS_LV):
        pads["L" + nm] = b.pad("U4", nm, xl, y0 + 4 * i, netmap.get(nm), square=(i == 0))
    for i, nm in enumerate(LS_HV):
        key = nm + ("H" if nm == "GND" else "")
        pads["H" + nm] = b.pad("U4", nm, xl + 20, y0 + 4 * i, netmap.get(key))
    add_comp(b, "U4", "level shifter", xl - 2, y0 - 3, xl + 22, y0 + 23, sub="BSS138 4-ch")
    return pads


def conn(b, name, label, x, y, pins, vertical, pitch=4, r=1, side="out"):
    """pins: list of (pin label, net). Returns dict label->pad."""
    pads = {}
    for i, (pl, net) in enumerate(pins):
        px, py = (x, y + pitch * i) if vertical else (x + pitch * i, y)
        pads[pl] = b.pad(name, pl, px, py, net, r=r, square=(i == 0))
    n = len(pins) - 1
    if vertical:
        box = (x - r - 2, y - r - 2, x + r + 3, y + pitch * n + r + 3)
    else:
        box = (x - r - 2, y - r - 2, x + pitch * n + r + 3, y + r + 3)
    b.comps.append({"name": name, "label": label, "box": box, "kind": "conn", "vertical": vertical, "side": side,
                    "pins": [pl for pl, _ in pins]})
    return pads


def two_pin(b, name, label, x1, y1, x2, y2, n1, n2, kind="part", r=1, halo=0):
    p1 = b.pad(name, "1", x1, y1, n1, r=r, square=True, halo=halo)
    p2 = b.pad(name, "2", x2, y2, n2, r=r, halo=halo)
    b.comps.append({"name": name, "label": label, "p": (x1, y1, x2, y2), "kind": kind})
    return p1, p2

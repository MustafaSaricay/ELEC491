"""Hole-by-hole layout of the backup board on a 42 x 30 hole perfboard (separate pads).

Writes ../../protoboard_yerlesim.svg: component side, solder side (mirrored) and the wire list.
Same circuit and pins as the v2 PCB, without J15. Checks itself against netlist_v2.json.
Every wire is insulated and runs from one pin to another; wires never join in mid-air.
"""
import heapq, json, os, random, sys
from html import escape
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "..", "protoboard_yerlesim.svg")
NC, NR = 42, 30
# names as printed on the board: short side A-Z then 1-4, long side A-Z then A-P again (written A'-P' here)
rowname = lambda r: chr(64 + r) if r <= 26 else str(r - 26)
colname = lambda c: chr(64 + c) if c <= 26 else chr(64 + c - 26) + "\u2032"
hole = lambda p: f"{rowname(p[1])}-{colname(p[0])}"

# Seen from the component side, hole A-A is the BOTTOM-LEFT corner: rows count upwards.
# The ESP32 socket is already soldered: 3V3 in 1-V, VIN in 1-F\u2032, USB towards row 4.
# ---- pins: ref -> {pad number: (column, row, label)} -------------------------------------
P = {}
L = "EN VP VN D34 D35 D32 D33 D25 D26 D27 D14 D12 D13 GND VIN".split()
R = "D23 D22 TX0 RX0 D21 D19 D18 D5 D17 D16 D4 D2 D15 GND 3V3".split()
P["U1"] = {**{str(i + 1): (32, 13 + i, n) for i, n in enumerate(L)},
           **{str(i + 16): (22, 13 + i, n) for i, n in enumerate(R)}}
SIG = "EN MS1 MS2 RX TX CLK STEP DIR".split()
PWR = "VS GND A2 A1 B1 B2 VIO GND".split()
for u, r0, j, t, c in (("U2", 4, "J12", "J10", "C3"), ("U3", 16, "J13", "J11", "C4")):
    P[u] = {**{str(i + 1): (15, r0 + i, n) for i, n in enumerate(SIG)},
            **{str(i + 9): (10, r0 + i, n) for i, n in enumerate(PWR)}}
    P[j] = {str(i + 1): (2, r0 + 2 + i, n) for i, n in enumerate(("A2", "A1", "B1", "B2"))}
    P[t] = {"2": (3, r0, "GND"), "1": (3, r0 - 2, "VS")}
    P[c] = {"2": (7, r0, "−"), "1": (7, r0 - 1, "+")}
P["R1"] = {"1": (18, 12, ""), "2": (18, 15, "")}
P["J9"] = {"1": (4, 28, "−"), "2": (6, 28, "+")}
P["C1"] = {"2": (9, 27, "−"), "1": (11, 27, "+")}
P["J8"] = {"3": (14, 29, "−"), "2": (15, 29, "+"), "1": (16, 29, "S")}
for j, c0 in (("J6", 18), ("J5", 26), ("J7", 34)):
    P[j] = {str(i + 1): (c0 + i, 2, n) for i, n in enumerate(("SCL", "SDA", "3V3", "GND"))}
PING = {"J3": (7, "R6", "R7"), "J2": (13, "R4", "R5"), "J1": (19, "R2", "R3"), "J4": (25, "R8", "R9")}
for j, (r, a, b) in PING.items():
    P[j] = {"1": (41, r, "SIG"), "2": (41, r + 1, "5V"), "3": (41, r + 2, "GND")}
    P[a] = {"1": (38, r, ""), "2": (35, r, "")}          # 1k:  SIG -> GPIO
    P[b] = {"1": (35, r + 2, ""), "2": (38, r + 2, "")}  # 1k8: GPIO -> GND

# ---- wires: (from, to, kind, step) -------------------------------------------------------
W = []
def w(kind, step, *chain):
    for a, b in zip(chain, chain[1:]):
        W.append((a, b, kind, step))
w("5v+", 1, "J9.2", "C1.1", "J8.2"); w("gnd+", 1, "J9.1", "C1.2", "J8.3")
w("servo", 1, "U1.13", "J8.1"); w("gnd", 1, "J8.3", "U1.29", "U1.14")
for u, j, t, c in (("U2", "J12", "J10", "C3"), ("U3", "J13", "J11", "C4")):
    w("vs+", 2, t + ".1", c + ".1", u + ".9"); w("gnd+", 2, t + ".2", c + ".2", u + ".10")
    for i in range(4):
        w("coil+", 2, f"{u}.{11 + i}", f"{j}.{i + 1}")
w("en", 2, "U1.10", "U3.1"); w("en", 2, "U3.1", "R1.1", "U2.1")
w("step", 2, "U1.8", "U3.7", "U2.7"); w("dir", 2, "U1.9", "U3.8", "U2.8")
w("3v3", 2, "U1.30", "R1.2", "U3.15", "U2.15"); w("gnd", 2, "U1.29", "U3.16", "U2.16")
for j, g in (("J4", "11"), ("J1", "26"), ("J2", "25"), ("J3", "24")):
    _, a, b = PING[j]
    w("ping", 3, j + ".1", a + ".1"); w("ping", 3, a + ".2", b + ".1")
    w("ping", 3, "U1." + g, a + ".2" if j != "J4" else b + ".1"); w("gnd", 3, b + ".2", j + ".3")
w("5v", 3, "J8.2", "J4.2", "J1.2", "J2.2", "J3.2")
w("gnd", 3, "U1.14", "R9.2"); w("gnd", 3, "J4.3", "J1.3", "J2.3", "J3.3")
w("i2c", 4, "U1.17", "J5.1", "J6.1"); w("i2c", 4, "U1.20", "J5.2", "J6.2")
w("i2c", 4, "U1.7", "J7.1"); w("i2c", 4, "U1.6", "J7.2")
w("3v3", 4, "U1.30", "J5.3", "J6.3"); w("3v3", 4, "J5.3", "J7.3")
w("gnd", 4, "U1.14", "J5.4", "J6.4"); w("gnd", 4, "J5.4", "J7.4")

def xy(n):
    ref, pad = n.split("."); return P[ref][pad][:2]
def pname(n):
    ref, pad = n.split("."); l = P[ref][pad][2]; return f"{ref} {l}" if l else f"{ref}"

# ---- checks ------------------------------------------------------------------------------
def check():
    net = json.load(open(os.path.join(HERE, "netlist_v2.json"))); bad = []
    seen = {}
    for ref, pads in P.items():
        for k, (c, r, _) in pads.items():
            if (c, r) in seen: bad.append(f"same hole {hole((c, r))}: {ref}.{k} {seen[c, r]}")
            seen[c, r] = f"{ref}.{k}"
            if not (1 <= c <= NC and 1 <= r <= NR): bad.append(f"off board {ref}.{k}")
    par = {}
    def f(a):
        while par.setdefault(a, a) != a: a = par[a]
        return a
    for a, b, *_ in W: par[f(a)] = f(b)
    mine = {}
    for ref, pads in P.items():
        for k in pads: mine.setdefault(f(f"{ref}.{k}"), set()).add(f"{ref}.{k}")
    want = {}
    for ref, pads in net.items():
        if ref in P:
            for k, (n, *_) in pads.items(): want.setdefault(n, set()).add(f"{ref}.{k}")
        elif ref != "J15" and ref[0] != "H": bad.append("missing part " + ref)
    A, B = {frozenset(s) for s in mine.values()}, {frozenset(s) for s in want.values()}
    for s in A ^ B: bad.append(("only here: " if s in A else "only in KiCad: ") + ", ".join(sorted(s)))
    # sockets must match the PCB footprint by rotation only (a mirrored one would be wrong)
    for ref in ("U1", "U2", "U3"):
        k0 = "1"; a = P[ref]; b = net[ref]
        rots = [(1, 0, 0, 1), (0, -1, 1, 0), (-1, 0, 0, -1), (0, 1, -1, 0)]
        ok = any(all(abs((a[k][0] - a[k0][0]) * 2.54 - (m[0] * (b[k][1] - b[k0][1]) + m[1] * (b[k][2] - b[k0][2]))) < .05 and
                     abs((a[k0][1] - a[k][1]) * 2.54 - (m[2] * (b[k][1] - b[k0][1]) + m[3] * (b[k][2] - b[k0][2]))) < .05 for k in a) for m in rots)
        if not ok or set(a) != set(b): bad.append(ref + " socket geometry differs from the PCB")
    for skip in (3, 4):
        live = {n for a, b, _, st in W if st <= 2 for n in (a, b)}
        todo = [(a, b) for a, b, k, st in W if st > 2 and st != skip and k in ("gnd", "3v3", "5v")]
        while True:                                        # spread from the steps always built
            new = {n for e in todo if set(e) & live for n in e} - live
            if not new: break
            live |= new
        bad += [f"{a}-{b} needs step {skip}" for a, b in todo if a not in live]
    if P["U1"]["30"][:2] != (22, 27) or P["U1"]["15"][:2] != (32, 27): bad.append("U1 is not where it was soldered")
    deg = {}
    for a, b, *_ in W: deg[a] = deg.get(a, 0) + 1; deg[b] = deg.get(b, 0) + 1
    print("nets", sum(len(s) > 1 for s in A), "wires", len(W), "parts", len(P), "max wires on a pad", max(deg.values()),
          [k for k, v in deg.items() if v > 3])
    print("PROBLEMS:" if bad else "OK: same connections as the v2 KiCad board", *bad, sep="\n  ")
    return not bad

# ---- drawing routes on a half-hole grid ---------------------------------------------------
def route(tries=60):
    """Try several wire orders and keep the drawing with the fewest crossings."""
    best = None
    for seed in range(tries):
        got = route_once(random.Random(seed), 0 if seed == 0 else 1 + seed % 4 * 6)
        if got and (best is None or got[:2] < best[:2]): best = got
    if best is None: sys.exit("no complete routing found")
    print("crossings", best[0], "total half-holes", best[1])
    return best[2]

def route_once(rng, jitter):
    pins = {(2 * c, 2 * r) for p in P.values() for c, r, _ in p.values()}
    used_e, used_n, paths = set(), {}, [None] * len(W)
    order = sorted(range(len(W)), key=lambda i: (not W[i][2].endswith("+"), abs(xy(W[i][0])[0] - xy(W[i][1])[0]) + abs(xy(W[i][0])[1] - xy(W[i][1])[1]) + rng.random() * jitter))
    D = [(1, 0), (0, 1), (-1, 0), (0, -1)]
    cross = 0
    for i in order:
        s, t = [tuple(2 * v for v in xy(n)) for n in W[i][:2]]
        pq = [(0, s, -1)]; best = {(s, -1): 0}; prev = {}
        while pq:
            g, n, d = heapq.heappop(pq)
            if n == t: break
            if g > best[n, d]: continue
            for k, (dx, dy) in enumerate(D):
                if d >= 0 and (k + 2) % 4 == d: continue
                if n in used_n and n != s and k != d: continue      # no bend on another wire
                m = (n[0] + dx, n[1] + dy)
                if not (1 <= m[0] <= 2 * NC + 1 and 1 <= m[1] <= 2 * NR + 1): continue
                if (m in pins and m != t) or frozenset((n, m)) in used_e: continue
                c = g + 1 + (3 if d >= 0 and k != d else 0) + (7 if m in used_n and m != t else 0)
                if c < best.get((m, k), 1e9):
                    best[m, k] = c; prev[m, k] = (n, d); heapq.heappush(pq, (c, m, k))
        else:
            return None
        path = [n]; st = (n, d)
        while st in prev: st = prev[st]; path.append(st[0])
        path.reverse(); paths[i] = path
        for a, b in zip(path, path[1:]): used_e.add(frozenset((a, b)))
        for q in path[1:-1]: cross += q in used_n; used_n[q] = i
    return cross, sum(map(len, paths)), paths

# ---- SVG ---------------------------------------------------------------------------------
S = 26
COL = {"5v": "#e0231c", "vs": "#ff7a00", "3v3": "#e05fa8", "gnd": "#1d1d1d", "servo": "#c9a400", "coil": "#8a5a00",
       "en": "#0f9d74", "step": "#9b36c9", "dir": "#4a62e8", "ping": "#0f8a99", "i2c": "#1c9ff0"}
KIND = {"5v": "5,1 V", "vs": "VS (motor beslemesi)", "3v3": "3V3", "gnd": "GND", "servo": "servo sinyali", "coil": "motor bobini",
        "en": "EN", "step": "STEP", "dir": "DIR", "ping": "PING", "i2c": "I²C"}
TITLE = {"J12": "Motor 1", "J13": "Motor 2", "J10": "VS 1", "J11": "VS 2", "J9": "5,1 V giriş", "J8": "Servo", "J7": "AS5600 #2",
         "J5": "MPU9250", "J6": "AS5600 #1", "J3": "PING sol", "J2": "PING arka", "J1": "PING ön", "J4": "PING sağ"}
VAL = {**{r: "1k" for r in ("R2", "R4", "R6", "R8")}, **{r: "1k8" for r in ("R3", "R5", "R7", "R9")}, "R1": "10k",
       "C1": "1000µF", "C3": "100µF", "C4": "100µF"}

def svg(paths):
    o = []
    X0, YA = 70, 150; YB = YA + (NR + 1) * S + 120
    def T(x, y, s, size=12, a="start", fill="#222", bold=False, extra=""):
        o.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{a}" fill="{fill}"{" font-weight=\"bold\"" if bold else ""} {extra}>{escape(str(s))}</text>')
    def rect(x, y, w_, h, fill, st="#444", rx=4, op=1, sw=1.4):
        o.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w_:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" stroke="{st}" stroke-width="{sw}" fill-opacity="{op}"/>')
    def board(Y, mirror):
        px = (lambda c: X0 + (NC + 1 - c) * S) if mirror else (lambda c: X0 + c * S)
        py = lambda r: Y + (NR + 1 - r) * S
        rect(X0 + S * .4, Y + S * .4, NC * S + S * .2, NR * S + S * .2, "#efe0bd", "#a98b4d", 6)
        for r in range(1, NR + 1):
            for c in range(1, NC + 1):
                o.append(f'<circle cx="{px(c)}" cy="{py(r)}" r="4.6" fill="{"#d9a86a" if mirror else "#fff"}" stroke="#c39a5a" stroke-width=".9"/>')
            for x in (X0 + 2, X0 + (NC + 1) * S - 2): T(x, py(r) + 4, rowname(r), 11, "middle", "#7a6433")
        for c in range(1, NC + 1):
            for y in (Y + 4, Y + (NR + 1) * S + 4): T(px(c), y, colname(c), 11.5, "middle", "#7a6433" if c <= 26 else "#1769c4", c > 26)
        return px, py
    def wires(px, py, width, op):
        for i in sorted(range(len(W)), key=lambda i: not W[i][2].endswith("+")):
            k = W[i][2]; pts = [paths[i][0]]
            for a, b, c in zip(paths[i], paths[i][1:], paths[i][2:]):
                if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1]): pts.append(b)
            pts.append(paths[i][-1])
            d = "M" + " L".join(f"{px(x / 2):.1f} {py(y / 2):.1f}" for x, y in pts)
            ww = width * (1.8 if k.endswith("+") else 1)
            o.append(f'<path d="{d}" fill="none" stroke="#efe0bd" stroke-width="{ww + 2}" stroke-linejoin="round" stroke-opacity="{op}"/>')
            o.append(f'<path d="{d}" fill="none" stroke="{COL[k.rstrip("+")]}" stroke-width="{ww}" stroke-linejoin="round" stroke-linecap="round" stroke-opacity="{op}"/>')

    # component side
    T(X0 + S * .4, YA - 28, "1) ÜST YÜZ: parçaları buradan tak (A-A köşesi sol altta)", 18, bold=True)
    px, py = board(YA, False)
    def box(ref, l, t, r, b, fill, **k):   # margins in holes around the pins
        cs = [p[0] for p in P[ref].values()]; rs = [p[1] for p in P[ref].values()]
        x0, x1, y0, y1 = px(min(cs) - l), px(max(cs) + r), py(max(rs) + b), py(min(rs) - t)
        rect(x0, y0, x1 - x0, y1 - y0, fill, **k); return (x0 + x1) / 2, (y0 + y1) / 2, x0, y0, x1, y1
    def dots(ref, fill="#222"):
        for c, r, _ in P[ref].values(): o.append(f'<circle cx="{px(c)}" cy="{py(r)}" r="5" fill="{fill}"/>')
    cx, cy, x0, y0, x1, y1 = box("U1", .6, 3.2, .6, 2.6, "#e3effb", st="#185fa5", op=.93)
    rect(cx - 42, y1 - 49, 84, 44, "#cfd6dd", "#7d8790"); T(cx, y1 - 23, "anten tarafı", 11, "middle", "#444")
    rect(cx - 22, y0 - 4, 44, 26, "#b9bfc6", "#666"); T(cx, y0 + 14, "USB", 12, "middle", bold=True)
    T(cx, cy - 26, "U1", 17, "middle", bold=True); T(cx, cy - 6, "ESP32 DevKit V1", 13, "middle")
    T(cx, cy + 12, "2 × 15 dişi header", 11, "middle", "#555"); T(cx, cy + 28, "VIN boş kalacak", 11, "middle", "#b3261e")
    usedp = {n for a, b, *_ in W for n in (a, b)}
    for u in ("U1", "U2", "U3"):
        if u != "U1":
            mx, my, x0, y0, x1, y1 = box(u, .6, .6, .6, .6, "#33363b", st="#000", op=.95)
            T(mx, my - 30, u, 14, "middle", "#fff", True); T(mx, my - 14, "TMC2209", 10.5, "middle", "#ddd")
        for k, (c, r, n) in P[u].items():
            on = f"{u}.{k}" in usedp; left = c == min(p[0] for p in P[u].values())
            o.append(f'<circle cx="{px(c)}" cy="{py(r)}" r="5" fill="{"#222" if u == "U1" and on else "#ffd86b" if on else "#aaa"}"/>')
            f = ("#111" if on else "#a5adb5") if u == "U1" else ("#fff" if on else "#8b8f95")
            T(px(c) + (9 if left else -9), py(r) + 4, n, 11, "start" if left else "end", f, on)
    for ref in TITLE:
        term = ref in ("J9", "J10", "J11"); vert = len({p[0] for p in P[ref].values()}) == 1
        if term: m = (1.6, 1, 1.4, 1) if vert else (1, 1.5, 1, 1.6)
        else: m = (.45,) * 4
        mx, my, x0, y0, x1, y1 = box(ref, *m, "#a9d3a0" if term else "#3b3b3b", st="#2c5b26" if term else "#000")
        dots(ref, "#222" if term else "#ffd86b")
        for c, r, n in P[ref].values():
            if ref in PING: T(px(c) - 14, py(r) + 4, n, 10.5, "end", bold=True)
            elif ref in ("J12", "J13"): T(px(c) + 14, py(r) + 4, n, 10.5, bold=True)
            elif term and vert: T(px(c) + 9, py(r) + 4, n, 10.5, bold=True)
            elif term: T(px(c), py(r) + 21, n, 14, "middle", bold=True)
            elif ref == "J8": T(px(c), py(r) - 15, n, 12, "middle", bold=True)
            else: T(px(c), py(r) + 23, n, 9.5, "middle", bold=True)
        name = f"{ref} {TITLE[ref]}"
        if ref in PING: T(x1 + 2, y0 - 4, name, 11.5, "end", "#7a2e00", True)
        elif ref in ("J12", "J13"): T(x0 - 6, y0 - 5, name, 11.5, "start", "#7a2e00", True)
        elif ref in ("J10", "J11"): T(px(2.75), y0 - 4, name, 11.5, "start", "#7a2e00", True)
        elif ref == "J9": T(mx, y1 + 14, name, 11.5, "middle", "#7a2e00", True)
        elif ref == "J8": T(mx, y0 - 20, name, 11.5, "middle", "#7a2e00", True)
        else: T(mx, y0 - 5, name, 11.5, "middle", "#7a2e00", True)
    for ref in ("C1", "C3", "C4"):
        (c1, r1, _), (c2, r2, _) = P[ref]["1"], P[ref]["2"]; rad = (5 if ref == "C1" else 3.15) / 2.54 * S
        mx, my = px((c1 + c2) / 2), py((r1 + r2) / 2)
        o.append(f'<circle cx="{mx}" cy="{my}" r="{rad:.1f}" fill="#4d78a8" stroke="#1f3d5c" stroke-width="1.4"/>')
        dots(ref, "#fff"); T(px(c1) + (0 if ref == "C1" else 13), py(r1) + (-8 if ref == "C1" else 5), "+", 15, "middle", "#fff", True)
        T(px(c2) + (0 if ref == "C1" else 13), py(r2) + (-8 if ref == "C1" else 5), "−", 15, "middle", "#fff", True)
        if ref == "C1": T(mx, my + 22, "C1", 12, "middle", "#fff", True); T(mx, my + 34, VAL[ref], 10, "middle", "#fff")
        else: T(mx, my + rad + 13, f"{ref} {VAL[ref]}", 11, "middle", bold=True)
    for ref in ["R%d" % i for i in range(1, 10)]:
        (c1, r1, _), (c2, r2, _) = P[ref].values(); a, b, c, d = px(c1), py(r1), px(c2), py(r2)
        o.append(f'<path d="M{a} {b}L{c} {d}" stroke="#777" stroke-width="3"/>'); dots(ref)
        mx, my = (a + c) / 2, (b + d) / 2; h = b == d
        rect(mx - (27 if h else 11), my - (11 if h else 27), 54 if h else 22, 22 if h else 54, "#f3d9a6", "#8c6a2f", 8)
        T(mx, my + 4, f"{ref} {VAL[ref]}" if h else "", 10.5, "middle", bold=True)
        if not h: T(mx, my - 3, ref, 10, "middle", bold=True); T(mx, my + 10, VAL[ref], 10, "middle", bold=True)

    # solder side
    T(X0 + S * .4, YB - 28, "2) ALT YÜZ: lehim ve kablolar (kart sağa-sola çevrilmiş, A-A köşesi sağ altta)", 18, bold=True)
    qx, qy = board(YB, True)
    for u, col in (("U1", "#185fa5"), ("U2", "#555"), ("U3", "#555")):
        cs = [p[0] for p in P[u].values()]; rs = [p[1] for p in P[u].values()]
        o.append(f'<rect x="{qx(max(cs) + .6):.1f}" y="{qy(max(rs) + .6):.1f}" width="{(max(cs) - min(cs) + 1.2) * S:.1f}" height="{(max(rs) - min(rs) + 1.2) * S:.1f}" fill="{col}" fill-opacity=".07" stroke="{col}" stroke-dasharray="5 4"/>')
    wires(qx, qy, 3.4, 1)
    for ref, pads in P.items():
        for k, (c, r, n) in pads.items():
            on = f"{ref}.{k}" in usedp
            o.append(f'<circle cx="{qx(c)}" cy="{qy(r)}" r="6" fill="{"#dfe3e7" if on else "#c9b58c"}" stroke="#333" stroke-width="1.2"/>')
    halo = 'paint-order="stroke" stroke="#efe0bd" stroke-width="3.5" stroke-linejoin="round"'
    for ref, pads in P.items():
        cs = [p[0] for p in pads.values()]
        for k, (c, r, n) in pads.items():
            if ref[0] == "U" and f"{ref}.{k}" in usedp:
                inward = c == max(cs)       # right column (top view) is on the left here: label goes inward
                T(qx(c) + (10 if inward else -10), qy(r) + 4, n, 10.5, "start" if inward else "end", "#111", True, halo)
        rs = [p[1] for p in pads.values()]; mx = sum(map(qx, cs)) / len(cs); my = sum(map(qy, rs)) / len(rs)
        if ref[0] == "U": T(mx, my - (60 if ref == "U1" else 0), ref, 16, "middle", "#111", True, halo)
        elif ref in ("J12", "J13"): T(qx(2) + 11, qy(max(rs)) - 10, ref, 12, "middle", "#7a2e00", True, halo)
        elif ref in PING: T(qx(41), qy(max(rs)) - 10, ref, 12, "middle", "#7a2e00", True, halo)
        elif ref in ("J5", "J6", "J7"): T(mx, qy(1) + 8, f"{ref}", 12, "middle", "#7a2e00", True, halo)
        elif ref == "J8": T(mx, qy(30) + 6, ref, 12, "middle", "#7a2e00", True, halo)
        elif ref in ("J10", "J11"): T(qx(2) + 3, my + 4, ref, 12, "middle", "#7a2e00", True, halo)
        elif ref == "R1": T(mx - 10, my + 4, ref, 11, "end", "#7a2e00", True, halo)
        elif ref[0] == "R": T(mx, my + 4, ref, 11, "middle", "#7a2e00", True, halo)
        elif ref in ("C3", "C4"): T(mx, my - 22, ref, 11, "middle", "#7a2e00", True, halo)
        else: T(mx, my - 11, ref, 11, "middle", "#7a2e00", True, halo)

    # wire list
    TX = X0 + (NC + 1) * S + 50; y = YA - 28
    T(TX, y, "3) KABLO LİSTESİ", 18, bold=True); y += 20
    T(TX, y, "Delik adı = kısa kenardaki harf - uzun kenardaki harf.", 12, fill="#555"); y += 16
    T(TX, y, "′ işareti (mavi) = uzun kenardaki ikinci alfabe (A′–P′).", 12, fill="#1769c4", bold=True); y += 16
    T(TX, y, "Kalın = 0,5–0,75 mm². Diğerleri ince kablo. Hepsi izoleli.", 12, fill="#555"); y += 14
    steps = {1: "ADIM 1: Besleme + servo", 2: "ADIM 2: Motor sürücüleri", 3: "ADIM 3: PING sensörleri (gerekirse)", 4: "ADIM 4: I²C sensörleri (gerekirse)"}
    n = 0
    for st, nm in steps.items():
        y += 26; T(TX, y, nm, 14, bold=True); y += 5
        for a, b, k, s in W:
            if s != st: continue
            n += 1; y += 19.5; kk = k.rstrip("+")
            o.append(f'<rect x="{TX}" y="{y - 10:.1f}" width="11" height="11" fill="none" stroke="#555"/>')
            T(TX + 18, y, n, 11, fill="#777")
            o.append(f'<path d="M{TX + 40} {y - 4:.1f}h26" stroke="{COL[kk]}" stroke-width="{7 if k.endswith("+") else 3.5}"/>')
            T(TX + 76, y, f"{hole(xy(a))} → {hole(xy(b))}", 12.5, bold=True)
            T(TX + 176, y, f"{pname(a)} → {pname(b)}", 12); T(TX + 345, y, ("KALIN " if k.endswith("+") else "") + KIND[kk], 11, fill="#555")
    y += 34; T(TX, y, "ÖNEMLİ", 14, bold=True, fill="#b3261e")
    for s in ("• Modülleri takmadan önce ölç: VS–GND, 5,1 V–GND, 3V3–GND", "  arasında kısa devre olmamalı.",
              "• Sürücünün yönü: üstten bakınca EN sağ altta (D-O ve P-O).",
              "• Kondansatörlerin + ve − bacaklarına dikkat et.", "• Enerji varken motor kablosunu sökme.",
              "• ESP32 beslemesi Pi'nin USB'sinden gelir, VIN'e kablo bağlama.",
              "• Çizimdeki kablolar birbirine değmez: üst üste geçenler bağlı değildir."):
        y += 18; T(TX, y, s, 12)
    WD, H = TX + 495, max(YB + (NR + 1) * S + 40, y + 30)
    head = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{WD}" height="{H:.0f}" viewBox="0 0 {WD} {H:.0f}" font-family="Helvetica, Arial, sans-serif">',
            '<title>ELEC 491 yedek kart: 42 × 30 delikli pertinaks yerleşimi</title>', f'<rect width="{WD}" height="{H:.0f}" fill="#fff"/>',
            f'<text x="{X0 + 10}" y="46" font-size="25" font-weight="bold">ELEC 491 yedek kart: 42 × 30 delikli pertinaks</text>',
            f'<text x="{X0 + 10}" y="72" font-size="13.5" fill="#555">Bağlantılar iki katmanlı PCB (v2) ile aynı, J15 hariç. config.h pinleri değişmez. Delikleri ayrı ayrı (adacıklı) kart için; delik aralığı 2,54 mm.</text>']
    open(OUT, "w").write("\n".join(head + o) + "\n</svg>\n")

if __name__ == "__main__":
    ok = check(); svg(route()); print("wrote", os.path.normpath(OUT)); sys.exit(not ok)

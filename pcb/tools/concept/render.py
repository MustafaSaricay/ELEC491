"""SVG drawing in the style of esp32_pcb_layout.svg."""
from route import CELL, CLASSES

S = 6.0          # px per mm
OX, OY = 190.0, 150.0   # board origin in px

BOT = "#c77a2e"  # bottom copper
TOP = "#4d9de0"  # top copper (2-layer only)
PAD = "#e3a35c"


def px(c):
    return c * CELL * S


def X(x):
    return OX + px(x)


def Y(y):
    return OY + px(y)


def esc(t):
    return t.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def text(x, y, t, cls="s", anchor="start", extra=""):
    return f'<text class="{cls}" x="{x:.1f}" y="{y:.1f}" text-anchor="{anchor}"{extra}>{esc(t)}</text>'


def polyline_pts(cells):
    """Collapse a cell path to corner points."""
    pts = [cells[0]]
    for i in range(1, len(cells) - 1):
        a, b, c = cells[i - 1], cells[i], cells[i + 1]
        if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1]):
            pts.append(b)
    if len(cells) > 1:
        pts.append(cells[-1])
    return pts


def path_d(cells):
    pts = polyline_pts([(y, x) for (_, y, x) in cells])
    return "M" + " L".join(f"{X(x):.1f} {Y(y):.1f}" for (y, x) in pts)


def runs(cells, thin):
    """Split a path into runs of equal 'thin' flag (overlapping by one cell)."""
    out, cur, flag = [], [cells[0]], thin[0]
    for c, t in zip(cells[1:], thin[1:]):
        if t != flag:
            cur.append(c)
            out.append((flag, cur))
            cur, flag = [c], t
        else:
            cur.append(c)
    out.append((flag, cur))
    return out


def render(b, title, subtitle, notes, legend_layers):
    Wpx = max(OX + px(b.W) + 250, 1480)
    board_h = px(b.H)
    notes_y = OY + board_h + 125
    Hpx = notes_y + 22 * len(notes) + 30
    o = []
    o.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{Wpx:.0f}" height="{Hpx:.0f}" '
             f'viewBox="0 0 {Wpx:.0f} {Hpx:.0f}" font-family="Helvetica, Arial, sans-serif">')
    o.append(f"<title>{esc(title)}</title>")
    o.append("""<style>
 .h { font-size: 15px; font-weight: bold; fill: #1d1d1d; }
 .t { font-size: 13px; fill: #1d1d1d; }
 .s { font-size: 12px; fill: #444; }
 .b { font-size: 11px; fill: #f2f2f2; }
 .bl { font-size: 11px; fill: #f2f2f2; font-weight: bold; }
 .m { font-size: 8px; font-family: Menlo, Consolas, monospace; fill: #e8e8e8; }
 .j { font-size: 10px; font-weight: bold; fill: #ffffff; }
</style>""")
    o.append(f'<rect width="{Wpx:.0f}" height="{Hpx:.0f}" fill="#ffffff"/>')
    o.append(text(40, 36, title, "h", extra=' style="font-size:18px"'))
    for i, line in enumerate(subtitle):
        o.append(text(40, 56 + 16 * i, line, "s"))
    # board
    bw, bh = px(b.W), px(b.H)
    o.append(f'<rect x="{OX}" y="{OY}" width="{bw:.1f}" height="{bh:.1f}" rx="8" fill="#1e4d34"/>')
    g = 10 * S
    x = OX + g
    while x < OX + bw - 1:
        o.append(f'<line x1="{x:.1f}" y1="{OY}" x2="{x:.1f}" y2="{OY + bh:.1f}" stroke="#2a5e43" stroke-width="1"/>')
        x += g
    y = OY + g
    while y < OY + bh - 1:
        o.append(f'<line x1="{OX}" y1="{y:.1f}" x2="{OX + bw:.1f}" y2="{y:.1f}" stroke="#2a5e43" stroke-width="1"/>')
        y += g
    # module bodies (outline only, so routing underneath stays visible)
    for c in b.comps:
        if c["kind"] != "module":
            continue
        x0, y0, x1, y1 = c["box"]
        o.append(f'<rect x="{X(x0):.1f}" y="{Y(y0):.1f}" width="{px(x1 - x0):.1f}" height="{px(y1 - y0):.1f}" rx="3" '
                 f'fill="#000" fill-opacity="0.18" stroke="#d6d6d6" stroke-width="1.2" stroke-dasharray="5 3"/>')
    # antenna keep-out
    ka = getattr(b, "antenna", None)
    if ka:
        x0, y0, x1, y1 = ka
        o.append(f'<rect x="{X(x0):.1f}" y="{Y(y0):.1f}" width="{px(x1 - x0):.1f}" height="{px(y1 - y0):.1f}" '
                 f'fill="none" stroke="#9fb8a9" stroke-width="1" stroke-dasharray="2 3"/>')
        o.append(text(X((x0 + x1) / 2), Y((y0 + y1) / 2) + 4, "antenna: no copper", "m", "middle",
                      ' style="fill:#9fb8a9;font-size:10px"'))
    # copper: bottom first, then top
    for layer, color in ((0, BOT), (1, TOP)):
        for nid, cells, thin in b.paths:
            if cells[0][0] != layer:
                continue
            cls = b.nets[nid]["cls"]
            w = CLASSES[cls][2]
            for is_thin, part in runs(cells, thin):
                ww = min(w, 0.8) if is_thin else w
                if len(part) < 2:
                    continue
                o.append(f'<path d="{path_d(part)}" fill="none" stroke="{color}" stroke-width="{ww * S:.1f}" '
                         f'stroke-linecap="round" stroke-linejoin="round"/>')
    # pads
    for p in b.pads:
        cx, cy = X(p["x"]), Y(p["y"])
        rp = (0.9 if p["r"] == 1 else 1.6) * S
        hole = (0.45 if p["r"] == 1 else 0.7) * S
        if p["sq"]:
            o.append(f'<rect x="{cx - rp:.1f}" y="{cy - rp:.1f}" width="{2 * rp:.1f}" height="{2 * rp:.1f}" fill="{PAD}"/>')
        else:
            o.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{rp:.1f}" fill="{PAD}"/>')
        o.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{hole:.1f}" fill="#10261a"/>')
    # vias (2L) / jumper holes (1L)
    if b.mode == "2L":
        for nid, y, x in b.vias:
            o.append(f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="{0.45 * S:.1f}" fill="#d9d9d9" stroke="#555" stroke-width="0.8"/>')
            o.append(f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="{0.15 * S:.1f}" fill="#10261a"/>')
    # jumpers (1L)
    for k, (nid, cells) in enumerate(b.jumpers, 1):
        (_, y0, x0), (_, y1, x1) = cells[0], cells[-1]
        for (yy, xx) in ((y0, x0), (y1, x1)):
            o.append(f'<circle cx="{X(xx):.1f}" cy="{Y(yy):.1f}" r="{0.9 * S:.1f}" fill="{PAD}"/>')
            o.append(f'<circle cx="{X(xx):.1f}" cy="{Y(yy):.1f}" r="{0.4 * S:.1f}" fill="#10261a"/>')
        o.append(f'<line x1="{X(x0):.1f}" y1="{Y(y0):.1f}" x2="{X(x1):.1f}" y2="{Y(y1):.1f}" stroke="#f4f4f4" '
                 f'stroke-width="{0.7 * S:.1f}" stroke-linecap="round"/>')
        mx, my = (X(x0) + X(x1)) / 2, (Y(y0) + Y(y1)) / 2
        horiz = y0 == y1
        o.append(f'<rect x="{mx - 12:.1f}" y="{my - 7:.1f}" width="24" height="14" rx="3" fill="#7a2fa8"/>')
        o.append(text(mx, my + 4, f"W{k}", "j", "middle"))
        b.jumper_labels = getattr(b, "jumper_labels", []) + [(f"W{k}", b.nets[nid]["name"])]
    # parts and labels
    for c in b.comps:
        kind = c["kind"]
        if kind == "module":
            x0, y0, x1, y1 = c["box"]
            title = (c["sub"] + " " + c["label"]) if c["name"] != "U1" else c["label"] + " " + c["sub"]
            if c["name"] == "U4":   # single-layer concept still uses the module
                title = "U4 level shifter (BSS138, 4 ch)"
            o.append(text(X((x0 + x1) / 2), Y(y0) - 5, title, "bl", "middle"))
        elif kind in ("part", "cap"):
            x1, y1, x2, y2 = c["p"]
            if kind == "cap":
                cx, cy = (X(x1) + X(x2)) / 2, (Y(y1) + Y(y2)) / 2
                rr = max(abs(X(x2) - X(x1)), abs(Y(y2) - Y(y1))) / 2 + 7
                o.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{rr:.1f}" fill="none" stroke="#f2f2f2" stroke-width="1.3"/>')
                o.append(text(cx, cy - rr - 4, f'{c["name"]} {c["label"]}', "b", "middle"))
                o.append(text(X(x1) + (9 if x1 == x2 else -9), Y(y1) + (-6 if x1 == x2 else 4), "+", "b", "middle"))
            else:
                o.append(f'<rect x="{min(X(x1), X(x2)) - 4:.1f}" y="{min(Y(y1), Y(y2)) + 6:.1f}" width="8" '
                         f'height="{abs(Y(y2) - Y(y1)) - 12:.1f}" rx="2" fill="#c9b27c" stroke="#7a6a43"/>')
                o.append(text(X(x1), min(Y(y1), Y(y2)) - 8, c["name"], "m", "middle", ' style="font-size:9px"'))
        elif kind == "conn":
            x0, y0, x1, y1 = c["box"]
            o.append(f'<rect x="{X(x0):.1f}" y="{Y(y0):.1f}" width="{px(x1 - x0):.1f}" height="{px(y1 - y0):.1f}" rx="2" '
                     f'fill="none" stroke="#f2f2f2" stroke-width="1.2"/>')
    # pin labels
    for p in b.pads:
        comp = next((c for c in b.comps if c["name"] == p["comp"]), None)
        if comp is None:
            continue
        cx, cy = X(p["x"]), Y(p["y"])
        if comp["kind"] == "module":
            x0, _, x1, _ = comp["box"]
            mid = X((x0 + x1) / 2)
            if cx < mid:
                o.append(text(cx + 8, cy + 3, p["pin"], "m"))
            else:
                o.append(text(cx - 8, cy + 3, p["pin"], "m", "end"))
        elif comp["kind"] == "conn":
            side = comp["side"]
            if side == "inner":   # a connector inside the board, beside another one: no outside labels
                continue
            if side == "out":
                o.append(text(OX + px(b.W) + 6, cy + 4, p["pin"], "s", extra=' style="font-size:10px"'))
            elif side == "left":
                o.append(text(OX - 6, cy + 4, p["pin"], "s", "end", ' style="font-size:10px"'))
            elif side == "top":
                o.append(text(cx, OY - 6, p["pin"], "s", "start",
                              f' style="font-size:9px" transform="rotate(-90 {cx:.1f} {OY - 6:.1f})"'))
            else:
                yy = OY + px(b.H) + 6
                o.append(text(cx + 3, yy, p["pin"], "s", "start",
                              f' style="font-size:9px" transform="rotate(90 {cx + 3:.1f} {yy:.1f})"'))
    # connector names, outside the board
    for c in b.comps:
        if c["kind"] != "conn":
            continue
        x0, y0, x1, y1 = c["box"]
        nm = f'{c["name"]} {c["label"]}'
        side = c["side"]
        if side == "inner":
            continue   # named under the outer connector beside it
        elif side == "out":
            o.append(text(OX + px(b.W) + 42, (Y(y0) + Y(y1)) / 2 + 4, nm, "t", extra=' style="font-weight:bold"'))
            for ic in b.comps:   # an inner connector on the same rows: second line
                if ic["kind"] == "conn" and ic.get("side") == "inner" and y0 < (ic["box"][1] + ic["box"][3]) / 2 < y1:
                    o.append(text(OX + px(b.W) + 42, (Y(y0) + Y(y1)) / 2 + 20,
                                  f'{ic["name"]} (inner row): {ic["label"]}', "t", extra=' style="font-size:11px"'))
        elif side == "left":
            o.append(text(OX - 42, (Y(y0) + Y(y1)) / 2 + 4, nm, "t", "end", ' style="font-weight:bold"'))
        elif side == "top":
            o.append(text((X(x0) + X(x1)) / 2, OY - 52, c["name"], "t", "middle", ' style="font-weight:bold"'))
            o.append(text((X(x0) + X(x1)) / 2, OY - 37, c["label"], "s", "middle"))
        else:
            o.append(text((X(x0) + X(x1)) / 2, OY + bh + 46, c["name"], "t", "middle", ' style="font-weight:bold"'))
            o.append(text((X(x0) + X(x1)) / 2, OY + bh + 61, c["label"], "s", "middle"))
    # mounting holes
    for (x, y) in b.holes:
        o.append(f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="{1.7 * S:.1f}" fill="#ffffff" stroke="#c9d6cf" stroke-width="2"/>')
    # legend
    ly = OY + bh + 90
    lx = 40
    items = [(0.3, "signals 0.3 mm"), (0.5, "3V3 / GND / sensor 5 V 0.4 mm"), (1.2, "motor coils 1.2 mm"),
             (2.0, "VS / motor GND / servo 5 V 2 mm")]
    for w, lab in items:
        o.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 30}" y2="{ly}" stroke="{BOT}" stroke-width="{w * S:.1f}" stroke-linecap="round"/>')
        o.append(text(lx + 38, ly + 4, lab, "s"))
        lx += 50 + 6.3 * len(lab)
    lx = 40
    ly += 24
    for color, lab in legend_layers:
        if color == "via":
            o.append(f'<circle cx="{lx + 15}" cy="{ly}" r="{0.45 * S:.1f}" fill="#d9d9d9" stroke="#555" stroke-width="0.8"/>')
            o.append(text(lx + 38, ly + 4, lab, "s"))
            lx += 50 + 6.3 * len(lab)
            continue
        if color == "jumper":
            o.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 30}" y2="{ly}" stroke="#bdbdbd" stroke-width="4" stroke-linecap="round"/>')
            o.append(f'<rect x="{lx + 3}" y="{ly - 7}" width="24" height="14" rx="3" fill="#7a2fa8"/>')
            o.append(text(lx + 15, ly + 4, "W", "j", "middle"))
            o.append(text(lx + 38, ly + 4, lab, "s"))
            lx += 50 + 6.3 * len(lab)
            continue
        o.append(f'<line x1="{lx}" y1="{ly}" x2="{lx + 30}" y2="{ly}" stroke="{color}" stroke-width="4.8" stroke-linecap="round"/>')
        o.append(text(lx + 38, ly + 4, lab, "s"))
        lx += 50 + 6.3 * len(lab)
    for i, line in enumerate(notes):
        o.append(text(40, notes_y + 22 * i + 20, line, "t"))
    o.append("</svg>")
    return "\n".join(o)

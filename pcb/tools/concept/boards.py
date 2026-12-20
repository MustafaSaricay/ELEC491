"""Placement and netlists of the single-layer and two-layer concept boards."""
import route
from route import Board, esp32, tmc, shifter, two_pin, add_comp

FLIP = set()   # connectors whose pin order is reversed (searched by run.py)
FLIPPABLE = ["J1", "J2", "J3", "J4", "J5", "J6", "J7", "J14"]


def conn(b, name, label, x, y, pins, vertical, **kw):
    if name in FLIP:
        pins = list(reversed(pins))
    return route.conn(b, name, label, x, y, pins, vertical, **kw)

SIG, PWR, COIL, BIG = "sig", "pwr", "coil", "big"


def classes(b):
    for n in ("3V3", "GND", "5VP"):
        b.net(n, "thin")
    for n in ("VS1", "VS2", "PGND1", "PGND2", "5VS"):
        b.net(n, BIG)
    for m in ("M1", "M2"):
        for c in ("A2", "A1", "B1", "B2"):
            b.net(f"{m}{c}", COIL)


def board_1l():
    W, H = 208, 122
    b = Board(W, H, "1L")
    classes(b)
    for (x, y) in ((6, 6), (W - 7, 6), (6, H - 7), (W - 7, H - 7)):
        b.hole(x, y)
    b.keepout(81, 41, 128, 58)
    b.antenna = (81, 41, 128, 58)  # ESP32 antenna

    e = esp32(b, 84, 60, {
        "D32": "DIR2", "D33": "STEP2", "D25": "EN2", "D26": "SDA1", "D27": "SCL1", "D13": "SERVO",
        "D23": "SDA0", "D22": "SCL0", "D21": "EN1", "D19": "STEP1", "D18": "DIR1",
        "D5": "P1L", "TX2": "P2L", "RX2": "P3L", "D4": "P4L", "GND": "GND", "3V3": "3V3"})
    u2 = tmc(b, "U2", 144, 42, 0, {
        "EN": "EN1", "STEP": "STEP1", "DIR": "DIR1", "VS": "VS1", "GND2": "PGND1",
        "A2": "M1A2", "A1": "M1A1", "B1": "M1B1", "B2": "M1B2", "VIO": "3V3", "GND": "GND"})
    u3 = tmc(b, "U3", 64, 42, 180, {
        "EN": "EN2", "STEP": "STEP2", "DIR": "DIR2", "VS": "VS2", "GND2": "PGND2",
        "A2": "M2A2", "A1": "M2A1", "B1": "M2B1", "B2": "M2B2", "VIO": "3V3", "GND": "GND"})
    # PING))) dividers (same as the two-layer board): 1k SIG -> GPIO node, 1k8 node -> GND
    div = {}
    for i, x in enumerate((144, 150, 156, 162), 1):
        div[i] = (two_pin(b, f"R{2 * i + 1}", "1k", x, 82, x, 94, f"P{i}H", f"P{i}L"),
                  two_pin(b, f"R{2 * i + 2}", "1k8", x, 98, x, 110, f"P{i}L", "GND"))
    r1 = two_pin(b, "R1", "10k", 154, 48, 154, 60, "EN1", "3V3")
    r2 = two_pin(b, "R2", "10k", 54, 48, 54, 60, "EN2", "3V3")

    j12 = conn(b, "J12", "motor 1", 200, 50, [("A2", "M1A2"), ("A1", "M1A1"), ("B1", "M1B1"), ("B2", "M1B2")], True)
    # second motor-1 output, in parallel with J12: run both motors from U2 alone (U3 left out)
    j15 = conn(b, "J15", "motor 2 (1 driver)", 184, 50, [("A2", "M1A2"), ("A1", "M1A1"), ("B1", "M1B1"), ("B2", "M1B2")], True, side="inner")
    j13 = conn(b, "J13", "motor 2", 8, 50, [("B2", "M2B2"), ("B1", "M2B1"), ("A1", "M2A1"), ("A2", "M2A2")], True, side="left")
    j10 = conn(b, "J10", "VS 1 (EMS)", 200, 24, [("VS", "VS1"), ("GND", "PGND1")], True, pitch=8, r=2)
    j11 = conn(b, "J11", "VS 2 (EMS)", 8, 70, [("GND", "PGND2"), ("VS", "VS2")], True, pitch=8, r=2, side="left")
    c3a = two_pin(b, "C3a", "100µF", 184, 24, 184, 28, "VS1", "PGND1", kind="cap")
    c3b = two_pin(b, "C3b", "100µF", 24, 70, 24, 74, "PGND2", "VS2", kind="cap")

    j1 = conn(b, "J1", "PING front", 200, 66, [("SIG", "P1H"), ("5V", "5VP"), ("GND", "GND")], True)
    j2 = conn(b, "J2", "PING rear", 200, 82, [("SIG", "P2H"), ("5V", "5VP"), ("GND", "GND")], True)
    j14 = conn(b, "J14", "5.1 V in (PINGs)", 200, 98, [("+", "5VP"), ("−", "GND")], True)
    j3 = conn(b, "J3", "PING left", 150, 116, [("SIG", "P3H"), ("5V", "5VP"), ("GND", "GND")], False, side="bottom")
    j4 = conn(b, "J4", "PING right", 168, 116, [("SIG", "P4H"), ("5V", "5VP"), ("GND", "GND")], False, side="bottom")

    j5 = conn(b, "J5", "MPU9250", 112, 6, [("GND", "GND"), ("3V3", "3V3"), ("SDA", "SDA0"), ("SCL", "SCL0")], False, side="top")
    j6 = conn(b, "J6", "AS5600 #1", 134, 6, [("GND", "GND"), ("3V3", "3V3"), ("SDA", "SDA0"), ("SCL", "SCL0")], False, side="top")
    j7 = conn(b, "J7", "AS5600 #2", 8, 88, [("GND", "GND"), ("3V3", "3V3"), ("SDA", "SDA1"), ("SCL", "SCL1")], True, side="left")
    j8 = conn(b, "J8", "servo", 24, 116, [("S", "SERVO"), ("+", "5VS"), ("−", "GND")], False, side="bottom")
    j9 = conn(b, "J9", "5.1 V in (servo)", 44, 114, [("+", "5VS"), ("−", "GND")], False, pitch=8, r=2, side="bottom")
    c1 = two_pin(b, "C1", "1000µF", 62, 104, 70, 104, "5VS", "GND", kind="cap")

    # netlist (pin order inside a net does not matter; the router grows a tree)
    b.connect("VS1", u2["PVS"], j10["VS"], c3a[0])
    b.connect("PGND1", u2["PGND2"], j10["GND"], c3a[1])
    b.connect("VS2", u3["PVS"], j11["VS"], c3b[1])
    b.connect("PGND2", u3["PGND2"], j11["GND"], c3b[0])
    for c in ("A2", "A1", "B1", "B2"):
        b.connect(f"M1{c}", u2["P" + c], j12[c], j15[c])
        b.connect(f"M2{c}", u3["P" + c], j13[c])
    b.connect("5VS", j9["+"], j8["+"], c1[0])
    b.connect("EN1", e["RD21"], u2["SEN"], r1[0])
    b.connect("STEP1", e["RD19"], u2["SSTEP"])
    b.connect("DIR1", e["RD18"], u2["SDIR"])
    b.connect("EN2", e["LD25"], u3["SEN"], r2[0])
    b.connect("STEP2", e["LD33"], u3["SSTEP"])
    b.connect("DIR2", e["LD32"], u3["SDIR"])
    b.connect("SERVO", e["LD13"], j8["S"])
    b.connect("SDA0", e["RD23"], j5["SDA"], j6["SDA"])
    b.connect("SCL0", e["RD22"], j5["SCL"], j6["SCL"])
    b.connect("SDA1", e["LD26"], j7["SDA"])
    b.connect("SCL1", e["LD27"], j7["SCL"])
    for i, ep in enumerate(("RD5", "RTX2", "RRX2", "RD4"), 1):
        b.connect(f"P{i}L", e[ep], div[i][0][1], div[i][1][0])
    for i, j in enumerate((j1, j2, j3, j4), 1):
        b.connect(f"P{i}H", div[i][0][0], j["SIG"])
    b.connect("5VP", j14["+"], j1["5V"], j2["5V"], j3["5V"], j4["5V"])
    b.connect("3V3", e["R3V3"], u2["PVIO"], u3["PVIO"], r1[1], r2[1], j5["3V3"], j6["3V3"], j7["3V3"])
    b.connect("GND", [e["LGND"], e["RGND"]], u2["PGND"], u3["PGND"], *[div[i][1][1] for i in div],
              j1["GND"], j2["GND"], j3["GND"], j4["GND"], j14["−"], j5["GND"], j6["GND"], j7["GND"],
              j8["−"], j9["−"], c1[1])
    return b


def board_2l():
    W, H = 156, 156
    b = Board(W, H, "2L")
    classes(b)
    for (x, y) in ((6, 6), (W - 7, 6), (6, H - 7), (W - 7, H - 7)):
        b.hole(x, y)
    b.keepout(21, 75, 68, 92)  # antenna
    b.antenna = (21, 75, 68, 92)

    # Current firmware pins: servo 13, STEP 25, DIR 26, EN 27; new: I2C0 21/22, I2C1 32/33, PING 4/16/17/14
    e = esp32(b, 24, 94, {
        "D13": "SERVO", "D25": "STEP", "D26": "DIR", "D27": "EN",
        "D21": "SDA0", "D22": "SCL0", "D32": "SDA1", "D33": "SCL1",
        "D4": "P1L", "RX2": "P2L", "TX2": "P3L", "D14": "P4L", "GND": "GND", "3V3": "3V3"})
    u2 = tmc(b, "U2", 92, 20, 0, {
        "EN": "EN", "STEP": "STEP", "DIR": "DIR", "VS": "VS1", "GND2": "PGND1",
        "A2": "M1A2", "A1": "M1A1", "B1": "M1B1", "B2": "M1B2", "VIO": "3V3", "GND": "GND"})
    u3 = tmc(b, "U3", 92, 62, 0, {
        "EN": "EN", "STEP": "STEP", "DIR": "DIR", "VS": "VS2", "GND2": "PGND2",
        "A2": "M2A2", "A1": "M2A1", "B1": "M2B1", "B2": "M2B2", "VIO": "3V3", "GND": "GND"})
    # PING))) dividers, one column per sensor: 1k from SIG (PnH) down to the GPIO node (PnL),
    # 1.8k from the node to GND. 5.1 V echo -> 3.28 V at the ESP32; the 1k limits trigger current.
    div = {}
    for i, x in enumerate((92, 98, 104, 110), 1):
        div[i] = (two_pin(b, f"R{2 * i}", "1k", x, 98, x, 110, f"P{i}H", f"P{i}L"),
                  two_pin(b, f"R{2 * i + 1}", "1k8", x, 114, x, 126, f"P{i}L", "GND"))
    r1 = two_pin(b, "R1", "10k", 102, 24, 102, 36, "EN", "3V3")

    j10 = conn(b, "J10", "VS 1 (EMS)", 120, 7, [("VS", "VS1"), ("GND", "PGND1")], False, pitch=8, r=2, side="top")
    j12 = conn(b, "J12", "motor 1", 148, 28, [("A2", "M1A2"), ("A1", "M1A1"), ("B1", "M1B1"), ("B2", "M1B2")], True)
    # second motor-1 output, in parallel with J12: run both motors from U2 alone (U3 left out)
    j15 = conn(b, "J15", "motor 2 (1 driver)", 136, 28, [("A2", "M1A2"), ("A1", "M1A1"), ("B1", "M1B1"), ("B2", "M1B2")], True, side="inner")
    j11 = conn(b, "J11", "VS 2 (EMS)", 148, 48, [("VS", "VS2"), ("GND", "PGND2")], True, pitch=8, r=2)
    j13 = conn(b, "J13", "motor 2", 148, 70, [("A2", "M2A2"), ("A1", "M2A1"), ("B1", "M2B1"), ("B2", "M2B2")], True)
    c3a = two_pin(b, "C3a", "100µF", 124, 21, 128, 21, "VS1", "PGND1", kind="cap")
    c3b = two_pin(b, "C3b", "100µF", 132, 52, 132, 56, "VS2", "PGND2", kind="cap")

    j1 = conn(b, "J1", "PING front", 148, 96, [("SIG", "P1H"), ("5V", "5VP"), ("GND", "GND")], True)
    j2 = conn(b, "J2", "PING rear", 148, 114, [("SIG", "P2H"), ("5V", "5VP"), ("GND", "GND")], True)
    j3 = conn(b, "J3", "PING left", 96, 150, [("SIG", "P3H"), ("5V", "5VP"), ("GND", "GND")], False, side="bottom")
    j4 = conn(b, "J4", "PING right", 116, 150, [("SIG", "P4H"), ("5V", "5VP"), ("GND", "GND")], False, side="bottom")

    j5 = conn(b, "J5", "MPU9250", 16, 6, [("GND", "GND"), ("3V3", "3V3"), ("SDA", "SDA0"), ("SCL", "SCL0")], False, side="top")
    j6 = conn(b, "J6", "AS5600 #1", 40, 6, [("GND", "GND"), ("3V3", "3V3"), ("SDA", "SDA0"), ("SCL", "SCL0")], False, side="top")
    j7 = conn(b, "J7", "AS5600 #2", 66, 6, [("GND", "GND"), ("3V3", "3V3"), ("SDA", "SDA1"), ("SCL", "SCL1")], False, side="top")
    j8 = conn(b, "J8", "servo", 6, 30, [("S", "SERVO"), ("+", "5VS"), ("−", "GND")], True, side="left")
    j9 = conn(b, "J9", "5.1 V in", 6, 50, [("+", "5VS"), ("−", "GND")], True, pitch=8, r=2, side="left")
    c1 = two_pin(b, "C1", "1000µF", 24, 40, 32, 40, "5VS", "GND", kind="cap", halo=1)  # 2 mm pads

    b.connect("VS1", u2["PVS"], j10["VS"], c3a[0])
    b.connect("PGND1", u2["PGND2"], j10["GND"], c3a[1])
    b.connect("VS2", u3["PVS"], j11["VS"], c3b[0])
    b.connect("PGND2", u3["PGND2"], j11["GND"], c3b[1])
    for c in ("A2", "A1", "B1", "B2"):
        b.connect(f"M1{c}", u2["P" + c], j12[c], j15[c])
        b.connect(f"M2{c}", u3["P" + c], j13[c])
    b.connect("5VS", j9["+"], j8["+"], c1[0])
    b.alias("5VS", "5VP")  # same 5.1 V input: PING branches are drawn thinner
    b.connect("5VP", j9["+"], j1["5V"], j2["5V"], j3["5V"], j4["5V"])
    b.connect("EN", e["LD27"], u2["SEN"], u3["SEN"], r1[0])
    b.connect("STEP", e["LD25"], u2["SSTEP"], u3["SSTEP"])
    b.connect("DIR", e["LD26"], u2["SDIR"], u3["SDIR"])
    b.connect("SERVO", e["LD13"], j8["S"])
    b.connect("SDA0", e["RD21"], j5["SDA"], j6["SDA"])
    b.connect("SCL0", e["RD22"], j5["SCL"], j6["SCL"])
    b.connect("SDA1", e["LD32"], j7["SDA"])
    b.connect("SCL1", e["LD33"], j7["SCL"])
    for i, ep in enumerate(("RD4", "RRX2", "RTX2", "LD14"), 1):
        (rt, rb) = div[i]
        b.connect(f"P{i}L", e[ep], rt[1], rb[0])
    for i, j in enumerate((j1, j2, j3, j4), 1):
        b.connect(f"P{i}H", div[i][0][0], j["SIG"])
    b.connect("3V3", e["R3V3"], u2["PVIO"], u3["PVIO"], r1[1], j5["3V3"], j6["3V3"], j7["3V3"])
    b.connect("GND", [e["LGND"], e["RGND"]], u2["PGND"], u3["PGND"], *[div[i][1][1] for i in div],
              j1["GND"], j2["GND"], j3["GND"], j4["GND"], j5["GND"], j6["GND"], j7["GND"],
              j8["−"], j9["−"], c1[1])
    return b

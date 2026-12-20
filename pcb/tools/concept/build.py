import pickle
import sys

from preview import topng
from render import render, BOT, TOP

import os
OUT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..")) + "/"

b1 = pickle.load(open("best_1L.pkl", "rb"))
b2 = pickle.load(open("best_2L.pkl", "rb"))
mm = lambda c: c * 0.635

w1 = ", ".join(f"W{k} on {b1.nets[n]['name']}" for k, (n, _) in enumerate(b1.jumpers, 1))

svg1 = render(
    b1,
    "ELEC 491 car: single-layer board with sensors (concept layout)",
    [
        "Top view, component side. All copper is on the bottom, drawn as seen through the board. Routed on a 0.635 mm grid with no crossings: "
        f"the {len(b1.jumpers)} places that need a crossing use wire links.",
        f"DOIT ESP32 DevKit V1 30-pin (rows 25.4 mm apart), two TMC2209 StepSticks. "
        f"{mm(b1.W):.0f} × {mm(b1.H):.0f} mm, 1 grid square = 10 mm.",
    ],
    [
        "• Pins differ from config.h. Driver 1: EN GPIO21, STEP 19, DIR 18. Driver 2 has its OWN pins: EN 25, STEP 33, DIR 32. "
        "The firmware sets both STEP pins in one register write,",
        "   so the two motors still step together. Servo GPIO13. I²C bus 0 (J5 MPU9250, J6 AS5600 #1): SDA 23, SCL 22. "
        "I²C bus 1 (J7 AS5600 #2): SDA 26, SCL 27.",
        "• PING))): front GPIO5, rear 17, left 16, right 4, each through a divider: 1 kΩ SIG to GPIO (R3/R5/R7/R9), "
        "1.8 kΩ GPIO to GND (R4/R6/R8/R10); 5.1 V echo -> 3.28 V.",
        "   GPIO5 is a strapping pin; its divider pulls it low at reset, which only changes SDIO-slave timing (unused) and does not affect boot.",
        "• Two 5.1 V wire pairs from the step-down: J9 feeds the servo (and C1), J14 feeds the PINGs. "
        "Splitting them is what keeps the 5 V and GND traces from crossing on one layer.",
        f"• Wire links: {w1}. A bent 0.6 mm wire or a 0 Ω resistor on the component side, soldered from below. "
        "U2 and U3 GND pins 2 and 8 are joined inside each module.",
        "• Sensor 3V3 / GND / 5 V traces are 0.4 mm (tens of mA) and pass between 2.54 mm pads with about 0.2 mm clearance: "
        "fine for a board maker, too tight for home etching.",
        "• R1, R2 (10 kΩ, EN to 3V3) lie under the drivers and keep them off while the ESP32 boots. "
        "C1 1000 µF / 16 V at the servo, C3a/C3b 100 µF / 35 V at each driver's VS.",
        "• J15 is wired in parallel with J12 (motor 1). To run both motors from U2 alone, leave U3 out and plug motor 2 into J15 "
        "(U2 then carries both motors' current: set its Vref for the total, about 2 A RMS at most).",
        "• Concept only: redraw in KiCad, check every footprint against the real parts "
        "(the ESP32 row spacing especially), and run DRC before ordering.",
    ],
    [(BOT, "bottom copper (the only layer)"), ("jumper", "wire link on the component side")],
)
svg2 = render(
    b2,
    "ELEC 491 car: two-layer board with sensors (concept layout)",
    [
        "Top view. Blue = top copper, orange = bottom copper, grey dots = vias. Routed on a 0.635 mm grid with no crossings on either layer and no jumpers.",
        f"DOIT ESP32 DevKit V1 30-pin (rows 25.4 mm apart), two TMC2209 StepSticks. "
        f"{mm(b2.W):.0f} × {mm(b2.H):.0f} mm (fits the cheapest 100 × 100 mm price tier), 1 grid square = 10 mm.",
    ],
    [
        "• Pins match the current config.h: servo GPIO13, STEP 25, DIR 26, EN 27, shared by both drivers. "
        "New: I²C bus 0 (J5 MPU9250, J6 AS5600 #1) SDA 21, SCL 22; I²C bus 1 (J7 AS5600 #2) SDA 32, SCL 33.",
        "• PING))): front GPIO4, rear 16, left 17, right 14, each through a divider: 1 kΩ from SIG to the GPIO "
        "(R2/R4/R6/R8), 1.8 kΩ from the GPIO to GND (R3/R5/R7/R9),",
        "   so the 5.1 V echo reaches the ESP32 as 3.28 V. One 5.1 V input (J9) feeds the servo, C1 and the PINGs.",
        "• The KiCad board fills both layers with GND, tied together by stitching vias. "
        "U2 and U3 GND pins 2 and 8 are joined inside each module.",
        "• R1 (10 kΩ, EN to 3V3) lies under U2 and keeps both drivers off while the ESP32 boots. "
        "C1 1000 µF / 16 V at the servo, C3a/C3b 100 µF / 35 V at each driver's VS.",
        "• J15 is wired in parallel with J12 (motor 1). To run both motors from U2 alone, leave U3 out and plug motor 2 into J15 "
        "(U2 then carries both motors' current: set its Vref for the total, about 2 A RMS at most).",
        "• Concept only: redraw in KiCad, check every footprint against the real parts "
        "(the ESP32 row spacing especially), and run DRC before ordering.",
    ],
    [(BOT, "bottom copper"), (TOP, "top copper"), ("via", "via")],
)
open(OUT + "esp32_pcb_1layer.svg", "w").write(svg1)
open(OUT + "esp32_pcb_2layer.svg", "w").write(svg2)
print(topng(svg1, "final_1L"), topng(svg2, "final_2L"))

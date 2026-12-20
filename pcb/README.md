# ESP32 motor + sensor board (KiCad 10)

Two-layer board, 99 × 99 mm. Open `elec491_board.kicad_pro` in KiCad.

| File | What it is |
|---|---|
| `elec491_board.kicad_sch` | Schematic. Each pin carries a net label; the modules are drawn as plain pin rows |
| `elec491_board.kicad_pcb` | Placed and routed board, GND pour on both layers tied together by stitching vias, antenna keep-out under the ESP32 |
| `elec491.kicad_sym`, `elec491.pretty/` | Project library: ESP32 DevKit V1 (30 pin), TMC2209 StepStick sockets (plus an unused BSS138 level-shifter socket from the first revision) |
| `tools/` | Scripts that generated all of the above (see below) |
| `docs/` | 3D renders (top, bottom), 2D layer views (`layout_*.png`) and a PDF of the schematic |

Concept drawings of the same layout: [`../esp32_pcb_2layer.svg`](../esp32_pcb_2layer.svg) and the single-layer variant [`../esp32_pcb_1layer.svg`](../esp32_pcb_1layer.svg).
Pinout sheets (every ESP32 pin and connector pin, in board order): [`../esp32_pinout_2layer.svg`](../esp32_pinout_2layer.svg) and [`../esp32_pinout_1layer.svg`](../esp32_pinout_1layer.svg), made by `tools/concept/pinout.py`.
Complete wiring (battery, EMS, step-down, Pi, board internals, every external part): [`../esp32_circuit_2layer.svg`](../esp32_circuit_2layer.svg) and [`../esp32_circuit_1layer.svg`](../esp32_circuit_1layer.svg), made by `tools/concept/circuit.py`.

## Status

Checked with `kicad-cli` (KiCad 10.0.9):

- DRC: 0 errors, 0 unconnected items. Warnings left: silkscreen text overlaps, and the screw terminals overhanging the board edge (on purpose: the wire entries face outward).
- ERC: 0 errors.
- Schematic ↔ board parity: no differences.
- If KiCad says the stock libraries (`Connector_Generic`, `Device`, …) are missing from the library table, accept its offer to set up the default global tables.

Before ordering:

1. ~~Measure the modules.~~ Checked on a breadboard: the ESP32 DevKit V1 sits in rows b and j (25.4 mm apart) and the TMC2209 in d and g (12.7 mm), as the footprints assume. Recheck if you buy a different ESP32 board.
2. **Tidy the silkscreen** where text overlaps, then run DRC again.

## Pins (match `Android Program/esp32/carlink_esp32/config.h`)

| ESP32 | Net | Goes to |
|---|---|---|
| GPIO13 | SERVO | J8 servo |
| GPIO25 / 26 / 27 | STEP / DIR / EN | both TMC2209 (U2, U3); R1 pulls EN high, so both drivers stay off while the ESP32 boots |
| GPIO21 / 22 | SDA0 / SCL0 | J5 MPU9250, J6 AS5600 #1 |
| GPIO32 / 33 | SDA1 / SCL1 | J7 AS5600 #2 (the AS5600 has a fixed I²C address, so it gets its own bus) |
| GPIO4 / 16 / 17 / 14 | P1L … P4L | divider → J1 front / J2 rear / J3 left / J4 right PING))) |

**PING))) dividers.** The PING uses one SIG wire both ways at 5 V, and ESP32 pins only tolerate about 3.6 V. Each sensor gets 1 kΩ from SIG to the GPIO (R2, R4, R6, R8) and 1.8 kΩ from the GPIO to GND (R3, R5, R7, R9). The 5.1 V echo arrives as 3.28 V, which reads as a clean HIGH (threshold about 2.5 V). The 3.3 V trigger passes through the 1 kΩ, which also limits the current if both sides drive the wire at once. Net PnH is the sensor side, PnL the ESP32 side.

**One driver for both motors (optional).** J15 sits beside J12 and is wired in parallel with it (motor 1 outputs of U2). To run both motors from one driver, leave U3 out of its socket, plug motor 2 into J15 instead of J13, and leave J11 unconnected. U2 then carries the current of both motors: set its Vref for the total, and keep it within the module's rating (about 2 A RMS for most TMC2209 boards). If motor 2 turns the wrong way, swap one coil pair in its plug (A1↔A2).

Power inputs: J9 5.1 V from the step-down (servo, C1, PINGs), J10 / J11 VS from the EMS (one pair per driver, with C3 / C4).
Motor ground (PGND1/2) returns through J10/J11. It joins logic GND inside each TMC2209 module (pins 10 and 16).

Ground: both copper layers are filled with GND. `tools/stitch_gnd.py` places vias (0.6 / 0.3 mm) so every piece of either pour reaches a GND pad, plus about one every 12 mm. Copper pieces it can't reach (thin strips between the motor traces) are left out of the fill.

## Regenerating

The board came out of a small grid router (`tools/concept/`), which also drew the SVGs. **Once you edit the board or schematic in KiCad, stop using these scripts: they overwrite both files.**

```bash
# 1. route the concept layout (needs numpy: the Pi venv has it)
cd tools/concept && "../../../Android Program/pi/.venv/bin/python" run.py 2L 120 && "../../../Android Program/pi/.venv/bin/python" export.py
# 2. libraries, board, schematic (KiCad's own Python)
cd ../.. && python3 tools/make_libs.py
KPY=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3
$KPY tools/build_pcb.py && $KPY tools/build_sch.py && $KPY tools/stitch_gnd.py
# 3. checks
kicad-cli pcb drc --schematic-parity elec491_board.kicad_pcb && kicad-cli sch erc elec491_board.kicad_sch
```

## Ordering (`fab/`)

`tools/make_fab.py` (KiCad's Python) writes everything the board maker asks for:

| File | For |
|---|---|
| `fab/elec491_gerber.zip` | PCB production: copper, mask and silkscreen for both sides, outline, Excellon drill file |
| `fab/elec491_BOM.csv` | Assembly service: what to solder at each position |
| `fab/elec491_PickPlace.csv` | Assembly service: part centres in mm from the board's bottom-left corner (Y up), rotation, side |
| `fab/gerber/` | The unzipped files, plus a drill map PDF for checking |

Every part is through-hole, so there is **no solder paste layer and no stencil**. The module sockets (U1, U2, U3) are female headers. The BOM lists them as such, and the ESP32 and TMC2209 modules plug in afterwards. Rotation conventions differ between assembly houses, so check the placement preview they show before you confirm the order.

Rerun after any board change:

```bash
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 tools/make_fab.py
```

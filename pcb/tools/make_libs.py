"""Write the project's own footprints (elec491.pretty) and symbols (elec491.kicad_sym)
for the three socketed modules: ESP32 DevKit V1 (30 pin), TMC2209 StepStick and the
4-channel BSS138 level shifter. Run with any Python 3:  python3 tools/make_libs.py
"""
import os
import uuid

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
P = 2.54

ESP_L = ["EN", "VP", "VN", "D34", "D35", "D32", "D33", "D25", "D26", "D27", "D14", "D12", "D13", "GND", "VIN"]
ESP_R = ["D23", "D22", "TX0", "RX0", "D21", "D19", "D18", "D5", "TX2", "RX2", "D4", "D2", "D15", "GND", "3V3"]
ESP_GPIO = {"VP": "GPIO36", "VN": "GPIO39", "TX0": "GPIO1", "RX0": "GPIO3", "TX2": "GPIO17", "RX2": "GPIO16"}
TMC_SIG = ["EN", "MS1", "MS2", "RX", "TX", "CLK", "STEP", "DIR"]
TMC_PWR = ["VS", "GND", "A2", "A1", "B1", "B2", "VIO", "GND"]
LS_LV = ["LV1", "LV2", "LV", "GND", "LV3", "LV4"]
LS_HV = ["HV1", "HV2", "HV", "GND", "HV3", "HV4"]

# name, columns [(x, pins)], body box (x0, y0, x1, y1) relative to pad 1, description, extra silk/fab
MODULES = [
    ("ESP32_DevKitV1_30pin_Socket", [(0, ESP_L), (25.4, ESP_R)], (-1.9, -12.1, 27.3, 38.1),
     "DOIT ESP32 DevKit V1, 30 pins, two 1x15 female headers 25.4 mm apart; antenna end at the top",
     ("antenna", (-1.9, -12.1, 27.3, -1.3))),
    ("TMC2209_StepStick_Socket", [(0, TMC_SIG), (12.7, TMC_PWR)], (-1.3, -1.9, 14.0, 19.7),
     "BigTreeTech TMC2209 V1.3 StepStick, two 1x8 female headers 12.7 mm apart", None),
    ("LevelShifter_BSS138_4ch_Socket", [(0, LS_LV), (12.7, LS_HV)], (-1.3, -1.9, 14.0, 14.6),
     "4-channel BSS138 logic level converter (LV / HV rows), two 1x6 female headers 12.7 mm apart: check your module", None),
]


def uid():
    return str(uuid.uuid4())


def footprint(name, cols, box, descr, extra):
    x0, y0, x1, y1 = box
    out = [f'(footprint "{name}"', '\t(version 20240108)', '\t(generator "elec491_make_libs")', '\t(layer "F.Cu")',
           f'\t(descr "{descr}")', '\t(attr through_hole)',
           f'\t(property "Reference" "REF**" (at {(x0 + x1) / 2:.2f} {y0 - 1.5:.2f} 0) (layer "F.SilkS") (uuid "{uid()}") '
           '(effects (font (size 1 1) (thickness 0.15))))',
           f'\t(property "Value" "{name}" (at {(x0 + x1) / 2:.2f} {y1 + 1.5:.2f} 0) (layer "F.Fab") (uuid "{uid()}") '
           '(effects (font (size 1 1) (thickness 0.15))))']
    for lay, w, g in (("F.SilkS", 0.12, 0.11), ("F.Fab", 0.1, 0.0)):
        out.append(f'\t(fp_rect (start {x0 - g:.2f} {y0 - g:.2f}) (end {x1 + g:.2f} {y1 + g:.2f}) '
                   f'(stroke (width {w}) (type solid)) (fill none) (layer "{lay}") (uuid "{uid()}"))')
    # Courtyard: only the two female header rows. The module sits ~8.5 mm above the board on
    # its sockets, so low parts (R1 lying flat) may go underneath, between the rows.
    for cx, pins in cols:
        out.append(f'\t(fp_rect (start {cx - 1.52:.2f} {-1.52:.2f}) (end {cx + 1.52:.2f} {(len(pins) - 1) * P + 1.52:.2f}) '
                   f'(stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd") (uuid "{uid()}"))')
    if extra:
        label, (ax0, ay0, ax1, ay1) = extra
        out.append(f'\t(fp_rect (start {ax0:.2f} {ay0:.2f}) (end {ax1:.2f} {ay1:.2f}) (stroke (width 0.1) (type dash)) '
                   f'(fill none) (layer "F.Fab") (uuid "{uid()}"))')
        out.append(f'\t(fp_text user "{label}: no copper" (at {(ax0 + ax1) / 2:.2f} {(ay0 + ay1) / 2:.2f} 0) (layer "F.Fab") '
                   f'(uuid "{uid()}") (effects (font (size 1 1) (thickness 0.15))))')
    n = 0
    for cx, pins in cols:
        for i, nm in enumerate(pins):
            n += 1
            shape = "rect" if n == 1 else "circle"
            out.append(f'\t(pad "{n}" thru_hole {shape} (at {cx:.2f} {i * P:.2f}) (size 1.7 1.7) (drill 1.0) '
                       f'(layers "*.Cu" "*.Mask") (remove_unused_layers no) (pinfunction "{nm}") (pintype "passive") (uuid "{uid()}"))')
            # pin name on the fab layer, inside the body
            dx = 1.6 if cx == 0 else -1.6
            just = "left" if cx == 0 else "right"
            out.append(f'\t(fp_text user "{nm}" (at {cx + dx:.2f} {i * P:.2f} 0) (layer "F.Fab") (uuid "{uid()}") '
                       f'(effects (font (size 0.8 0.8) (thickness 0.12)) (justify {just})))')
    out.append(')')
    return "\n".join(out) + "\n"


def symbol(name, cols, ref, descr, fp, pin_names=None):
    """Two pin columns: left pins point left, right pins point right."""
    left, right = cols[0][1], cols[1][1]
    rows = max(len(left), len(right))
    h = rows * P
    w = 30.48 if name.startswith("ESP32") else 12.7
    top = h / 2
    lines = [f'\t(symbol "{name}"', '\t\t(exclude_from_sim no) (in_bom yes) (on_board yes)',
             f'\t\t(property "Reference" "{ref}" (at 0 {top + 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
             f'\t\t(property "Value" "{name}" (at 0 {-top - 2.54:.2f} 0) (effects (font (size 1.27 1.27))))',
             f'\t\t(property "Footprint" "elec491:{fp}" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))',
             '\t\t(property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))',
             f'\t\t(property "Description" "{descr}" (at 0 0 0) (effects (font (size 1.27 1.27)) (hide yes)))',
             f'\t\t(symbol "{name}_0_1"',
             f'\t\t\t(rectangle (start {-w / 2:.2f} {top:.2f}) (end {w / 2:.2f} {-top:.2f}) (stroke (width 0.254) (type default)) (fill (type background)))',
             '\t\t)', f'\t\t(symbol "{name}_1_1"']
    n = 0
    for side, pins in (("L", left), ("R", right)):
        for i, nm in enumerate(pins):
            n += 1
            y = top - P / 2 - i * P
            label = (pin_names or {}).get(nm, nm)
            if side == "L":
                lines.append(f'\t\t\t(pin passive line (at {-w / 2 - 2.54:.2f} {y:.2f} 0) (length 2.54) '
                             f'(name "{label}" (effects (font (size 1.27 1.27)))) (number "{n}" (effects (font (size 1.27 1.27)))))')
            else:
                lines.append(f'\t\t\t(pin passive line (at {w / 2 + 2.54:.2f} {y:.2f} 180) (length 2.54) '
                             f'(name "{label}" (effects (font (size 1.27 1.27)))) (number "{n}" (effects (font (size 1.27 1.27)))))')
    lines += ['\t\t)', '\t\t(embedded_fonts no)', '\t)']
    return "\n".join(lines) + "\n"


def main():
    for name, cols, box, descr, extra in MODULES:
        with open(os.path.join(PRJ, "elec491.pretty", name + ".kicad_mod"), "w") as f:
            f.write(footprint(name, cols, box, descr, extra))
    syms = [
        symbol("ESP32_DevKitV1_30pin", MODULES[0][1], "U", MODULES[0][3], MODULES[0][0],
               {k: f"{k}/{v}" for k, v in ESP_GPIO.items()}),
        symbol("TMC2209_StepStick", MODULES[1][1], "U", MODULES[1][3], MODULES[1][0]),
        symbol("LevelShifter_BSS138_4ch", MODULES[2][1], "U", MODULES[2][3], MODULES[2][0]),
    ]
    with open(os.path.join(PRJ, "elec491.kicad_sym"), "w") as f:
        f.write('(kicad_symbol_lib\n\t(version 20241209)\n\t(generator "elec491_make_libs")\n\t(generator_version "10.0")\n')
        f.write("".join(syms))
        f.write(")\n")
    with open(os.path.join(PRJ, "fp-lib-table"), "w") as f:
        f.write('(fp_lib_table\n\t(version 7)\n\t(lib (name "elec491")(type "KiCad")(uri "${KIPRJMOD}/elec491.pretty")'
                '(options "")(descr "ELEC 491 car: module sockets"))\n)\n')
    with open(os.path.join(PRJ, "sym-lib-table"), "w") as f:
        f.write('(sym_lib_table\n\t(version 7)\n\t(lib (name "elec491")(type "KiCad")(uri "${KIPRJMOD}/elec491.kicad_sym")'
                '(options "")(descr "ELEC 491 car: modules"))\n)\n')
    print("libraries written")


if __name__ == "__main__":
    main()

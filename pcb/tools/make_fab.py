"""Fabrication outputs for the board maker, in pcb/fab/:

  gerber/                 Gerbers (copper, mask, silk, outline) + Excellon drill file
  elec491_gerber.zip      the same, zipped: upload this for PCB production
  elec491_BOM.csv         bill of materials (for the assembly service)
  elec491_PickPlace.csv   component positions (for the assembly service)

Every part on this board is through-hole, so there is no solder paste and no stencil.
Run with KiCad's Python, after the board is final.
"""
import csv
import os
import shutil
import subprocess
import sys
import zipfile

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PRJ = os.path.dirname(HERE)
# optional arguments: board file (outputs go to fab/ beside it), prefix of the output names
PCB = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else os.path.join(PRJ, "elec491_board.kicad_pcb")
OUT = os.path.join(os.path.dirname(PCB), "fab")
PREFIX = sys.argv[2] if len(sys.argv) > 2 else "elec491"
CLI = "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"
LAYERS = "F.Cu,B.Cu,F.Mask,B.Mask,F.SilkS,B.SilkS,Edge.Cuts"

# what to actually buy and solder for each footprint (modules themselves are not soldered)
PART = {
    "ESP32_DevKitV1_30pin_Socket": ("Socket for ESP32 DevKit V1: 2 x female header 1x15, 2.54 mm (rows 25.4 mm apart). "
                                    "ESP32 module not soldered", 2),
    "TMC2209_StepStick_Socket": ("Socket for TMC2209 StepStick: 2 x female header 1x8, 2.54 mm (rows 12.7 mm apart). "
                                 "Driver module not soldered", 2),
    "PinHeader_1x03_P2.54mm_Vertical": ("Male pin header 1x3, 2.54 mm, straight", 1),
    "PinHeader_1x04_P2.54mm_Vertical": ("Male pin header 1x4, 2.54 mm, straight", 1),
    "TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal": (
        "Screw terminal 2-pin, 5.08 mm pitch (Phoenix MKDS 1,5/2-5,08 or equivalent)", 1),
    "R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal": ("Resistor, axial, 1/4 W, 1 %, THT, 7.62 mm lead spacing", 1),
    "CP_Radial_D10.0mm_P5.00mm": ("Electrolytic capacitor, radial, D10 mm, 5.0 mm lead spacing", 1),
    "CP_Radial_D6.3mm_P2.50mm": ("Electrolytic capacitor, radial, D6.3 mm, 2.5 mm lead spacing", 1),
}


def natural(ref):
    head = ref.rstrip("0123456789")
    return head, int(ref[len(head):] or 0)


def run(*args):
    r = subprocess.run([CLI, *args], capture_output=True, text=True)
    if r.returncode:
        raise SystemExit(r.stdout + r.stderr)


def main():
    if os.path.isdir(OUT):
        shutil.rmtree(OUT)
    gdir = os.path.join(OUT, "gerber")
    os.makedirs(gdir)
    run("pcb", "export", "gerbers", "--layers", LAYERS, "--check-zones", "--subtract-soldermask",
        "-o", gdir + "/", PCB)
    run("pcb", "export", "drill", "--format", "excellon", "--excellon-units", "mm",
        "--generate-map", "--map-format", "pdf", "-o", gdir + "/", PCB)
    with zipfile.ZipFile(os.path.join(OUT, PREFIX + "_gerber.zip"), "w", zipfile.ZIP_DEFLATED) as z:
        for f in sorted(os.listdir(gdir)):
            if not f.endswith(".pdf"):          # drill map is for people, not for the fab
                z.write(os.path.join(gdir, f), f)

    board = pcbnew.LoadBoard(PCB)
    edge = board.GetBoardEdgesBoundingBox()
    x0, y1 = edge.GetLeft(), edge.GetBottom()        # origin = bottom-left corner of the board, Y up
    to_mm = pcbnew.ToMM

    fps = sorted(board.GetFootprints(), key=lambda f: natural(f.GetReference()))
    groups = {}
    with open(os.path.join(OUT, PREFIX + "_PickPlace.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Value", "Footprint", "Mid X (mm)", "Mid Y (mm)", "Rotation", "Layer"])
        for fp in fps:
            name = fp.GetFPID().GetLibItemName().wx_str()
            if name not in PART:               # mounting holes
                continue
            ref, val = fp.GetReference(), fp.GetValue()
            # centre of the pads = centre of the part as placed
            bb = pcbnew.BOX2I()
            for p in fp.Pads():
                bb.Merge(p.GetBoundingBox())
            c = bb.GetCenter()
            w.writerow([ref, val, name, f"{to_mm(c.x - x0):.3f}", f"{to_mm(y1 - c.y):.3f}",
                        f"{fp.GetOrientationDegrees() % 360:.0f}", "Top" if not fp.IsFlipped() else "Bottom"])
            groups.setdefault((val, name), []).append(ref)

    with open(os.path.join(OUT, PREFIX + "_BOM.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Qty", "Parts to solder", "Value", "Description", "Footprint", "Mount"])
        for (val, name), refs in sorted(groups.items(), key=lambda kv: natural(kv[1][0])):
            desc, per = PART[name]
            w.writerow([",".join(refs), len(refs), len(refs) * per, val, desc, name, "THT"])
    print("written:", sorted(os.listdir(OUT)), "gerber files:", sorted(os.listdir(gdir)))


if __name__ == "__main__":
    main()

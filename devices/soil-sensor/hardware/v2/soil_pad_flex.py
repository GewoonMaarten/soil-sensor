#!/usr/bin/env python3
"""Parameterize the flex soil-probe layout (soil_probe_oop.kicad_pcb).

Edit PARAMS and re-run — idempotent:

    python3 soil_pad_flex.py --check   # preview geometry, no write
    python3 soil_pad_flex.py           # apply to the .kicad_pcb

Board outline follows the pot profile: POT_MAIN_H main (sensing) area,
POT_LIP_H lip (no outward step), POT_UPPER_H upper area, then the connector
head. Pads: CIN3 is the MAIN electrode — exactly POT_MAIN_H - MARGIN tall,
bottom-aligned with the back shield plane; CIN1 is the short pad at the
bottom tip; CIN2 sits in the upper area. (CIN1 and CIN3 were swapped vs the
original script for better layout — pad 1 carries /CIN3, pad 3 carries
/CIN1.)

Notes:
- The SoilPad footprint origin (U1) is read from the .kicad_pcb, not
  hardcoded — move it in the GUI and the script follows.
- Test points are NOT managed here (no TP footprint on the current board);
  add/move them in the GUI.
- Parsing is line/tab based (KiCad s-expr at fixed indentation), not a full
  s-expression parser. The helpers below centralize the block-boundary
  primitives so the format assumptions live in one place.
"""

import re
import sys
import uuid
from collections import Counter
from pathlib import Path

PCB = Path(__file__).with_name("soil_probe_oop.kicad_pcb")

PARAMS = {
    # --- pot profile (drives board outline) ---
    "POT_MAIN_H": 80.0,     # main pot area height (mm) — sensing zone, 8 cm
    "POT_LIP_H": 3.0,       # lip height (mm) — no outward step
    "POT_UPPER_H": 23.0,    # upper pot area height above the lip (mm)
    # --- sense electrodes (front, F.Cu) ---
    "SENSE_W": 4.2,         # electrode width (mm)
    "MARGIN": 2.0,          # fab edge clearance at each end of the main electrode (mm)
    "SHORT_PAD_LEN": 14.0,  # CIN2 / CIN1-at-tip pad length (mm)
    "SENSE_X": 3.5,         # sense pad x offset from footprint origin (mm)
    "PAD_TOP_MARGIN": 1.0,  # fab margin: shield top = upper-area top + this (mm)
    "PAD_BOTTOM_MARGIN": 2.0,  # fab margin: shield bottom = board bottom - this (mm)
    # --- shields ---
    "GAP": 1.7,             # electrode-to-shield gap (TIDA: 1/4..1/2 of SENSE_W)
    "SHLD_FRONT_W": 4.2,
    "SHLD_BACK_W": 4.6,
    "SHLD1_W": 6.0,
    # --- board outline (absolute mm) ---
    "BOARD_W": 25.0,
    "BOARD_CX": 143.5,
    "BOARD_BOTTOM": 160.0,
    "HEAD_W": 15.0,
    "HEAD_H": 13.868,
}

# Markers that end a top-level block in the .kicad_pcb (1-tab indent).
TOP_LEVEL_MARKERS = ('\n\t(footprint ', '\n\t(gr_', '\n\t(segment',
                     '\n\t(via', '\n\t(zone')

FC, BC = '"F.Cu"', '"B.Cu"'


def fmt(v):
    return f"{v:g}"


def block_end(txt, start):
    """End offset of the top-level block starting at `start`."""
    j = len(txt)
    for marker in TOP_LEVEL_MARKERS:
        k = txt.find(marker, start + 1)
        if k > 0:
            j = min(j, k)
    return j


def read_u1_origin(txt):
    """(x, y) of the SoilPad_OOP footprint in absolute mm."""
    i = txt.find('footprint "Soil_Sensor:SoilPad_OOP"')
    if i < 0:
        raise ValueError("SoilPad_OOP footprint not found")
    m = re.search(r'\(at ([\-0-9.]+) ([\-0-9.]+)', txt[i:i + 200])
    if not m:
        raise ValueError("SoilPad_OOP has no (at x y)")
    return float(m.group(1)), float(m.group(2))


def validate_params(p):
    if not 0 < p["MARGIN"] < p["POT_MAIN_H"]:
        raise ValueError(f"MARGIN ({p['MARGIN']}) must be in (0, POT_MAIN_H={p['POT_MAIN_H']})")
    lo, hi = p["SENSE_W"] / 4, p["SENSE_W"] / 2
    if not lo <= p["GAP"] <= hi:
        raise ValueError(f"GAP ({p['GAP']}) outside TIDA range {lo:.2f}..{hi:.2f}")
    if p["SHORT_PAD_LEN"] >= p["POT_MAIN_H"]:
        raise ValueError("SHORT_PAD_LEN must be smaller than POT_MAIN_H")


def geometry(p, u1_y):
    """Derived layout. y values for pads/shields are RELATIVE to the U1
    footprint origin (u1_y); board coords are absolute."""
    x0 = p["BOARD_CX"] - p["BOARD_W"] / 2
    x1 = p["BOARD_CX"] + p["BOARD_W"] / 2
    bot = p["BOARD_BOTTOM"]
    y_main = bot - p["POT_MAIN_H"]            # top of main area
    y_lip = y_main - p["POT_LIP_H"]            # top of lip
    y_upper = y_lip - p["POT_UPPER_H"]         # top of upper area = head bottom
    head_top = y_upper - p["HEAD_H"]
    # shields: full pot profile height, inset by the fab margins
    shld_top = y_upper + p["PAD_TOP_MARGIN"]
    shld_bot = bot - p["PAD_BOTTOM_MARGIN"]
    shld_len = shld_bot - shld_top
    # MAIN electrode (CIN3): POT_MAIN_H - MARGIN tall, bottom-aligned with the
    # back shield plane. Its front SHLD2 flank is generated from the SAME
    # (cy, sense_len) as the electrode, so the two are always exactly the same
    # size and position (OoP symmetry requirement).
    sense_len = p["POT_MAIN_H"] - p["MARGIN"]
    cy = (shld_bot - sense_len / 2) - u1_y
    # CIN1: short pad at the bottom tip, bottom edge = shld_bot
    cin1_y = (shld_bot - p["SHORT_PAD_LEN"] / 2) - u1_y
    # CIN2: centered in the upper area
    cin2_y = (y_upper + p["POT_UPPER_H"] / 2) - u1_y
    shld_x = p["SENSE_X"] + p["SENSE_W"] / 2 + p["GAP"] + p["SHLD_FRONT_W"] / 2
    return {
        "x0": x0, "x1": x1, "cx": p["BOARD_CX"], "bot": bot,
        "y_main": y_main, "y_lip": y_lip, "y_upper": y_upper, "head_top": head_top,
        "hx0": p["BOARD_CX"] - p["HEAD_W"] / 2, "hx1": p["BOARD_CX"] + p["HEAD_W"] / 2,
        "shld_x": shld_x, "cy": cy, "cin2_y": cin2_y, "cin1_y": cin1_y,
        "shld_cy": (shld_top + shld_bot) / 2 - u1_y, "shld_len": shld_len,
        "sense_len": sense_len,
        "gap": p["GAP"],
        "adhesive_top": y_upper + 1, "adhesive_bot": bot - 1,
    }


def edge_lines(g):
    edges = [  # flat bottom edge (no pointed tip)
        (g["hx0"], g["head_top"], g["hx0"], g["y_upper"]),
        (g["hx0"], g["y_upper"], g["x0"], g["y_upper"]),
        (g["x0"], g["y_upper"], g["x0"], g["bot"]),
        (g["x0"], g["bot"], g["x1"], g["bot"]),
        (g["x1"], g["bot"], g["x1"], g["y_upper"]),
        (g["x1"], g["y_upper"], g["hx1"], g["y_upper"]),
        (g["hx1"], g["y_upper"], g["hx1"], g["head_top"]),
        (g["hx1"], g["head_top"], g["hx0"], g["head_top"]),
    ]
    return "".join(
        f'\t(gr_line\n\t\t(start {fmt(a)} {fmt(b)})\n\t\t(end {fmt(c)} {fmt(d)})\n'
        f'\t\t(stroke (width 0.1) (type solid))\n\t\t(fill no)\n\t\t(layer "Edge.Cuts")\n'
        f'\t\t(uuid "{uuid.uuid4()}")\n\t)\n'
        for a, b, c, d in edges)


def pad(num, x, y, w, h, layers, net, pin):
    return (f'\t\t(pad "{num}" smd rect\n'
            f'\t\t\t(at {fmt(x)} {fmt(y)})\n'
            f'\t\t\t(size {fmt(w)} {fmt(h)})\n'
            f'\t\t\t(layers {layers})\n'
            f'\t\t\t(net "{net}")\n'
            f'\t\t\t(pinfunction "{pin}")\n'
            f'\t\t\t(pintype "input")\n\t\t\t(uuid "{uuid.uuid4()}")\n\t\t)\n')


def soilpad_pads(p, g):
    """The 10 SoilPad_OOP pads. Pad 1 = /CIN3 (main), pad 3 = /CIN1 (tip),
    pad 2 = /CIN2 (upper); pads 5/6 = shields."""
    sx, xx, cy = p["SENSE_X"], g["shld_x"], g["cy"]
    slen, shlen, shcy = g["sense_len"], g["shld_len"], g["shld_cy"]
    return (
        pad("1", -sx, cy, p["SENSE_W"], slen, FC, "/CIN3", "SENSE3")
        + pad("2", sx, g["cin2_y"], p["SENSE_W"], p["SHORT_PAD_LEN"], FC, "/CIN2", "SENSE2")
        + pad("3", sx, g["cin1_y"], p["SENSE_W"], p["SHORT_PAD_LEN"], FC, "/CIN1", "SENSE1")
        + pad("5", -sx, shcy, p["SHLD1_W"], shlen, BC, "/SHLD1", "SHLD1_5")
        + pad("5", sx, shcy, p["SHLD1_W"], shlen, BC, "/SHLD1", "SHLD1_5")
        + pad("6", -xx, shcy, p["SHLD_BACK_W"], shlen, BC, "Net-(U1-SHLD2)", "SHLD2_6")
        + pad("6", xx, shcy, p["SHLD_BACK_W"], shlen, BC, "Net-(U1-SHLD2)", "SHLD2_6")
        + pad("6", -xx, cy, p["SHLD_FRONT_W"], slen, FC, "Net-(U1-SHLD2)", "SHLD2_6")
        + pad("6", xx, g["cin2_y"], p["SHLD_FRONT_W"], p["SHORT_PAD_LEN"], FC, "Net-(U1-SHLD2)", "SHLD2_6")
        + pad("6", xx, g["cin1_y"], p["SHLD_FRONT_W"], p["SHORT_PAD_LEN"], FC, "Net-(U1-SHLD2)", "SHLD2_6")
    )


def strip_pads(seg):
    """Remove all '\t\t(pad ...)' blocks from a footprint segment."""
    out, skipping = [], False
    for ln in seg.split("\n"):
        if ln.startswith('\t\t(pad "'):
            skipping = True
            continue
        if skipping and ln == "\t\t)":
            skipping = False
            continue
        if not skipping:
            out.append(ln)
    seg = "\n".join(out)
    if re.search(r'\t\t\(pad "', seg):
        raise ValueError("pad removal failed")
    return seg


def replace_soilpad_pads(txt, p, g):
    i = txt.find('footprint "Soil_Sensor:SoilPad_OOP"')
    if i < 0:
        raise ValueError("SoilPad_OOP footprint not found")
    j = block_end(txt, i)
    seg = strip_pads(txt[i:j])
    pads = soilpad_pads(p, g)
    anchor = "\t\t(embedded_fonts no)"
    pos = seg.rfind(anchor)
    if pos < 0:
        pos = seg.rfind("\n\t)")  # insert before footprint close
        if pos < 0:
            raise ValueError("no insertion anchor in SoilPad block")
        pos += 1
    seg = seg[:pos] + pads + seg[pos:]
    return txt[:i] + seg + txt[j:]


def replace_edge_cuts(txt, g):
    out, pos, done = [], 0, False
    for m in re.finditer(r'\t\(gr_line\n(?:[^\n]*\n)*?\t\)\n', txt):
        block = m.group(0)
        if 'Edge.Cuts' not in block:
            continue
        out.append(txt[pos:m.start()])
        if not done:
            out.append(edge_lines(g))
            done = True
        pos = m.end()
    out.append(txt[pos:])
    if not done:
        raise ValueError("no Edge.Cuts gr_line found")
    return ''.join(out)


def replace_adhesive(txt, g):
    """Create/replace the F.Adhes rect (3M tape outline) covering the
    upper+main area. No-op if the board has no adhesive graphics yet."""
    rect = (f'\t(gr_rect\n\t\t(start {fmt(g["x0"])} {fmt(g["adhesive_top"])})\n'
            f'\t\t(end {fmt(g["x1"])} {fmt(g["adhesive_bot"])})\n'
            f'\t\t(stroke (width 0.1) (type solid))\n\t\t(fill yes)\n\t\t(layer "F.Adhes")\n'
            f'\t\t(uuid "{uuid.uuid4()}")\n\t)\n')
    txt, n = re.subn(
        r'\t\(gr_rect\n\t\t\(start [\d.\-]+ [\d.\-]+\)\n\t\t\(end [\d.\-]+ [\d.\-]+\)[\s\S]*?\(layer "F\.Adhes"\)[\s\S]{0,60}?\n\t\)\n',
        rect, txt)
    if n == 0:
        # no adhesive rect yet: insert before the first gr_text/gr_line
        anchor = txt.find('\t(gr_text')
        if anchor < 0:
            anchor = txt.find('\t(gr_line')
        if anchor < 0:
            raise ValueError("no anchor to insert F.Adhes rect")
        txt = txt[:anchor] + rect + txt[anchor:]
    txt = re.sub(r'\(gr_text "3M TAPE[^"]*"\n\s*\(at [\d.]+ [\d.]+ 0\)',
                 f'(gr_text "3M TAPE: export F.Adhes as pst_3m468.gbr (3M468, TOP / pot side)"\n'
                 f'\t\t(at {fmt(g["cx"])} {fmt(g["adhesive_top"] + 4)} 0)', txt)
    return txt


def apply(p, txt=None):
    if txt is None:
        txt = PCB.read_text()
    validate_params(p)
    _u1_x, u1_y = read_u1_origin(txt)
    g = geometry(p, u1_y)
    txt = replace_soilpad_pads(txt, p, g)
    txt = replace_edge_cuts(txt, g)
    txt = replace_adhesive(txt, g)
    PCB.write_text(txt)
    return g, u1_y


def verify_written(txt):
    i = txt.find('footprint "Soil_Sensor:SoilPad_OOP"')
    if i < 0:
        raise ValueError("SoilPad footprint missing after write")
    j = block_end(txt, i)
    n = len(re.findall(r'\t\t\(pad "', txt[i:j]))
    if n != 10:
        raise ValueError(f"expected 10 SoilPad pads, got {n}")
    fps = Counter(re.findall(r'\(footprint "([^"]+)"', txt))
    # C1/C2 and R1/R2 legitimately appear twice; everything else once
    for fp, cnt in fps.items():
        if fp not in ('Capacitor_SMD:C_0603_1608Metric', 'Resistor_SMD:R_0603_1608Metric') and cnt != 1:
            raise ValueError(f"footprint duplication: {fp} x{cnt}")
    return n, fps


def main(argv):
    txt = PCB.read_text()
    _u1_x, u1_y = read_u1_origin(txt)
    g = geometry(PARAMS, u1_y)
    print(f"pot: main {fmt(PARAMS['POT_MAIN_H'])} + lip {fmt(PARAMS['POT_LIP_H'])} + upper {fmt(PARAMS['POT_UPPER_H'])} mm, no lip step")
    print(f"board: {fmt(PARAMS['BOARD_W'])} mm wide, y {fmt(g['head_top'])}..{fmt(g['bot'])}")
    print(f"main electrode CIN3: {fmt(g['sense_len'])} mm tall (= POT_MAIN_H {fmt(PARAMS['POT_MAIN_H'])} - MARGIN {fmt(PARAMS['MARGIN'])}), "
          f"abs y {fmt(u1_y + g['cy'] - g['sense_len']/2)}..{fmt(u1_y + g['cy'] + g['sense_len']/2)}; "
          f"front SHLD2 flank = same (cy, sense_len); "
          f"back shield abs y {fmt(u1_y + g['shld_cy'] - g['shld_len']/2)}..{fmt(u1_y + g['shld_cy'] + g['shld_len']/2)} "
          f"(bottom-aligned at {fmt(u1_y + g['shld_cy'] + g['shld_len']/2)})")
    print(f"CIN1 (tip) abs y = {fmt(u1_y + g['cin1_y'])}, CIN2 abs y = {fmt(u1_y + g['cin2_y'])} "
          f"(upper area {fmt(g['y_upper'])}..{fmt(g['y_lip'])})")
    print(f"shields: {fmt(g['shld_len'])} mm, gap {fmt(g['gap'])} mm")
    if "--check" in argv:
        return 0
    apply(PARAMS, txt)
    n, fps = verify_written(PCB.read_text())
    print(f"written: {PCB} (SoilPad pads={n}, footprints={dict(fps)})")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

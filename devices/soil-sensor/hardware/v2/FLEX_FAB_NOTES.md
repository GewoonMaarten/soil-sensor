# Flex PCB fab notes — JLCPCB order

Order as **2-layer FPC (flex PCB)** on JLCPCB: https://jlcpcb.com/capabilities/flex-pcb-capabilities

JLCPCB reads the 3M tape layer from the **gerber file name** (see
"FPC Stiffener Materials & EMI: Layer Naming Guide"). The tape outline is drawn
in `soil_probe_oop.kicad_pcb` on the `F.Adhes` layer; when exporting gerbers,
**rename that file as below** before upload. No stiffener is used.

## Stackup (as set in `soil_probe_oop.kicad_pcb`)

| Layer | Material | Thickness |
|---|---|---|
| F.Cu | copper | 0.018 mm (0.5 oz) |
| coverlay (F.Mask) | polyimide | ~0.02 mm |
| core | **polyimide** | 0.05 mm |
| B.Cu | copper | 0.018 mm (0.5 oz) |
| coverlay (B.Mask) | polyimide | ~0.02 mm |

Total ≈ 0.12 mm. No solder mask — use **coverlay** (JLCPCB default for flex). Surface finish: ENIG.

## Stiffener: none

No FR4/PI/steel stiffener is used — the board is pure flex. The 3M tape on the
probe area doubles as the mounting bond to the pot. (Note: the J1 pin header
on the flex head is then not mechanically supported; handle the connector
gently, or solder wires directly instead of plugging/unplugging.)

## 3M tape → gerber file `pst_3m468.gbr`

- Outline drawn on `F.Adhes`: filled rectangle (129, 72) → (158, 148) — the
  whole probe/sense area. Head area (y < 72) stays tape-free.
- **3M468 transfer tape, TOP side (F.Cu, the pot/sense side)**, 0.13 mm.
  Picked for maximum adhesion in the humid pot environment; the electrodes
  sense through coverlay + tape + pot wall. If you prefer a thinner bond line,
  use `pst_3m9077.gbr` (3M9077, 0.05 mm) instead.
- Export steps: gerber of `F.Adhes` → rename to **`pst_3m468.gbr`**.
- Order form: Stiffener = **3M Tape**, model **3M468**. No pull tab.

## Test points (debugging)

Row of 1.8 mm pads at y = 70 mm on F.Cu (upper area, tape-free, x 132.5–154.9):

`+3.3V, GND, SDA, SCL, CIN1, CIN2, CIN3, SHLD1, SHLD2` (left → right)

Scope/logic-analyzer points for I2C traffic, raw FDC1004 channel nets and the
shield drive during development.

## Electrode layout changes vs rigid v2

- Board outline follows the **pot profile** (params `POT_MAIN_H`,
  `POT_LIP_H`, `POT_UPPER_H` in `soil_pad_flex.py`): 80 mm main sensing area,
  3 mm lip (no outward step), 23 mm upper area — all 25 mm wide — then the
  connector head. Total height 160 mm incl. pointed tip.
- Shields (SHLD1 back, SHLD2 flanks) = **103 mm tall**, equal to the full pot
  profile (80+3+23 = 106 mm) minus fab edge margins (`PAD_TOP_MARGIN` 1 mm,
  `PAD_BOTTOM_MARGIN` 2 mm); abs y 55–158. The front SHLD2 flank of CIN1 is
  the exact same size (full 103 mm shield height).
  CIN1 = 4.2×**82 mm** = `POT_MAIN_H` (80) + `CIN1_SHIELD_MARGIN` (2),
  bottom-inset from the shield bottom by the same margin (abs y 74–156).
  The **front SHLD2 flank of CIN1 is the exact same size as CIN1**
  (4.2×82 mm, abs y 74–156). CIN3 = 4.2×14 mm, bottom-aligned with CIN1
  (abs y 142–156). CIN2 = 4.2×14 mm, centered in the 23 mm upper area
  (abs y 58.5–72.5).
- 3M tape covers the upper + main areas (x 131–156, y 55–159); head stays
  tape-free.
- Electrode–shield gap narrowed from 2.8 mm to **1.7 mm** (TIDA-00317: ¼–½ of
  the 4.2 mm electrode width = 1.05–2.1 mm). Front SHLD2 pads at x=±9.4;
  back SHLD2 pads at ±9.4, 4.6 mm wide (0.6 mm clearance from the SHLD1 plane).
- CIN2/CIN3 short pads unchanged (4.2×8.5 mm); SHLD1 full back plane.
- All SMD components (FDC1004, R1/R2, C1/C2) flipped to the **back side (B.Cu)**,
  opposite the sense pads; J1 header and TP1 test points remain on top.
- Layout is parameterized: edit `PARAMS` in `soil_pad_flex.py` and re-run.

## JLCPCB layer naming reference

| Type | Side | File name pattern | Example |
|---|---|---|---|
| PI stiffener | top / bottom | `pit_*` / `pib_*` | `pit_0.25` |
| FR4 stiffener | top / bottom | `fr4t_*` / `fr4b_*` | (not used) |
| Steel stiffener | top / bottom | `gpt_*` / `gpb_*` | `gpb_0.2` |
| 3M tape | top / bottom | `pst_*` / `psb_*` | `pst_3m468` ← ours |
| EMI film | top / bottom | `CSA` / `SSA` | (not used) |

## Ordering checklist (JLCPCB)

1. PCB type: **Flex PCB**, 2 layers.
2. Board thickness ≈ 0.12 mm, copper 0.5 oz, ENIG, coverlay (not soldermask).
3. Stiffener: **none**.
4. 3M tape: **3M468** + gerber `pst_3m468.gbr` (top side).
5. Upload all standard gerbers (F.Cu, B.Cu, F.Mask/B.Mask as coverlay, F.SilkS,
   Edge.Cuts, drill) plus the renamed `pst_3m468.gbr`.
6. Order notes: "polyimide core flex, no stiffener; use pst_3m468.gbr as top
   3M468 tape; tape outline is inside the board outline, no pull tab."

## Verify after delivery

- Air baseline on flex will be offset vs rigid (polyimide εr 3.5 vs FR4 4.5),
  but per-channel ratios and noise floor should match.
- Dry/wet deltas should match rigid within 5–10%; finger-on-front should move
  readings ~3–4× more than finger-on-back (OOP shield still effective through
  the adhesive).

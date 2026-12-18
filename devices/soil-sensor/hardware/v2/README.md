# Out-of-phase soil sensor — flex (JLCPCB) version

Based on the [Capacitive-Based Liquid Level Sensing Sensor Reference Design](https://www.ti.com/tool/TIDA-00317) (TIDU736A).

This is the **flex PCB** variant of the OOP soil probe, intended to be stuck to
the side of a plant pot with 3M adhesive (sense side against the pot wall).
See [FLEX_FAB_NOTES.md](FLEX_FAB_NOTES.md) for the JLCPCB order details.

Changes vs the rigid v2 layout:

- **Flex stackup**: 2-layer polyimide, 0.5 oz copper, 0.12 mm total, coverlay
  instead of solder mask.
- **Board outline mirrors the pot profile** (parameterized): 80 mm main
  sensing area → 3 mm lip (no outward step) → 23 mm upper area, all 25 mm
  wide, then the connector head. Total 160 mm.
- Shields = full pot profile height (106 mm) minus fab margins (103 mm);
  **CIN1** = `POT_MAIN_H` + margin (4.2×82 mm), front SHLD2 flank the exact
  same size as CIN1; **CIN3** (14 mm) bottom-aligned with CIN1; **CIN2**
  (14 mm) centered in the 23 mm upper area.
- **Electrode–shield gap narrowed to 1.7 mm** (TIDA-00317 recommends ¼–½ of
  the 4.2 mm electrode width), improving OOP shield symmetry and reducing
  backside (pot-wall) coupling.
- **All SMD components (FDC1004, R1/R2, C1/C2) moved to the back side (B.Cu)**,
  opposite the sense pads — the pot side carries only electrodes + 3M tape.
  J1 pin header and TP1 test points stay on top for access.
- **No stiffener** — pure flex. **3M tape on the top (sense) side** over the
  probe area (outline on the `F.Adhes` layer; export/rename as `pst_3m468.gbr`
  for JLCPCB).
- **Test points** (`TP1`, 1.8 mm pads on the head): +3.3V, GND, SDA, SCL, CIN1,
  CIN2, CIN3, SHLD1, SHLD2 — for scope/logic-analyzer debugging.

## Parameterization

Edit `PARAMS` in [`soil_pad_flex.py`](soil_pad_flex.py) and re-run:

```sh
python3 soil_pad_flex.py --check   # preview geometry
python3 soil_pad_flex.py           # apply to soil_probe_oop.kicad_pcb
```

Key params: pot profile `POT_MAIN_H` / `POT_LIP_H` / `POT_UPPER_H` (drives
the board outline — change these for different pots), pad placement
`PAD_BOTTOM_MARGIN` / `CIN3_TIP_MARGIN` (CIN1-to-tip, CIN3-at-tip),
`BOARD_W`, `SENSE_LEN` (main pad length), `SENSE_W`, `GAP` (electrode–shield
gap), `SHLD_*_W`, `CENTER_Y`, `BOARD_BOTTOM`, `TP_Y`, `COMPONENTS_ON_BACK`. In the KiCad GUI the same changes can be done with a
pcbnew script or action plugin.

![](./soil_probe_oop.png)

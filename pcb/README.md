# Flight Controller PCB (`esp32s3_brushed_drone`)

Custom 2-layer `40 × 40 mm` brushed flight controller carrier PCB (`35 × 35 mm` / `±17.5 mm` `M2` mounting pattern) designed in **KiCad 10**.

![PCB Top 3D Render](pcb_top.png)

## Contents

- `esp32s3_brushed_drone.kicad_sch` / `.kicad_pcb` / `.kicad_pro` — KiCad schematic, PCB layout, and project files
- [output/schematic.pdf](output/schematic.pdf) & [output/board.pdf](output/board.pdf) — Printable schematic and PCB layout PDFs
- [output/bom.csv](output/bom.csv) — Bill of Materials (`SI2300DS` N-MOSFETs, `1N4148W-T4` flyback diodes, `10k`/`220` 0805 resistors, JST-PH 1S battery, XIAO ESP32-S3 & MPU6050 headers)
- [output/esp32s3_brushed_drone.step](output/esp32s3_brushed_drone.step) — 3D STEP model of the populated PCB
- [output/esp32s3_brushed_drone_gerbers.zip](output/esp32s3_brushed_drone_gerbers.zip) & [output/gerbers/](output/gerbers/) — Fabrication Gerber & drill files (ready for JLCPCB / PCBWay upload)
- [output/erc_report.json](output/erc_report.json) & [output/drc_report.json](output/drc_report.json) — Native KiCad ERC (`0` violations) & DRC (`0` violations, `0` unconnected items)

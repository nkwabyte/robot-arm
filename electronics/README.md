# Electronics

KiCad 10 project for the FEF-AI 4SD robot. Details and decisions: `docs/HARDWARE_BUILD.md` §15.

- `robot/` — schematic, PSB board, order files (`psb_gerbers.zip`), parts list, check reports
- `tools/kisch.py` — small KiCad schematic writer used by the generator
- `tools/gen_robot.py` — writes `robot/robot.kicad_sch` from the §10 wiring tables
- `tools/build_pcb.py` — places, autoroutes and pours the PSB

Rebuild everything:

```bash
python3 electronics/tools/gen_robot.py
cd electronics/robot && kicad-cli sch erc -o erc.rpt robot.kicad_sch && kicad-cli sch export netlist -o robot.net robot.kicad_sch && cd ../..
/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 electronics/tools/build_pcb.py
cd electronics/robot && kicad-cli pcb drc --schematic-parity -o drc.rpt robot.kicad_pcb
```

`build_pcb.py` needs Java and `tools/freerouting/freerouting-2.6.0.jar`
(from github.com/freerouting/freerouting releases; not kept in git).

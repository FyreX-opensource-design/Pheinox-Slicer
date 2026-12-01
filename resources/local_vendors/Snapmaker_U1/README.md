# Snapmaker U1 local vendor pack

Import this pack into preFlight via **Configuration Wizard → Load local vendor bundle (ZIP)**.

Official PrusaSlicer Snapmaker.ini does not include U1. This pack is converted from the
community PrusaSlicer U1 profile (4-tool toolchanger) plus OrcaSlicer bed assets.

## Contents

- Printer model **Snapmaker U1** (270×270×270 mm), 4 independent toolheads
- Nozzles 0.2 / 0.4 / 0.6 / 0.8
- Klipper / Moonraker, Snapmaker start macros (`PRINT_START`, `SM_PRINT_*`)
- Tool-change G-code with `SM_PRINT_PREEXTRUDE_FILAMENT`
- Generic PLA filament for each nozzle size

## Import steps

1. Open preFlight → Configuration Wizard
2. Click **Load local vendor bundle** and select `Snapmaker_U1.zip`
3. Enable **Snapmaker (local)** / **Snapmaker U1** and finish the wizard
4. Select printer preset `Snapmaker U1 0.4 nozzle`

This is a **local** pack only; it is not published to profiles.preflight3d.com.

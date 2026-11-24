# Saved maps

| Map | Source | Notes |
| --- | --- | --- |
| `office_first_map.{pgm,yaml}` | first manual SLAM Toolbox map, 2026-10-13 | 0.05 m/cell, 120 × 86 cells (6.0 × 4.3 m), origin (−3, −2.5); smaller than the office |
| `office_navigation.yaml` | same image as above | free threshold 0.196 instead of 0.25, so unobserved grey pixels stay unknown (6,518 unknown / 3,572 free / 230 occupied) and Nav2 does not plan through them; default map of `navigation.launch.py` |
| `office_autonomous_20261103_01/`, `_02/` | early autonomous exploration runs | each with the save command, log and an audit of cell counts |

The validated map from the final unattended workflow (2026-11-23) is in
`deployment/src/team13_robot_bringup/maps/office_explored_20261123.{pgm,yaml}`. It is used by the
named destinations and the hardware launch.

`office_first_map.pgm` SHA-256: `91544defafbf8a5a5ca87e507c2caa1bb4b5f42c63370a83b8959ee4b45f8354`.

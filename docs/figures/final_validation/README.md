# Final validation figures — November 23, 2026

Visual evidence for the successful unattended workflow `demo_auto_20261123_01`
(see [validation_20261123](../../test_results/validation_20261123/README.md), section 7).
Figures were generated from the saved run data by `generate_figures.py`. All results are from Gazebo simulation; no physical robot was used.

**Two kinds of evidence are here, and they are labeled differently:**

- **Figures 1–4 are drawn from the original run's saved files** (map, coverage report, event
  logs). Nothing in them is simulated again or edited. `generate_figures.py` recomputes the
  numbers, checks them against the saved results and refuses to write figures on any mismatch
  ([`figure_verification.json`](figure_verification.json)).
- **Figures 5–8 are REPRODUCED RViz views**, captured after the run in a new simulation that
  loaded the run's saved map. They are **not** screenshots from the original run, and each
  image carries that statement in its caption strip and file name.

## Figures

| File | What it shows | Source | Limitations |
| --- | --- | --- | --- |
| `fig1_occupancy_map.png` | Saved occupancy map with axes in metres, legend and cell counts (9,993 free, 929 occupied, 1,178 unknown) | `map/office_explored.{pgm,yaml}`, classified with the YAML thresholds; PGM SHA-256 matches the coverage report | SLAM map, not a survey. Outer walls are partly cut off at the map edge cells. |
| `fig1b_occupancy_map_pixel_exact_10x.png` | The same PGM, magnified 10× nearest-neighbour, with no annotation | Original PGM pixels, unaltered values | Image rows follow PGM order (north up) and have no axes |
| `fig2_reachable_space_coverage.png` | Reachable baseline cells, observed (blue) vs unknown (orange, circled): **6,652 / 6,655 = 99.95%** | Recomputed with `evaluate_coverage.py`'s definition; equals the saved `coverage_report.json` and a fresh evaluator call | Baseline = robot-centre positions connected to the spawn, 0.14 m padded radius, from the SDF world. Assumes identity map→world alignment, measured at 99.89% of occupied cells within one cell. Not total floor or visibility coverage. |
| `fig3_exploration_trajectory.png` | Robot path and the 14 frontier goals in selection order over the final map; 14/14 succeeded, 0 recoveries | `exploration/events.jsonl` (~1 Hz SLAM poses), `exploration/summary.json` | Poses are SLAM estimates. The path is drawn over the final map, not the map at each moment. |
| `fig4_saved_map_navigation.png` | Planned (dashed) and executed paths for goals G1–G3 on the saved map with AMCL; 3/3 succeeded, 0 recoveries | `goal_0{1,2,3}/{path.csv,events.jsonl,summary.csv}` | Executed paths are AMCL estimates. Zoomed to the hallway and south doorway region. |
| `fig5_rviz_REPRODUCED_map_robot_lidar.png` | RViz: saved map, robot model at the spawn, LiDAR points on the mapped walls | Reproduction, 10:29 | Costmap displays disabled for clarity |
| `fig6_rviz_REPRODUCED_navigation_path.png` | RViz: robot in the south doorway following the Nav2 planned route (green) to goal G2 | Reproduction, 10:30, trial NAV-R1 (SUCCEEDED, 36.3 s, 0 recoveries) | Costmap displays disabled. Start was (0, 0), not G1 as in the workflow. |
| `fig7_rviz_REPRODUCED_all_displays.png` | As Fig. 5 with every configured display, including the global and local costmaps | Reproduction, 10:29 | Costmap shading uses RViz's `costmap` colour scheme |
| `fig8_rviz_REPRODUCED_navigation_path_all_displays.png` | As Fig. 6 with every configured display | Reproduction, 10:30 | — |

## How the RViz views were reproduced

The reproduction did not rerun exploration.

1. A fresh headless Gazebo simulation was started with the unchanged saved-map launch on the
   run's map ([`launch_command.txt`](rviz_reproduction/launch_command.txt)). It used the
   current navigation configuration, with no parameter changes.
2. `check_localization.py` passed at 10:23: no SLAM node, a single `/map` publisher,
   single-parent TF, AMCL vs simulator truth 0.00001 m, 100% scan match
   ([`localization_check.json`](rviz_reproduction/localization_check.json)).
3. At 10:24:37 a 9.2 s VirtualBox stall (kernel `clocksource: Long readout interval`) tripped
   the Nav2 bond timeouts. Both lifecycle managers reset and automatically re-activated the
   stack by 10:24:43, and AMCL re-initialised at the configured spawn pose while the robot was
   still standing there. The screenshots were taken 5–6 minutes later. The alignment visible in
   Figs. 5–6 was not re-gated after the reset.
4. RViz used copies of `rviz/navigation.rviz`
   ([`navigation_capture.rviz`](rviz_reproduction/navigation_capture.rviz) and a variant with the
   costmap displays off). Displays, topics and colours are unchanged. Only the zoom (104 px/m, to
   show the whole map), the window size and the removal of the side panels differ, to fit the
   1280×800 VM screen.
5. For the navigation views, the workflow goal G2 (1.0, −1.3, −π/2) was sent with the NAV-003
   recorder, and both views were captured while the robot was in the south doorway at AMCL
   (0.80, −0.46). The robot reached the goal: SUCCEEDED, 36.3 s, 0 recoveries
   ([`NAV-R1/summary.csv`](rviz_reproduction/NAV-R1/summary.csv)).
6. The desktop is GNOME **Wayland**. GNOME's screenshot interface is not open to scripts, so
   the RViz OpenGL panel was read through XWayland with `xwd` and converted with
   [`xwd2png.py`](rviz_reproduction/xwd2png.py) and [`capture_rviz.py`](rviz_reproduction/capture_rviz.py).
   Capturing the whole RViz window distorted the OpenGL area because of a pixel-layout mismatch
   under XWayland, so only the 3D panel is shown, at its native 710×552 px. The labeled figures
   enlarge it 2× with nearest-neighbour scaling and add a caption strip below; the captured
   pixels are not otherwise changed. Raw captures: `rviz_reproduction/rviz_0{1..4}_*.png`.

**Manual alternative** (for a full-window screenshot with RViz's panels): run the launch in
`launch_command.txt` with `rviz:=true` on the VM desktop, wait for RViz, and press **Print
Screen** (GNOME's built-in tool; *Window* mode). Raw run data for every figure stays in
`~/team13_ws/demo_auto_20261123_01/` (unchanged) and `~/team13_ws/rviz_reproduction_20261123_01/`.

## Regenerate

```bash
cd ~/team13_ws/src/team13_simulation
python3 docs/figures/final_validation/generate_figures.py --run ~/team13_ws/demo_auto_20261123_01
```

This rewrites Figs. 1–8 from the saved run and the raw captures in `rviz_reproduction/`. It does
not start ROS or Gazebo.

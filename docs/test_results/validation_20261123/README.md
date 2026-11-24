# Doorway navigation fix and workflow validation — November 23, 2026

Follow-up to [validation_20261122](../validation_20261122/README.md). The tests were run
headless (`gui:=false`, no RViz) by the AI assistant under my direction, on my Ubuntu 22.04 /
ROS 2 Humble (Nav2 1.1.20) VirtualBox VM. No physical robot was used. Times are simulation seconds
unless marked "wall".

## 1. Summary

| Item | Result |
| --- | --- |
| Doorway "zero forward velocity" stall | **Root-caused** from recorded DWB critic scores (section 3) |
| Fix: DWB `forward_prune_distance` 2.0 → 0.5 m | Hallway-bound doorway legs **0/6 → 6/6**; **12/12** legs SUCCEEDED in two repeat series (section 5) |
| Fix: `bt_navigator default_server_timeout` 20 → 100 ms | Spurious action-acknowledgement failures 9 → 1; recoveries 14 → 6 (same legs) |
| Unattended explore → save → AMCL → navigate → shutdown | **COMPLETED** (`demo_auto_20261123_01`): 14/14 exploration goals and 3/3 saved-map goals, all with 0 recoveries |
| Reachable-center coverage (SDF baseline, measured alignment) | 99.95% (previous best 70.98%) — not a survey of total floor or visibility coverage |
| Residual | Goal-orientation oscillation: arriving at a goal whose yaw opposes the travel direction can oscillate at the 0.12 m tolerance (2 of 12 legs; both still SUCCEEDED), section 6 |

## 2. Note on series DM (VM suspension)

The VM host was suspended from about 23:33 (Nov 22) to 08:51 (journal `Clock change detected`)
while series DM was running. DM had **completed** by 09:06 and was analysed, not repeated. DM-02 spans the suspend; Gazebo time froze with
the VM and its trajectory matches DM-04. DM-06's final abort coincided with a ~6 s VM stall
that tripped both Nav2 bond timeouts; it had made no progress in the preceding 180 s.

## 3. Diagnosis

Workflow run 04 (Nov 22) lost three exploration goals at the south doorway, and a dedicated
reproduction on the run 03 map alternated a south-room goal (−0.3, −1.1, 0) with a hallway
goal at the north doorway (−0.74, 0.41, π/2). Every route between them passes through the
south doorway (x 0.5–1.5, y −0.6…−0.7) and doubles back around the partition end.

| Series | Controller | Succeeded | Hallway legs |
| --- | --- | ---: | --- |
| DR | RotationShim + DWB (Nov 22 default) | 2/6 | 0/3 (stalls, 14–15 recoveries) |
| DM | DR + DWB `min_speed_theta 0.15`, `min_speed_xy 0.005` | 3/6 | 0/3 (aborted ~1.7 m short) |

The minimum-speed settings forced some forward motion (the south-room legs all succeeded)
but did not resolve the hallway legs, so they remain rejected.

DE-01 repeated the stall with DWB's `/evaluation` topic recorded
([`evaluation_summary.json`](doorway_DE/evaluation_summary.json)). At the stall
(0.43, −0.15, yaw −0.69), all 127 sampled trajectories were valid and nearly tied:

| Trajectory | GoalDist (cells) | Total |
| --- | ---: | ---: |
| stop (vx 0, ω 0) — chosen | 27 | 31.8 |
| full speed along the path (vx 0.06, ω 0) | 27 | 32.6 |
| in-place turn (ω ±0.35) | 27 | 32.0–32.4 |

GoalDist and GoalAlign score the **straight-line Manhattan** cell distance (it ignores walls) to
the farthest plan pose still within the local costmap radius (1.0 m for the 2 × 2 m window).
On the hairpin that pose was (0.04, −1.06), on the far side of the partition: 0.39 + 0.91 m ≈
26–27 cells, exactly the score above. Moving along the path never reduced that distance, so
stopping won the tie; the progress checker then expired and recoveries followed. The same
geometry applies on the south side (DM stalls facing the partition at (0.45, −0.93)).
Velocity limits, the drivetrain deadband and obstacle critics were not the cause here.

## 4. Changes (each reversible by launch argument)

| Launch argument (both launches) | Default | Effect | Restores earlier behavior |
| --- | --- | --- | --- |
| `dwb_forward_prune_distance` | 0.5 | DWB passes at most 0.5 m of plan to its critics, so the local goal stays on the near side of a bend (equal to the shim's `forward_sampling_distance`) | `2.0` (Humble default) |
| `bt_server_timeout_ms` | 100 | Behavior-tree action nodes wait up to 100 ms (sim time) for goal acknowledgement | `20` |

Both apply to `launch/navigation.launch.py` and `launch/exploration_mapping.launch.py`;
`dwb_forward_prune_distance` applies in shim mode only, so `rotation_shim:=false` still
restores the original plain-DWB controller exactly. `nav2_office.yaml`, the overlays,
velocity limits, footprint, inflation, critics, goal tolerances and the progress checker are
unchanged. The live values were confirmed with `ros2 param get` (`*/controller_params.txt`).

## 5. Results on the same six legs

| Series | Change vs previous | Succeeded | South-room legs: s / recoveries | Hallway legs: s / recoveries | Ack timeouts | "Failed to make progress" |
| --- | --- | ---: | --- | --- | ---: | ---: |
| DR | — | 2/6 | fail/15, 155.3/3, 39.6/0 | fail/—, fail/14, aborted/5 | 1 | 31 |
| DM | min speeds | 3/6 | 242.6/7, 81.8/3, 42.2/1 | aborted/19, /15, /11 | 18 | 32 |
| **DP** | prune 0.5 | **6/6** | 69.4/1, 92.7/4, 199.2/6 | 71.2/0, 70.0/1, 73.0/2 | 9 | 4 |
| **DQ** | + BT timeout 100 ms | **6/6** | 66.3/0, 187.6/6, 88.7/0 | 70.6/0, 72.7/0, 70.3/0 | 1 | 4 |

DR/DM south-room legs after a failed hallway leg started near the doorway (0.46–0.69 m plans)
and are not comparable in time. Map-frame XY errors at success were 0.068–0.119 m (AMCL
estimates, not ground truth). No lifecycle bond failure occurred in DP or DQ. Full per-trial
data: [`doorway_trials.csv`](doorway_trials.csv).

## 6. Residual limitation: goal-orientation oscillation at the tolerance boundary

In DP-05 and DQ-03 the robot reached the south-room goal heading west (goal yaw 0) and
stopped 0.12–0.13 m from it. The shim's `rotate_to_goal_heading` engages at exactly the
0.12 m checker tolerance; the skid-steer's in-place turn shifts the base 1–2 cm, which moves it
back outside the tolerance, where the shim turns toward the path again. Humble's shim has no
hysteresis for this. Both legs still SUCCEEDED after recoveries (199 s, 188 s). A clean fix needs
a Nav2 code change or a looser goal tolerance; I have not made either. It did not occur in the
workflow run below.

## 7. Unattended workflow run `demo_auto_20261123_01`

Same command and goals as Nov 22 runs 02–04; both new defaults active. **COMPLETED** in
16.9 wall minutes, with no operator action.

| Stage | Result |
| --- | --- |
| Exploration | 14 succeeded, 0 failed, 0 canceled, 0 recoveries, 0 bond failures; stopped itself (no cleared frontier targets) at 835 s |
| South doorway | Goal 9, south room (−2.53, −1.03) → north doorway (−0.83, 0.52): 120 s, 0 recoveries (run 04 lost three goals here) |
| Saved map | 121 × 100 cells; 27.3 m² observed, 2.9 m² unknown ([render](map_render_20261123_01.png)) |
| Alignment (measured) | 99.89% of occupied cells within one cell of the SDF at identity; best fit (0.00, −0.02 m, 0°) |
| Coverage (SDF reachable-center baseline, identity) | 16.63 of 16.64 m² observed (99.95%) |
| Mapping shutdown → fresh AMCL stack | SIGINT, exit 0; gate passed (AMCL vs truth 0.00001 m, scan match 100%) |
| Goals (0.75,0,0) / (1.0,−1.3,−π/2) / (0,0,0) | SUCCEEDED 13.6 / 36.2 / 67.8 s, 0 recoveries; AMCL vs truth 0.016 / 0.051 / 0.031 m |
| Logs | 0 acknowledgement timeouts, 0 "Failed to make progress", 0 lifecycle failures |
| Cleanup | both stacks SIGINT, exit 0; no leftover processes |

Maximum AMCL error against simulated ground truth across the post-goal gates: 0.051 m.
Regression suite at handoff: 28 passing (27 Python tests plus the colcon test wrapper);
`validate_navigation.py` and `git diff --check` pass.

The complete unattended workflow was validated in **one** run. The coverage figure is relative to an SDF-derived reachable-center baseline
under a measured (not surveyed) alignment; the remaining unknown area is mostly furniture
interiors and map-edge wall cells. It does not establish total floor or visibility coverage.

## 8. Remaining limitations

- One complete unattended run; run-to-run variation is not yet measured.
- Simulation only: **physical-robot performance has not been established**.
- Goal-orientation oscillation at the 0.12 m tolerance (section 6) is documented, not fixed.
- Coverage is relative to the SDF-derived reachable-floor reference under measured alignment.
- VirtualBox stalls longer than 4 s reset the Nav2 lifecycle; the workflow runner aborts on that
  event rather than recovering.

## 9. Reproduction

```bash
source /opt/ros/humble/setup.bash && source ~/team13_ws/install/setup.bash
cd ~/team13_ws/src/team13_simulation
python3 scripts/demo_workflow.py --output ~/team13_ws/demo_auto_<date>_<n> \
  --max-sim-seconds 900 --max-wall-seconds 1800 --max-goals 30 \
  --goal 0.75 0 0 --goal 1.0 -1.3 -1.5707963 --goal 0 0 0

# Doorway legs on a saved map (DQ configuration = current defaults)
ros2 launch team13_simulation navigation.launch.py start_gazebo:=true gui:=false rviz:=false \
  map:=$HOME/team13_ws/demo_auto_20261122_03/map/office_explored.yaml \
  set_initial_pose:=true initial_x:=0 initial_y:=0 initial_yaw:=0
python3 docs/test_results/nav003/record_trial.py --out ~/team13_ws/<dir>/T-01 --trial T-01 \
  --x -0.3 --y -1.1 --yaw 0 --execute
python3 docs/test_results/nav003/record_trial.py --out ~/team13_ws/<dir>/T-02 --trial T-02 \
  --x -0.74 --y 0.41 --yaw 1.5707963 --execute

# Earlier behavior: dwb_forward_prune_distance:=2.0 bt_server_timeout_ms:=20
```

## Evidence index

- Report figures (map, coverage, trajectories, reproduced RViz views):
  [`docs/figures/final_validation/`](../../figures/final_validation/README.md).

- This directory (copies): `doorway_trials.csv`; `doorway_{DR,DM,DE,DP,DQ}/` with launch
  logs, series arguments, live controller parameters, per-trial `summary.csv`, `path.csv`,
  `feedback_1hz.csv` and recorder output; `doorway_DE/evaluation_summary.json`;
  `workflow_20261123_01/` (all workflow outputs, goal feedback at 1 Hz).
- Raw (10 Hz events, bags including `/evaluation`): `~/team13_ws/validation_20261122_doorway_{repro,minspeed}/`,
  `~/team13_ws/validation_20261123_doorway_{eval,prune05,prune05_bt100}/`, `~/team13_ws/demo_auto_20261123_01/`.

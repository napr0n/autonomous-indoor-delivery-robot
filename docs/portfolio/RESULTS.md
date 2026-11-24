# Results and evidence

Where each number in the README comes from. Paths are relative to `docs/`. Raw recordings
(rosbags, 10 Hz event logs, costmap arrays) were kept outside the repository; the files below
are curated summaries taken from them.

There are three kinds of evidence, kept separate:

| Kind | Meaning |
| --- | --- |
| Simulation | Gazebo runs, measured against simulator ground truth where stated |
| Offline checks | unit tests and smoke tests with simulated inputs; no simulator or robot |
| Hardware | not yet performed |

## Unattended workflow — `demo_auto_20261123_01` (simulation, 1 run, 2026-11-23)

Source: `test_results/validation_20261123/README.md` §7 and `test_results/validation_20261123/workflow_20261123_01/`

| Result | Value | File |
| --- | --- | --- |
| Exploration goals | 14 succeeded, 0 failed, 0 recoveries; the explorer stopped itself at 835 s (sim) | `exploration/summary.json`, `explorer.log` |
| Coverage of the reachable-floor reference | 99.95% (6,652 / 6,655 cells) | `coverage_report.json`; recomputed in `figures/final_validation/figure_verification.json` |
| Map alignment to the world model | 99.89% of occupied cells within one cell (measured, not surveyed) | `validation_20261123/README.md` §7 |
| Saved-map goals | 3/3 SUCCEEDED, 0 recoveries; 13.6 / 36.2 / 67.8 s | `goal_0{1,2,3}/summary.csv` |
| AMCL vs. simulator truth after each goal | 0.016 / 0.0515 / 0.031 m | `localization_gate_goal_0{1,2,3}_try1.json` |
| Total run time | 16.9 min wall; clean shutdown | `workflow_summary.json` |

The reachable-floor reference is the set of robot-centre positions reachable from the spawn
point at a 0.14 m radius, computed from the world file. The coverage figure is not total floor
area. Figures: `figures/final_validation/fig1`–`fig4`. `fig5`–`fig8` are RViz views reproduced
afterwards on the same map; they are labeled "REPRODUCED" and are not from the original run.

## Doorway fix (simulation, 2026-11-22/23)

Source: `test_results/validation_20261123/README.md` §3–6 and `doorway_trials.csv`

| Series | Change | Legs succeeded | Hallway-bound | Recoveries |
| --- | --- | --- | --- | --- |
| DR | baseline | 2/6 | 0/3 | 37 |
| DM | + minimum speeds (rejected) | 3/6 | 0/3 | 56 |
| DP | forward prune 0.5 m | 6/6 | 3/3 | 14 |
| DQ | DP + BT timeout 100 ms | 6/6 | 3/3 | 6 |

Critic analysis: `doorway_DE/evaluation_summary.json`. Case study:
[CASE_STUDY_DOORWAY.md](CASE_STUDY_DOORWAY.md). Earlier RotationShim result (return trips
128–162 s → 42–69 s, 8/8): `test_results/validation_20261122/README.md`.

## Named destinations and obstacle trials (simulation, 2026-11-23)

Source: `test_results/sim2real_20261123/README.md`, `trials.csv`, `trials/*/trial_summary.json`

| Test | Trials | Result |
| --- | --- | --- |
| Destination pairs, planning only | 12 | 12/12 planned (`checks/destination_pairs.json`) |
| A baseline Hallway → North Room | 2 | 2/2, 0 recoveries |
| B box on route before the leg | 4 | 4/4, no contact, clearance 0.185–0.212 m |
| C box spawned mid-route | 3 | 3/3, no contact; local costmap 0.5–0.7 s, global 0.8–1.9 s after spawn |
| D only doorway blocked | 2 | FAILED as expected, no contact, closest 1.20–1.23 m |
| E box removed | 1 | costmap cleared in 1.6 s; next leg normal |

One additional trial (C2) ended with a test-runner error before navigation. It is kept in
`trials/` and was rerun as C2b. Case study:
[CASE_STUDY_OBSTACLE_AVOIDANCE.md](CASE_STUDY_OBSTACLE_AVOIDANCE.md).

## Offline checks (no simulator, no robot)

| Check | Result | File |
| --- | --- | --- |
| Simulation package tests | 28 (27 pytest + colcon wrapper), 0 failures | `tests/` |
| Mission adapter tests | 20 passed | `deployment/src/team13_mission_control/test/` |
| Hardware bringup tests | 12 passed | `deployment/src/team13_robot_bringup/test/` |
| Motion gate with simulated inputs | 9/9 checks, 3 runs | `test_results/sim2real_20261123/checks/gate_smoke_run*.txt` |
| Hardware launch with simulated inputs | 6/6; all 214 `/cmd_vel` messages zero while the gate was blocking | `checks/hw_launch_smoke_report.json` |

The unit tests were re-run on this repository before publication. The smoke-test files
include the earlier failing attempts and what was fixed.

## Earlier milestones

The October 2026 navigation tests were run by me at the desktop: two goals, with estimated
map-frame errors of 0.072 and 0.074 m. These are AMCL estimates, not ground truth. They are
recorded in `test_results/navigation_live_tests_2026-10-27.md`.

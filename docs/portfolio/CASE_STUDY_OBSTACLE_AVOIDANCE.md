# Case study: unexpected-obstacle avoidance on a static saved map

**Setting:** Gazebo digital twin, ROS 2 Humble, Nav2 1.1.20, AMCL on the validated 2026-11-23
saved map. **Date:** 2026-11-23. All trials are simulation, run headless by the AI assistant
under my direction with my trial runner (`scripts/obstacle_trial.py`). This is **not** a
hardware test. Positions, clearances and contact come from simulator ground truth.
**Evidence:** [sim2real_20261123/README.md](../test_results/sim2real_20261123/README.md),
[`trials.csv`](../test_results/sim2real_20261123/trials.csv) and per-trial summaries in
[`trials/`](../test_results/sim2real_20261123/trials/).

## 1. The question

A delivery robot localizes on a map made earlier. People then leave boxes, carts and chairs in
places the map knows nothing about. Two requirements follow:

- The **map must not change**. It is the localization reference, and the validated map's hash
  is checked.
- Navigation must still **see and route around** new obstacles. When no route exists, it must
  **fail cleanly** instead of pushing into things.

## 2. How the stack handles it

| Layer | Source | Role |
| --- | --- | --- |
| Saved occupancy map | map_server (static) | Walls and furniture; AMCL localizes against it. Never modified. |
| Global costmap | static layer + **LiDAR obstacle layer** (marking to 3 m, ray-trace clearing to 4 m) + 0.22 m inflation | What the global planner (NavFn) plans through |
| Local costmap | **LiDAR obstacle layer** + inflation, 2 × 2 m rolling window | What the local controller (RotationShim + DWB) scores trajectories against |
| Behavior tree | Nav2 default tree, **replans at 1 Hz** | A new obstacle in the global costmap produces a new route within about a second |

Clearing by ray tracing matters as much as marking: when an obstacle is removed, the LiDAR rays
passing through its former cells clear them, so the robot does not avoid "ghosts".

## 3. Experiment design

Every trial runs the same procedure in a **fresh** simulation:

1. Start at Home and pass the localization gate.
2. Pre-leg Home → **Hallway**.
3. Set up the scenario.
4. Test leg **Hallway → North Room**.

Both legs are sent as named destinations through my `MissionAdapter`, so the mission layer is
exercised too. The runner records:

- plans, 10 Hz ground-truth trajectory and AMCL poses;
- costmap snapshots and lethal-cell counts in the obstacle area;
- LiDAR hits on the obstacle;
- the map file hash before and after, and the hash of the published `/map` message (unchanged in
  every trial).

The obstacle is a 0.30 × 0.30 × 0.50 m box centred at (−0.35, 0.30), directly on the baseline
route. There is room to detour south of it; the gap to the north partition (0.15 m) is too
narrow for the robot.

## 4. Stationary obstacle (Test B)

![Stationary obstacle: detour around the box](../figures/portfolio/static_obstacle.png)

The box was placed before the test leg. The LiDAR saw it, both costmaps marked it, and **the
first plan already bent south of it**: 2.83–2.93 m against 2.50 m for the baseline.

| Trials | Outcome | Min. clearance to the box | Contact | Leg time |
| --- | --- | --- | --- | --- |
| 4 (B1, B2, B4 default tree; B3 hardware tree) | **4/4 SUCCEEDED** | **0.185–0.212 m** | none | 73–82 s (baseline 64–67 s) |

Clearance is measured between the robot's simulated collision outline (0.166 × 0.160 m) and the
box. In B3, two costmap-clearing recoveries were triggered by behavior-tree acknowledgement
timeouts under VM load, not by the obstacle.

## 5. Obstacle introduced mid-mission (Test C)

![Obstacle introduced during navigation: plans before and after detection](../figures/portfolio/mid_mission_obstacle.png)

The box was spawned when the robot crossed x = 0.45 m heading west, 0.54–0.55 m from the box,
**after** the route through that spot had been planned:

| Measurement (C1, C2b, C3) | Result |
| --- | --- |
| LiDAR returns on the box | in the same 10 Hz scan as the spawn |
| Marked in the **local** costmap (published topic) | **0.5–0.7 s** after spawn |
| Marked in the **global** costmap (published topic) | 0.8–1.9 s after spawn |
| Plan | the last plan before detection ran through the box; the first plan after detection detoured south |
| Outcome | **3/3 SUCCEEDED**, no contact, min. clearance 0.189–0.238 m |

A fourth attempt, C2, stopped before navigation with a **runner error**. The first localization
check ran before `/map` had been discovered, and the retry reused a report filename. That was a
defect in my test runner, not a navigation result. I fixed the runner, preserved C2's record and
reran the trial as C2b. Detection times use the published costmap topics (1–3 Hz); the planner's
internal costmap can update earlier.

## 6. Only route blocked (Test D)

![Blocked doorway: mission fails without contact](../figures/portfolio/blocked_doorway.png)

A 1.00 × 0.10 m panel filled the north doorway, the only way into North Room. The correct
behavior is to **fail**, not to collide or wander. Both trials ended **FAILED** ("Nav2 aborted
the mission", reported by the adapter). The robot never came closer than 1.20–1.23 m to the
panel. The two behavior trees differed:

| | D1 default tree | D2 hardware tree (no Spin/BackUp) |
| --- | --- | --- |
| Time to FAILED | 38.8 s | 10.8 s |
| Recoveries run | Spin ×2, BackUp ×1, Wait ×1, costmap clearing | Wait ×1, costmap clearing |
| Robot displacement during the failed mission | 0.31 m (backed toward a partition) | 0.003 m |

This result is why the hardware tree I prepared for the robot removes motion recoveries. With no
route, spinning and backing up move the robot without achieving anything.

## 7. Obstacle removed (Test E)

The box was marked in the global costmap (65 lethal or inscribed cells in its area, against a
baseline of 9 from partition inflation) and then deleted. LiDAR ray tracing restored the
baseline count within **1.6 s**. The following leg took 67.4 s with 0 recoveries, the same as
the baseline (63.5–67.5 s), so no stale obstacle remained.

## 8. Summary

| Test | Trials | Result |
| --- | --- | --- |
| A baseline | 2 | 2/2 SUCCEEDED, 0 recoveries |
| B stationary obstacle | 4 | 4/4 SUCCEEDED, clearance 0.185–0.212 m |
| C mid-mission obstacle | 3 | 3/3 SUCCEEDED, local costmap marked in 0.5–0.7 s, clearance 0.189–0.238 m |
| D blocked doorway | 2 | FAILED as designed, no contact |
| E removal | 1 | cleared in 1.6 s; normal leg time |

After every completed test leg, AMCL was 0.003–0.044 m from simulator truth, and there were no
Nav2 bond failures.

## 9. Limitations

- Simulation only. Real cardboard, LiDAR noise, reflective surfaces, wheel slip and latency are
  untested. These tests are repeated on the robot during commissioning (validation guide
  step 19).
- Small sample: one obstacle position, one route, 2–4 trials per scenario.
- Static obstacles only. Moving people were not modelled.
- The saved map lacks the north exterior wall at its edge. After North Room arrivals,
  scan-to-map agreement was 0.67–0.89 (1.00 at Home), while AMCL stayed within 0.044 m of truth.

# Mission-control adapter and named destinations

Package: `deployment/src/team13_mission_control` (pure Python, ROS 2 Humble). It sends named
destinations to Nav2's existing **`/navigate_to_pose`** action. It does not add a planner or
controller.

## Status of the GUI integration

The adapter is GUI-independent. Included here: the adapter, the Tk bridge (`tk_bridge.py`), the
command-line tools and a minimal **adapter test panel** (`team13_mission_panel`), clearly labelled
as a test harness.

I used the procedure in [connecting an external GUI](#connecting-an-external-gui) to integrate a
teammate's Tkinter interface in a ROS 2 / Nav2 mode, and tested it live in Gazebo (25/25 steps).
That interface is their work and is not included here. `software_stop()` and `lock_motion()`,
added during that integration, can only cancel and withdraw motion authorization, never grant
it.

## Named destinations

`config/destinations.yaml` (installed to `share/team13_mission_control/config`):

| Name | x (m) | y (m) | yaw (rad) | Provenance |
| --- | --- | --- | --- | --- |
| Home (aliases start, base) | 0.0 | 0.0 | 0.0 | start pose and final goal, 2026-11-23 workflow |
| Hallway | 0.75 | 0.0 | 0.0 | goal 1, 2026-11-23 workflow |
| South Room (alias south) | 1.0 | −1.3 | −1.5707963 | goal 2, 2026-11-23 workflow |
| North Room (alias north) | −1.0 | 1.3 | 1.5707963 | selected and validated here |

**North Room selection.** I chose the mirror image of the validated South Room goal through the
north doorway: 0.65 m inside the 1.00 m doorway, on its centre line, facing the arrival direction
(+y). Facing the arrival direction avoids the goal-orientation oscillation seen in simulation
when the goal yaw opposes the approach. Checks:

- static map check (`team13_destinations validate`): known-free cell, 0.559 m from the nearest
  occupied/unknown cell (the north desk) against the required 0.19 m, and connected to Home
  through cells clearing a 0.14 m footprint radius;
- Nav2 planning and navigation in simulation through the adapter: see
  [`docs/test_results/sim2real_20261123`](../test_results/sim2real_20261123/README.md).

**Adding a destination:** append an entry (name, optional aliases, x, y, yaw, description,
provenance), then run `ros2 run team13_mission_control team13_destinations validate`. No code
change is needed. Unknown or ambiguous names (alias collisions, duplicates) are rejected when the
file loads. Validate the new point in simulation before using it on the robot.

## Command line

```bash
ros2 run team13_mission_control team13_destinations list
ros2 run team13_mission_control team13_destinations validate          # static map checks
ros2 run team13_mission_control team13_goto --dry-run "north room"    # resolve only
ros2 run team13_mission_control team13_goto "North Room"              # send to Nav2, print feedback
ros2 run team13_mission_control team13_goto Kitchen                   # -> ERROR: Unknown destination ... (exit 2)
# hardware: refuse unless the motion gate permits motion; publish the operator heartbeat
ros2 run team13_mission_control team13_goto --require-motion-gate --heartbeat "South Room"
```

`team13_goto` exit codes: 0 SUCCEEDED; 1 other outcome (FAILED, CANCELED, TIMED_OUT, UNAVAILABLE,
COMM_LOST); 2 unknown destination; 3 refused (Nav2 or motion-gate preflight); 130 Ctrl-C (cancel requested).

## Mission state machine (`mission.py`)

```
IDLE / terminal / PAUSED --start--> SENDING --accepted--> ACTIVE --result--> SUCCEEDED | FAILED | CANCELED
                                       |  \--rejected--> REJECTED                 |
                                       |   \--no response (accept timeout)--> UNAVAILABLE
                                       \--cancel/pause--> CANCELING <--cancel/pause/timeout/feedback loss--/
CANCELING --Nav2 confirms--> CANCELED | PAUSED | TIMED_OUT | COMM_LOST   (or SUCCEEDED/FAILED if the result won the race)
CANCELING --no confirmation within cancel timeout--> COMM_LOST ("use the physical E-stop")
preflight refused (hardware: motion gate not permitting) --> REJECTED ; server not ready --> UNAVAILABLE
```

| Requirement | Implementation |
| --- | --- |
| Named destination → Nav2 | `NavigateToPose` goal in the `map` frame from the YAML pose |
| Acceptance / rejection | SENDING → ACTIVE or REJECTED |
| Actual feedback | Nav2 feedback: `distance_remaining`, `estimated_time_remaining`, `navigation_time`, `number_of_recoveries`, `current_pose`. The adapter computes nothing itself |
| Outcome | SUCCEEDED, FAILED (Nav2 aborted: no path / recoveries exhausted), CANCELED, TIMED_OUT, REJECTED, UNAVAILABLE, COMM_LOST |
| Cancel | Nav2 cancel request; the state stays CANCELING until Nav2 confirms |
| Return Home | while busy: cancel first, send Home only after Nav2 confirms; if idle: go directly |
| No simultaneous missions | `start()` while SENDING/ACTIVE/CANCELING raises `MissionConflict` and sends nothing |
| Unavailable navigation | `server_is_ready()` false → UNAVAILABLE; no goal response within 5 s → UNAVAILABLE (a late acceptance is canceled automatically) |
| Communication loss | no feedback for 5 s while ACTIVE → cancel → COMM_LOST |
| Mission timeout | default 600 s → cancel → TIMED_OUT |
| Stale callbacks | every callback carries its mission id; old goals cannot change a newer mission |
| Event log | `--event-log FILE` / `event_log=`: JSON lines of every state change and refused command |

**Pause and resume semantics.** Nav2 Humble's `NavigateToPose` has no pause. **Pause cancels the
active Nav2 goal** and remembers the destination (state PAUSED). **Resume sends a new goal** to the
same destination, planned from wherever the robot stopped. Progress values restart with the new
goal. If the robot reaches the goal before the cancel takes effect, the result is SUCCEEDED and
nothing is left to resume. These semantics are covered by unit tests.

**Not an emergency stop.** Cancel, Pause, Return Home and closing the GUI are software requests
to Nav2. They depend on the network, the ROS graph and Nav2 behaving correctly. The physical
emergency stop must be independent and verified (hardware validation guide, step 13).

## Thread model (keeps Tkinter responsive)

`MissionAdapter` runs rclpy in **one background thread with its own Context**. Public methods
(`go_to`, `cancel`, `pause`, `resume`, `return_home`) only enqueue a command and return a
`concurrent.futures.Future`. The ROS thread executes it, so no rclpy call is made from the Tk
thread. `status()` returns a snapshot copy, and `events()` drains a queue. `TkMissionBridge` polls
both with `root.after(100 ms)` and delivers errors through a queue drained on the Tk thread. Tk
is never touched from the ROS thread.

In hardware mode (`require_motion_gate=True, publish_heartbeat=True`):
- missions are refused locally unless `/team13/motion_gate/status` (fresh within 2 s) reports
  `motion_permitted`;
- the adapter publishes `/team13/operator_heartbeat` (`std_msgs/Empty`, 10 Hz) **only while the
  GUI event loop is alive** (`touch()` from each Tk poll). If the GUI freezes or the laptop drops
  off the network, the heartbeat stops and the robot-side gate stops the robot within 1 s.

## Connecting an external GUI

This applies to any Tkinter interface.
Goal: keep the existing layout and simulator, and add a clearly labelled ROS 2 mode.

1. Copy the GUI source into its own folder (e.g. `operator_gui/`), and record its origin and
   author in a README. Do not rewrite it.
2. Add a mode selector: **"Standalone simulated mode"** (existing simulator, unchanged) and
   **"ROS 2 / Nav2 mode"**. Show `TkMissionBridge.mode_label` permanently in the window.
3. In ROS mode, create the bridge once and route the existing buttons to it:

   ```python
   from team13_mission_control.tk_bridge import TkMissionBridge
   bridge = TkMissionBridge(root, on_status=show_status, on_event=add_history, on_error=show_error,
                            require_motion_gate=True, publish_heartbeat=True)   # hardware
   bridge.connect()
   destination_button.config(command=lambda: bridge.go_to(selected_room.get()))
   cancel_button.config(command=bridge.cancel)
   pause_button.config(command=bridge.pause)       # cancel + remember (see semantics)
   resume_button.config(command=bridge.resume)     # resend to the same destination
   home_button.config(command=bridge.return_home)
   stop_button.config(command=bridge.software_stop)   # cancel + withdraw gate authorization; NOT an E-stop
   root.protocol('WM_DELETE_WINDOW', lambda: (bridge.disconnect(), root.destroy()))
   ```
4. In `show_status(status)`, drive the existing widgets from `status['state']`,
   `status['feedback']['distance_remaining_m']`, `['estimated_time_remaining_s']` (label it a
   Nav2 estimate), `['number_of_recoveries']`, `['x']/['y']/['yaw']` and `status['history']`.
   **In ROS mode, turn off the GUI's own progress, position and obstacle/failure simulation.**
   Show "—" when there is no feedback rather than interpolating.
5. Map the destination list to `destinations.yaml` names (`bridge.adapter.destinations.names()`).
6. Simulated obstacles, failures and E-stop/reset buttons: keep them **only in standalone
   mode**. In ROS mode, relabel any stop button as **"Cancel mission (software)"**, and do not
   present it as an emergency stop.
7. Test in simulation first (`navigation.launch.py` + saved map), then on the robot with motion
   not authorized (missions must be refused), then supervised.

Test harness for steps 3–7: `ros2 run team13_mission_control team13_mission_panel [--hardware]`.

## Tests

- `deployment/src/team13_mission_control/test/test_mission.py`: 19 synthetic tests (state machine,
  conflicts, pause/resume, Return Home cancel-then-send, stale and late callbacks, acceptance
  feedback, cancel and mission timeouts, preflight refusal, destination file validation, static
  map check). Synthetic, with no ROS graph.
- Live adapter use against Nav2 in simulation: every obstacle trial sends its legs through
  `MissionAdapter` ([results](../test_results/sim2real_20261123/README.md)).

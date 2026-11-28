# R2 Brain: Behaviour Tree for ABU Robocon 2026

> **Every tick, one question: what's the smartest thing the robot can do _right now_?**

A [`py_trees`](https://github.com/splintered-reality/py_trees) behaviour tree that plans
the full match for **R2**, the autonomous robot I built software for at
**ABU Robocon 2026 "Kung Fu Quest" (Hong Kong)**: collect Kung Fu Scrolls (KFS) in the
Meihua Forest, cross the field, then decide where to place each KFS on the
Tic-Tac-Toe rack.

![Behaviour tree](docs/behaviour_tree.png)

![Live dashboard](docs/dashboard.png)

> **Status:** built and tested in simulation, but **not used at the competition**.
> For the final robot, mission logic stayed on the STM32 H7. See
> [Why it was dropped](#why-it-was-dropped).

---

## Tree design

```
Root (Selector, no memory)              re-evaluated every tick
 ├─ EmergencyStop                       E-stop, or H7 telemetry stale > 200 ms
 ├─ MissionGate (Sequence, no memory)
 │   ├─ MissionActiveGuard              operator sent 'start' on /r2/mission/cmd
 │   └─ MissionRunning (Sequence, memory)
 │       ├─ MFF      Meihua Forest: plan and send the KFS pickup path
 │       ├─ MC       middle crossing
 │       └─ Arena (Selector)
 │           ├─ DefenseBranch
 │           └─ AttackBranch → PlaceOneKFS (prioritised options)
 └─ Idle                                nothing to do, wait
```

Design choices:

- **Safety first.** `EmergencyStop` is the first child of the root, so it wins every tick.
- **Instant stop.** `MissionGate` has no memory, so an operator `stop` halts a running
  mission on the very next tick.
- **Progress is kept.** `MissionRunning` has memory, so Forest → Crossing → Arena
  progress survives while the gate stays open.
- **Blackboard in, commands out.** ROS subscriptions write to a `py_trees` blackboard;
  behaviours only read the blackboard. Every action publishes one JSON command on
  `/r2/cmd/high_level`.
- **Laptop advises, MCU decides.** The tree decides *what to do next*. The H7's
  state machine decides *what is allowed* and can refuse unsafe commands.

## Package layout

| File | Role |
|---|---|
| `parent.py` | ROS node: builds the tree, wires subscriptions to the blackboard, ticks at 20 Hz |
| `safety.py` | `EmergencyStop`, `R1ClearanceGuard` (stop if R1 gets closer than 0.4 m) |
| `phases.py` | Meihua Forest and middle-crossing subtrees |
| `forest_planner.py` | KFS pickup path through the 12-block forest |
| `arena.py` | Rack logic: attack / defense branches and placement choice |
| `state.py` | `BrainSnapshot`: what the tree is doing, for dashboards |
| `topics.py` | All topic names, blackboard keys and constants in one place |
| `dashboard.py` | Terminal dashboard (`rich`) |
| `web_dashboard.py` | Browser dashboard (stdlib HTTP server, no extra deps) |
| `tester.py` | Runs the tree on scripted scenarios, **no ROS or robot needed** |

`src/r2_msgs` holds the `ArenaStatus` / `KfsSlot` messages the tree consumes.

## Try it without a robot

The tester stubs out ROS, so this runs on any laptop:

```bash
pip install py_trees rich
cd src/r2_brain
python -m r2_brain.tester --list                  # see scenarios
python -m r2_brain.tester --scenario attack_basic # terminal dashboard
python -m r2_brain.tester --web-only              # browser: http://localhost:8080
python -m r2_brain.tester --full-mission          # Forest -> crossing -> Arena
```

Scenarios: `attack_basic`, `r1_collaboration`, `opp_blocking`, `defense_flow`,
`win_diagonal`. They start in the Arena; `--full-mission` runs the Forest and crossing
phases first (the Forest phase needs a manual grid, otherwise it fails after 10 s).

## Tests

```bash
cd src/r2_brain
pip install pytest
python -m pytest test/test_scenarios.py -q   # ~20 s, runs real scenarios headless
```

## Run on ROS 2

```bash
# ROS 2 Humble
sudo apt install ros-humble-py-trees ros-humble-py-trees-ros python3-rich
colcon build --packages-select r2_msgs r2_brain && source install/setup.bash
ros2 run r2_brain r2_brain
ros2 topic pub --once /r2/mission/cmd std_msgs/String "data: start"
```

### Interfaces

| Direction | Topic | Type |
|---|---|---|
| in | `/r2/pose` | `geometry_msgs/PoseStamped` |
| in | `/r2/forest/confirmed_grid`, `/r2/forest/manual_grid` | `std_msgs/String` (JSON) |
| in | `/r2/arena/status` | `r2_msgs/ArenaStatus`, from the fusion node |
| in | `/r1/status`, `/r2/h7_state`, `/r2/inventory`, `/r2/arena/mode` | `std_msgs/String` (JSON) |
| in | `/r2/estop` | `std_msgs/Bool` |
| in | `/r2/mission/cmd` | `std_msgs/String`: `start` / `stop` / `retry` |
| out | `/r2/cmd/high_level` | `std_msgs/String` (JSON command) |
| out | `/r2_path` | `r2_navigation/R2Path` (only when `r2_navigation` is installed) |
| out | `/r2/brain/snapshot` | `std_msgs/String` (JSON, for dashboards) |

Perception that feeds this tree lives in
[r2-camera-lidar-fusion](https://github.com/awab011/r2-camera-lidar-fusion).

## Why it was dropped

<!-- TODO: write 2-3 lines in your own words -->

## Known limitations

- Forest and crossing phases finish on a timeout, because the H7 telemetry frame
  (`/r2/h7_state`) and the H7 parser for `/r2/cmd/high_level` were never finished.
- Publishing the forest path needs the `r2_navigation` message package, which is not in
  this repo. Without it the plan is computed and logged but not sent.

## TODO

- [ ] Write the **Why it was dropped** section

## License

[MIT](LICENSE) © 2026 Awab Ismail

# mujoco_simulation: physics simulation with the firmware gait in the loop

**Branch:** `sim/mujoco-simulation` · 2 commits · ~12.6k lines of code + ~12k lines of reference CSVs · independent of A, B and C (code-wise); its stand-in robot is for rehearsing C's tools

## What this contributes
A physics sim of this robot that runs **the firmware's own gait and contact code**. It shows what the ROS SIL can't: servo stall, slip, contact timing and lag. Every number in PR B comes from it. It also includes a stand-in robot that speaks the firmware protocol over TCP, so the companion can be driven with no hardware.

## What's inside
| Folder | Purpose |
|---|---|
| `model/` | Builds `hexapod.xml` from `robot_ros_simulation`'s URDF |
| `firmware/hexsim_firmware.cpp` | Thin C shim that compiles the firmware `GaitPipeline` and contact estimator into the loop |
| `sim/` | Servo chain (50 Hz bus, delay, motion profile, backlash), sensors at firmware rates, terrain worlds, viewer teleop, `fake_robot.py` |
| `hexapod/` | Foothold planner, step executor, leg odometry, pose EKF, terrain map: robot-side code with no MuJoCo imports, meant for a future Jetson |
| `analysis/` | Benchmarks, servo fit, robot predictions, `speed_cap.py` (the sweep behind B's cap) |
| `tests/` | 175 tests (~45 s) |
| `results/` | Reference outputs |
| `AGENTS.md` | Layout, conventions, and what each experiment found |

Outside the folder: three `just` recipes, one README line, and an optional `poll_s` argument on the ROS SIL's `SimulatedFirmwareServer`. Its default (50 ms) is unchanged; the stand-in robot passes 2 ms to reach the 100 Hz streams.

## How to try it
```bash
just mujoco-sync && just mujoco-test
just mujoco-teleop --controller odom_imu --world playground    # drive it, with the depth camera
just mujoco-fake-robot                                         # stand-in robot on tcp://127.0.0.1:5561?token=hexapod-sim
```

## Please decide
1. **`results/` (~2 MB):** keep the files as committed reference outputs, or ignore them and regenerate?
2. **Size:** review it as one PR, or split it into model + servo + sensors first, then planner + analysis?
3. **Fitting the sim to the robot:** could you log one servo step response (`joint_step_test.py`, robot on a stand) and one walk? Servo delay, foot compression and camera latency are currently estimates.

## Interaction with B
The sim keeps a Python copy of the firmware gait and checks it against the compiled firmware. Once B is merged, that copy needs B's step floor and stroke cap, or one test fails for fast combined commands. The change is one commit (`7710142` on our `robot/bringup` branch); we'll add it to this PR as soon as B is merged.

## Testing
175 passed, 1 skipped, 5 expected failures (strict: terrain that the controllers can't cross yet). Tested on a fresh checkout of this branch alone. CI does not cover `mujoco_simulation/`; run `just mujoco-test`.

🤖 Generated with [Claude Code](https://claude.com/claude-code)

# HexNav MuJoCo simulation

Physics simulation of the HexNav hexapod, built from the monorepo's own URDF and with the
robot's firmware compiled into the loop: `sim/firmware_core.py` runs Vitor's whole
controller (ControllerCore: safety state machine, arming, command shaper, gait, IK) built
from his source policy, unmodified; `sim/firmware.py` runs the gait pipeline and contact
estimator alone. Complements
`../robot_ros_simulation` (firmware controller in ROS 2 + RViz, no physics).

```bash
cd mujoco_simulation
uv sync                                   # Python >= 3.12; a C++17 compiler for the firmware
uv run python model/build_mjcf.py         # model/hexapod.xml from ../robot_ros_simulation URDF
uv run pytest -q tests                    # ~1 min; MUJOCO_GL=egl for the camera tests
uv run python sim/teleop.py               # drive it in the MuJoCo viewer (gamepad or keyboard)
uv run python sim/walk.py --video         # stand, walk, report tracking; runs/*.mp4
uv run python analysis/robot_predict.py   # firmware tripod predictions per twist command
uv run python sim/fake_robot.py           # stand-in robot over TCP for the companion's tools
uv run python analysis/bench.py --tier all --size smoke   # benchmark tiers B0-B3
uv run --group train python analysis/train_footholds.py   # PPO foothold policy (optional deps)
```

Rehearsing a robot session without the robot: start `sim/fake_robot.py` (add `--truth
runs/truth.csv` for the true body pose), then in `../companion`:

```bash
EP="tcp://127.0.0.1:5561?token=hexapod-sim"
uv run hexapod-cli status -p "$EP"
uv run python tools/analysis/twist_sequence_test.py --port "$EP" --yes
uv run python tools/analysis/joint_step_test.py --port "$EP" --yes
uv run hexapod-cli analyze walk data/sessions/<session>
```

What is in it: servo chain (50 Hz bus, delay, motion profile, backlash), the robot's sensors
at their firmware rates (servo positions and loads, foot proximity/pressure through the
contact state machine, optional IMU), terrain worlds, a head depth camera with a leg
self-mask and a fused terrain map, a foothold planner and step executor, leg odometry and
a contact-aided EKF, benchmarks, gait tables and a gymnasium training environment.
`AGENTS.md` has the layout, conventions and what each experiment found.

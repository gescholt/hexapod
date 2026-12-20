# What we added to the hexapod

Eight features in three areas, plus one build fix. Everything is on branches of
`gescholt/hexapod`, based on `vitormhenrique/hexapod` `main` (`1eecca7`).
**Nothing has been tested on the real robot yet.** All evidence comes from unit
tests and the MuJoCo sim.

| # | Feature | Area | PR | Tested on robot |
|---|---|---|---|---|
| 0 | Build fix: `main` compiles again | firmware + protocol | A | n/a |
| 1 | Smooth servo motion profile | firmware | B | no |
| 2 | Speed cap that keeps servos out of stall | firmware | B | no |
| 3 | Pressure reading that no longer wraps negative | firmware | B | no |
| 4 | IMU orientation sent over USB | firmware + protocol | B | no |
| 5 | Walk analysis after a test | companion | C | no (sim only) |
| 6 | Contact threshold calibration | companion | C | no (sim only) |
| 7 | MuJoCo physics sim running the real firmware gait | new folder | D | n/a |
| 8 | Stand-in robot for the companion, no hardware needed | new folder | D | n/a |

---

## 0. Build fix (PR A)

**Problem:** `main` uses a servo parameter `GoalPosition` that was never defined, so the
firmware does not compile and one companion test fails.
**Change:** defines it (wire value 24) in the firmware and in the Python protocol. 4 lines.

## Firmware (PR B)

### 1. Smooth servo motion profile
- **What it does:** while arming, the firmware writes a speed and acceleration limit to
  every servo, so each 50 Hz position command becomes a smooth ramp instead of a jump.
- **Values:** Moving Speed 482 (5.76 rad/s), Goal Acceleration 254 (38 rad/s²) on
  Protocol 1.0; the equivalent on MX 2.0. Written to RAM only: a power cycle restores stock.
- **Effect (sim):** at full forward, stalled steps 28% → 0%; peak torque about 30% lower.
- **Cost:** servos lag the command by 70–85 ms instead of about 30 ms.
- **Docs:** `docs/operator_guide.md`, arming step 5.

### 2. Speed cap
- **What it does:** steps never get shorter than 80 ms, and step length is capped by step
  time (30 mm at 80 ms up to 60 mm at 120 ms). The whole command is scaled, so a curve
  keeps its radius. Turning in place is not capped.
- **Effect (sim):** tripod and wave walk in every direction at every speed setting without
  losing support. Before, below 80 ms even a gentle command failed.
- **Cost:** top speed is 0.124 m/s, and the speed knob (Pot 1) above 50% no longer makes
  the robot faster. Needs a decision (remap the knob).
- **Docs:** `docs/operator_guide.md`, Pot 1 row.

### 3. Pressure reading fix
- **What it does:** the foot pressure change is clamped to the 16-bit range instead of
  wrapping. Before, a heavily loaded foot (over about 8 hPa) showed up on the host as a
  large negative value.

### 4. IMU over USB
- **What it does:** a new telemetry stream, `imu` (stream 14, up to 20 Hz): roll, pitch,
  yaw, calibration level, and whether the reading is fresh. Before, the BNO085 was read
  but only sent to the radio.
- **Why:** in the sim, using IMU tilt cut heading error from 17° to 1°.
- **Compatibility:** existing messages unchanged. The Python decoder handles firmware
  with or without the new stream.
- **Docs:** `protocol/README.md`, stream 14.

## Companion (PR C)

### 5. Walk analysis
- **What it does:** turns a recorded session into numbers right after a test:
  - `hexapod-cli analyze walk`: servo lag and tracking error per joint, contact timing,
    servo load and temperature, battery sag, missing data.
  - `hexapod-cli analyze odometry`: how far and in which direction the robot walked,
    computed from joint angles, compared with a tape measurement.
  - `hexapod-cli analyze contact-timing`: firmware contact detection vs slow-motion video.
- **Recording scripts:** `twist_sequence_test.py` drives a fixed walk sequence (with
  `--profile` for a with/without comparison of feature 1); `joint_step_test.py` steps one
  leg's servos on a stand to measure their response.
- **Docs:** `companion/README.md`, section "Session analysis".

### 6. Contact threshold calibration
- **What it does:** the foot sensors' thresholds default to 0, which leaves contact
  sensing off. `hexapod-cli contact suggest AIR STAND` takes a 5 s recording with the feet
  in the air and one standing, and suggests near/touch/load values per foot, or says why a
  foot can't be calibrated. `--apply` sends them to the robot (not saved).
- **Docs:** `companion/README.md`, section "Contact thresholds".

## Simulation (PR D)

### 7. MuJoCo physics sim
- **What it does:** a physics model of the robot, built from the repo's URDF, that runs
  **the firmware's own gait and contact code**. It models what the ROS sim can't: servo
  stall, foot slip, contact timing, lag. Includes a viewer you can drive with a gamepad or
  keyboard, terrain worlds and a depth camera.
- **Why:** every number in features 1, 2 and 4 comes from it
  (`analysis/speed_cap.py` reproduces the speed cap).
- **Limit:** servo delay, foot compression and camera latency are estimates until we
  log one servo step and one walk on the robot.
- **Docs:** `mujoco_simulation/README.md` and `AGENTS.md`.

### 8. Stand-in robot
- **What it does:** `just mujoco-fake-robot` runs the sim behind the real firmware
  protocol over TCP, so the companion and its CLI connect to it as if it were the robot.
  Used to test features 5 and 6 end to end.
- **Docs:** `mujoco_simulation/README.md`.

---

## Try it

```bash
# sim (PR D)
just mujoco-sync && just mujoco-test
just mujoco-teleop                 # drive the robot in the viewer
just mujoco-fake-robot             # stand-in robot on tcp://127.0.0.1:5561?token=hexapod-sim

# companion against the stand-in robot (PR C)
cd companion
uv run python tools/analysis/twist_sequence_test.py --port "tcp://127.0.0.1:5561?token=hexapod-sim" --yes
uv run hexapod-cli analyze walk data/sessions/<session>
```

## Still open

- Robot measurements to confirm features 1 and 2 and to fit the sim (beads `hexapod_src-3f7.8`).
- Speed knob remap after the cap (`3f7.10`).
- Old protocol test vectors that fail on `main` (`3f7.9`).
- Contact-aware foot landing: needs a design agreement first (`3f7.7`).

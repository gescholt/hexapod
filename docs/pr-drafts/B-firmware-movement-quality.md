# firmware: stop servo stall and expose the IMU (sim-guided movement fixes)

**Branch:** `firmware/movement-quality` · 4 commits · ~470 lines · builds on #1 (its first commit is #1; review the other four)

## What this contributes
The robot walks without stalling its servos, and the host can finally see the IMU. Each commit is one change and can be reviewed on its own:

| Commit | Change | Why (MuJoCo sim, this firmware's gait in the loop) |
|---|---|---|
| **1. Servo motion profile** | Arming writes Moving Speed 482 (5.76 rad/s) and Goal Acceleration 254 (38 rad/s²) to every servo. RAM only: a power cycle restores stock | Every 50 Hz goal is currently a step. Full forward at 80 ms stalls in **28% → 0%** of steps; peak torque falls ~30%. Cost: goal → joint lag ~30 → 70–85 ms |
| **2. Speed cap** | Steps never go below 80 ms; translation stroke is capped by step period (30 mm at 80 ms → 60 mm at 120 ms), scaling the whole twist so a curve keeps its radius. Pure turns are not capped | Faster settings stall and lose static support. Below 80 ms even a 0.1 command fails. With the cap, tripod and wave pass every direction at every speed setting |
| **3. Pressure delta clamp** | The contact pressure delta is clamped to int16 instead of wrapping | Past 32,767 counts (~8 hPa) a loaded foot read as a large negative delta on the host |
| **4. IMU stream** | New telemetry stream 14 `imu`, 20 Hz, 10 bytes: present/fresh, calibration, roll/pitch/yaw (cdeg), age | The BNO085 is read but only sent to the radio. In the sim, IMU tilt cuts heading error from 17° to 1° |

## Please decide
1. **Speed knob (Pot 1).** With the cap, the knob above 50% does nothing, and at full stick 120 ms walks faster (0.124 m/s) than 80 ms (0.094 m/s). Top speed was 0.19–0.22 m/s, but with the servos stalling. Should we remap Pot 1 to 120 → 93 ms, or have it set stride?
2. **Lag vs smoothness.** Is 70–85 ms of goal → joint lag acceptable for RC feel?
3. **IMU frame.** Are the BNO085 adapter's roll/pitch/yaw in the body frame? The stream passes them through unchanged.

## Compatibility
- No change to existing message layouts. The new stream adds one dropped-counter to `api_stats`, so a host older than this PR reads its last three fields one slot off. The updated Python decoder handles firmware with 12–15 streams.
- Protocol minor version left unchanged (additive; hosts detect the stream from the subscribe reply).
- Maintenance mode is untouched; `twist_sequence_test.py --profile 0 0` still gives stock servos for an A/B.
- RAM +24 bytes (30,548 / 32,768).

## Testing
- Firmware native: 634 passed, 1 skipped (new tests for the profile values, the cap, the clamp and the IMU encoder). `openrb150` and HIL images build.
- Two existing gait tests asserted uncapped strokes at fast settings; they now assert the capped ones.
- Companion: all pass. Protocol: the new tests pass. The 73 remaining failures are old test vectors that expect protocol version 3 and fail the same way on `main`.
- CI (`quality.yml`, run locally): firmware job passes; no new ruff or pyright findings. The protocol and companion jobs fail only on what already fails on `main` (see #1).
- Sim evidence: `mujoco_simulation/analysis/speed_cap.py` on our fork, branch `sim/mujoco-simulation` (not opened as a PR; happy to if you want the sim).
- **Not run on hardware.** The sim's servo model isn't fitted to these servos yet. The first robot check is a walk with and without the profile, read with `hexapod-cli analyze walk` (on our fork, branch `companion/session-tools`). Results will be posted here.

🤖 Generated with [Claude Code](https://claude.com/claude-code)

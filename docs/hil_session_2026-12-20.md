# HIL session 2026-12-20: Phase 2 sign-off run (`hexapod_src-22l.11`)

This follows Vitor's Phase 2 procedure (`tools/hil_phase2.md`, removed from the tree
in 67b0cc9; recover it with `git show 67b0cc9^:tools/hil_phase2.md`). Sections and
order are the same; commands are updated to today's CLI. Steps marked **[#2]** also
validate draft PR #2 (motion profile, speed cap, pressure clamp, IMU stream).

Board: **SparkFun MicroMod Teensy on the MicroMod Carrier V1.0** (PlatformIO env
`teensymm_v1_0`, pinout in `boards_1_0.md`). Firmware: Vitor's `georgy_test` as he wrote it
(main + #1 + #2 + his SIL fix); we flash it unmodified. Tools: branch `sim/on-vitor-firmware`
(identical `firmware/` and `protocol/`, plus companion and sim tools), worktree `~/hexapod-sim`.
**Stop on any unexpected motion, buzzing, heat or smell.** At all times:
- the RC transmitter is on, with the kill switch in reach;
- the 12 V DXL feed is fused and switched, and can be cut instantly;
- there is clear space around the robot;
- wear eye protection for the first powered steps.

Set once, in a terminal at `~/hexapod-sim/companion`:
```bash
PORT=/dev/ttyACM0          # check with: uv run hexapod-cli ports
```

Record for every step: time, PASS/FAIL, pack voltage, session file. Fill the table at
the end.

## 0. Preconditions

- [ ] `git -C .. rev-parse --short HEAD` → firmware hash: ________
- [ ] Native tests: `just firmware-test` (from the repo root; expect 661 passed, 1 skipped)
- [ ] Build: `just firmware-build teensymm_v1_0` (expect SUCCESS; RAM1 ~310 KB free).
- [ ] Flash with the robot mechanically safe and DXL power off: `just firmware-flash`
      (uploads through the Teensy Loader, `upload_protocol = teensy-gui`). If the board
      isn't found, press the MicroMod Teensy's program button once and retry.
- [ ] `uv run hexapod-cli status -p $PORT`: protocol/firmware identity, safety state `DISARMED`
- [ ] Phase 1 smoke: `uv run python ../tools/hil_smoke.py --port $PORT`. Check: HELLO ok,
      DXL power OFF, no watchdog misses, uptime advancing.
- [ ] Pack voltage at rest: ______ mV. Confirm the low-battery cutoff (`battery_min_mv`,
      default 10000) is above the pack's safe floor and below its loaded voltage.
- [ ] **[#2]** IMU visible: `uv run hexapod-cli stream imu -p $PORT`. Check the `present`
      flag, the `fresh` flag, and that roll/pitch change when the robot is tilted by hand.

## 1. Single leg (body clamped, one leg free)

- [ ] DXL power on. `uv run hexapod-cli dxl scan -p $PORT`: IDs 1–18. Note the table kind:
      legacy MX-28 (Protocol 1.0) or MX 2.0.
- [ ] All torque OFF, state `DISARMED`.
- [ ] Maintenance lock and estop path: `uv run hexapod-hil mode-safety --port $PORT`
- [ ] Single-joint and foot moves on leg 1: `uv run hexapod-hil leg-lab --leg 0 --port $PORT`.
      Check: direction correct for coxa, femur and tibia; stops at the min/max ticks
      (no hard-stop slam); present position follows goal; clamp/reach flags appear at
      the edges.
- [ ] Servo response, for the sim's servo model: `uv run python tools/analysis/joint_step_test.py
      --leg 1 --port $PORT --yes`. Note the dead time ______ ms and rise time ______ ms.
- [ ] Release the lock: torque OFF, back to `DISARMED`.

## 2. Suspended full robot (all feet clear of every surface)

- [ ] DXL scan shows all 18 servos with correct profiles.
- [ ] Arm by RC: `DISARMED → ARMING_CHECKS → STAND_READY`.
- [ ] **[#2]** Arming wrote the motion profile. Check two things:
  - no `DxlWriteFailed` warnings in the companion's event strip (or in `export-report` of a session recorded while arming);
  - spot-check one servo: `uv run hexapod-cli dxl get 1 moving_speed -p $PORT` → 482 (and `goal_acceleration` → 254); on MX 2.0 servos read `profile_velocity` → 240.
- [ ] Stand: smooth, symmetric. Sit: controlled descent.
- [ ] Each gait at the **lowest** speed (Pot 1 at 0): tripod, ripple, wave. Check phasing,
      no over-temperature, goal vs present tracking, no clamp storms.
- [ ] Record one suspended run for the log review:
      `uv run hexapod-cli log -p $PORT --seconds 30 --name suspended`
- [ ] Disarm: torque OFF, `DISARMED`.

## 3. Low-speed ground gait (flat, non-slip floor)

- [ ] Arm and stand: stable stance under its own weight.
- [ ] Foot sensor calibration (part of `hexapod_src-nxi.5`):
  - [ ] record 5 s with the robot on the stand, feet in the air: `uv run hexapod-cli log -p $PORT --seconds 5 --name air`;
  - [ ] record 5 s standing on the floor: `uv run hexapod-cli log -p $PORT --seconds 5 --name stand`;
  - [ ] `uv run hexapod-cli contact suggest data/sessions/<air> data/sessions/<stand> --apply`;
  - [ ] save the thresholds in Robot Config → Foot sensor calibration.
- [ ] Walk forward at minimum speed for ~1 m. Check: no dragging or tipping, body
      roughly level, servo temperature and load in range, and RC forward/lateral/yaw respond correctly.
- [ ] **[#2]** Profile A/B, in maintenance mode, ~67 s each:
  - [ ] with the profile: `uv run python tools/analysis/twist_sequence_test.py --port $PORT --yes`;
  - [ ] stock servos: `uv run python tools/analysis/twist_sequence_test.py --port $PORT --yes --profile 0 0`;
  - [ ] tape-measure where it ends up after the forward leg (forward mm, left mm, yaw deg): ______.
- [ ] **[#2]** Speed knob: from Pot 1 at 50%, turning it further must not make the
      walk faster (that's expected with the cap). Note what you observe.
- [ ] If the foot sensors are calibrated: enable contact detection. Check that
      `contact_state` transitions look right per foot, and that disabling it falls back to the
      nominal gait.
- [ ] Disarm: safe stop.

## 4. Fault injection (suspended first)

For each fault, check three things: the robot stops safely, telemetry shows the right
`FaultReason`, and recovery needs the documented action.

- [ ] RC kill during a walk → `ESTOP` / `RcKill`, torque off; releasing returns to `DISARMED`, which needs a re-arm.
- [ ] Transmitter off → `ESTOP` / `RcLinkLost`.
- [ ] Host estop: `uv run hexapod-hil estop --port $PORT` → `ESTOP` / `HostEstop`.
- [ ] Unplug one servo's cable while armed → `FAULT_HARD` / `DxlHardware`, latched; clears
      only with `uv run hexapod-cli safety clear-fault -p $PORT` once reconnected.
      (The 2026-06-29 audit says DXL hard faults weren't wired to the safety machine yet;
      record exactly what happens.)
- [ ] Disconnect a foot sensor or the mux → contact features auto-disable with a reason;
      default gait still usable.
- [ ] Maintenance lock expiry: stop a maintenance script mid-run (Ctrl-C) → lock
      revoked, back to `DISARMED`.
- [ ] Low battery: only if `battery_min_mv` can be raised safely; else record "not run".
- [ ] Watchdog: no safe trigger available; record "not run".

## 5. Telemetry log review

- [ ] `uv run hexapod-cli stream-stats -p $PORT`: subscribed streams have non-zero
      `emitted`, and `dropped`/`tx_backlog` stay low.
- [ ] For each recorded session: `uv run hexapod-cli analyze walk data/sessions/<session>`.
      Check stream gaps, goal → joint lag, contact shares, loads and temperatures, and battery sag.
- [ ] **[#2]** A/B: compare `analyze walk` for the two twist sequences (lag, tracking error,
      peak load), and `analyze odometry <session> --truth <fwd> <left> <yaw>` against the tape.
- [ ] `uv run hexapod-cli export-report data/sessions/<session>` for the ground run.

## Sign-off

| Section | PASS/FAIL | Operator | Time | Session file | Notes |
|---|---|---|---|---|---|
| 0 Preconditions | | | | | |
| 1 Single leg | | | | | |
| 2 Suspended | | | | | |
| 3 Ground | | | | | |
| 4 Fault injection | | | | | |
| 5 Log review | | | | | |

After the session:
- File every defect or surprise as a beads issue.
- Post the [#2] results on PR #2.
- Send this file to Vitor as evidence for `hexapod_src-22l.11`. He closes it, not us.

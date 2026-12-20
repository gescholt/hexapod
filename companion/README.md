# Hexapod Companion

macOS development console for the OpenRB-150 hexapod. Provides a PySide6 GUI and
a scriptable CLI over the USB serial protocol, plus session logging for offline
analysis. The transport/protocol/data/theme layers are UI-independent, so the
CLI and tests run without Qt or hardware.

## Requirements

- Python `>=3.10,<3.14` (PySide6 wheels; pin with `uv python pin 3.12` if needed)
- [uv](https://docs.astral.sh/uv/) for environment management
- [just](https://github.com/casey/just) (optional, for the task runner)

## Project-local Developer Environment

```bash
cd companion
uv sync --extra dev      # or: just sync
```

This installs the companion package together with the local `hexapod-protocol`
path dependency in editable mode.

## Local macOS Command Install

For a source-based developer install that provides commands outside the project
directory, run this from the monorepo root:

```bash
uv tool install --editable ./companion --with-editable ./protocol/python
```

This installs the current checkout and its unpublished local protocol dependency
into one uv-managed tool environment. It provides:

```text
hexapod-companion  # PySide6 desktop application
hexapod-cli        # command-line client
hexapod-hil        # output-disabled HIL helper
```

If uv reports that its tool bin directory is not on `PATH`, run
`uv tool update-shell` once and start a new shell. Verify the installation
without a robot:

```bash
hexapod-cli --help
hexapod-cli ports
```

Use `uv tool uninstall hexapod-companion` to remove this tool environment. This
is intentionally an editable developer installation, not a signed standalone
macOS app. When package metadata changes, rerun the install command.

Build source and wheel artifacts for local packaging validation with:

```bash
just companion-package
```

The artifacts in `companion/dist/` are checked for buildability in CI. Because
the protocol package is a local monorepo dependency, use the editable install
above for a developer machine instead of treating the wheel as a public
standalone installer.

## Run

```bash
just launch              # PySide6 app (Dracula dark theme)
# or
uv run hexapod-companion
```

CLI:

```bash
uv run hexapod-cli ports                       # list serial ports
uv run hexapod-cli status                       # handshake + firmware status
uv run hexapod-cli stream health,servo_status   # live telemetry
uv run hexapod-cli log --streams servo_status   # record a session
uv run hexapod-cli stream-stats                 # firmware emit/drop counters
uv run hexapod-cli export-csv data/sessions/<session> \
  --signals health.battery_mv,servo.1.position
uv run hexapod-cli export-report data/sessions/<session>
```

When the Jetson owns the OpenRB-150 USB device, the same CLI and desktop app
can connect through its authenticated TCP relay instead of a local serial port:

```bash
uv run hexapod-cli status \
  --port 'tcp://<jetson-host>:5555?token=<relay-token>'
```

Enter the same endpoint in the editable field under **Dashboard > Connection**
for the desktop app. Start the relay and review its single-client and
trusted-network constraints in the [Jetson bridge guide](../jetson/README.md#mac-tcp-relay).

## Desktop workflows

The desktop app groups tools by operator task instead of exposing every
implementation page in the navigation rail:

- **Dashboard**: connection, robot readiness, safety, and authority.
- **Operate**: gait testing, contact/leveling, and torque-off passive posing.
- **Configure**: Foot IK, DXL Commands, fixture calibration, Robot Config, and
  verified DXL settings. DXL Commands scans the bus and creates one generic row
  per discovered servo ID; it does not depend on the configured leg map. It
  supports explicit single-servo Set actions and one-click submission of
  multiple staged positions; typing never sends a target by itself.
- **Analyze**: live/replay trends and one Pose screen with 2D and 3D modes.
- **Diagnose**: foot-sensor hardware, radio/link health, protocol faults, and
  offline OpenLog card recovery.

The global bar keeps DXL power, mode, authority, RC, battery, and emergency
stop visible in every workflow. Prepare Maintenance once in a Configure screen;
the app acquires the lock, powers the bus, and scans servos automatically.

## Session exports

Open a recorded session in **Analyze > Trends** replay mode, check the signals to
export, then use **Export selected CSV**. The CSV preserves the host and robot
timestamps and leaves unrelated stream columns blank rather than interpolating
between different telemetry rates. **Export session report** writes a text
summary of stream counts, recorded events/faults, and per-servo voltage,
temperature, and hardware-error observations.

The same artifacts are available without Qt through `export-csv` and
`export-report`; their default output paths are `selected_signals.csv` and
`session_summary.txt` within the session directory.

## Walking analysis

`hexapod-cli analyze` reads a recorded walk (no hardware) and answers what a
ground or suspended test needs right after the run:

```bash
# record: a scripted twist sequence (forward, back, sideways, turns, curve)
uv run python tools/analysis/twist_sequence_test.py --dry-run   # plan only
uv run python tools/analysis/twist_sequence_test.py --yes       # drive + record
# or any session with joint_state, servo_goals, servo_status, contact_state, health
# servo step response + sine sweep on one leg, robot on a stand (feet in the air)
uv run python tools/analysis/joint_step_test.py --leg 1 --yes

uv run hexapod-cli analyze walk data/sessions/<session>
uv run hexapod-cli analyze odometry data/sessions/<session> --truth 600 -20 3
uv run hexapod-cli analyze contact-timing data/sessions/<session> \
  --video feet.csv --sync 512 --fps 240
```

- `walk`: stream rates and gaps on the robot clock, host-vs-robot clock drift
  and USB jitter, how late the joints follow their goals (best-fit delay) and
  the remaining tracking error per joint role, contact state shares per foot,
  servo load / temperature / errors, battery sag.
- `odometry`: leg odometry from the measured joint angles, compared with the
  end pose measured on the floor (`--truth forward_mm left_mm yaw_deg`). Planted
  feet come from the commanded swing phase (servo goals through the firmware's
  leg kinematics, shifted by the fitted servo delay); `--planted contact` uses
  the firmware contact states instead, for comparison. With no IMU, roll and
  pitch are held by assuming one flat floor (each landed foot is recorded at
  the first stance's floor height); `--uneven` drops that on terrain.
- `contact-timing`: touchdowns and lift-offs read off slow-motion video
  (`frame,leg,event` CSV, legs 1..6, `down`/`up`) against the firmware contact
  states. `--sync FRAME` ties the frame where a leg first visibly moves to the
  first motion in `joint_state`; `--sync FRAME:ROBOT_S` gives the robot time
  directly, and a second sync also fits the video frame rate.

`joint_step_test.py` holds the present pose, ramps every joint to centre, then
steps the leg's femur and tibia (0 -> +A -> 0 -> -A -> 0 for A = 10, 30, 60 deg)
and runs a 0.5-5 Hz sine sweep, one event per step; it prints dead time, rise
time, overshoot and settled error per step at the end, for a servo-model fit
(stiffness, damping, delay).

`twist_sequence_test.py --profile RAD_S RAD_S2` also sets each servo's motion
profile (Moving Speed / Goal Acceleration on Protocol 1.0, Profile Velocity /
Acceleration on MX 2.0; RAM only) before walking, for an A/B against stock
servos; `--profile 0 0` puts stock servos back without a power cycle.

`data/leg_kinematics.py` mirrors the firmware leg IK/FK in Python
(foot tip in body frame B from joint angles and the robot config).

## Contact thresholds

The foot contact thresholds (near, touch, load) default to 0, which leaves
contact sensing off. `hexapod-cli contact suggest` derives them from what each
foot reads:

```bash
# 1. robot on a stand, feet in the air and still: zero the pressure baseline,
#    then record the feet
uv run hexapod-cli contact calibrate
uv run hexapod-cli log --streams i2c_sensors_raw --rate 50 -s 5 --name air
# 2. robot standing on the floor on all six feet
uv run hexapod-cli log --streams i2c_sensors_raw --rate 50 -s 5 --name stand
# 3. suggestions per foot; --apply sets them live for a test walk
uv run hexapod-cli contact suggest data/sessions/<air> data/sessions/<stand> --apply
```

Per foot: touch = 30% and load = 60% of the pressure standing adds (each at
least 6 sd of the air noise), near = halfway between the air and floor
proximity. A foot whose readings don't separate air from floor gets no
suggestion and a reason. `--apply` is live only: save the values in
**Robot Config > Foot sensor calibration**. Then check them with a walk and
`hexapod-cli analyze walk` (contact shares) or `analyze contact-timing`.

## Calibration workflow

Use **Configure > Robot Config** for persistent calibration data. It loads the
complete OpenLog-backed `RobotConfig`, so servo, geometry, and foot-sensor
changes share one candidate diff, validated save, read-back verification, and
JSON export path.

1. Select **Prepare Maintenance**. The app acquires the lock, powers the DXL
  bus, and scans servos before enabling maintenance actions.
2. Load the config, edit the servo map and leg geometry in their displayed
  units, then use **Diff vs loaded** to inspect the fixed-point values that
  will be stored.
3. With each foot unloaded and raw sensor telemetry current, use **Copy live
  pressure baselines**. Set nonzero near/touch/load thresholds, keep `load >=
  touch`, and enable only calibrated feet.
4. Use **Save & verify**. The app stages and validates the candidate, verifies
  torque off for every configured servo, commits to OpenLog, reloads the
  config, and compares the complete encoded payload before reporting success.
  Export JSON to archive the complete calibration.

The **Operate > Contact** page can apply thresholds and re-zero an estimator at runtime
for bench tuning. Those runtime commands are not persistent; copy the chosen
values into Robot Config and save them to retain the result
over a power cycle.

## Test / lint

```bash
just test                # QT_QPA_PLATFORM=offscreen uv run pytest
just lint                # uvx ruff check
just fmt                 # uvx ruff format
```

## Layout

Flat `src/` layout — modules are top-level imports (`import transport`, `import
data`, ...), no extra package folder. `src/` is on the path via the editable
install and `[tool.pytest.ini_options] pythonpath`.

```
src/
  transport/        frame extractor, serial/TCP links, threaded protocol client
  data/             session logger + raw replay, exports, walking analysis
  theme/            Dracula palette + Qt stylesheet
  models/           hexapod pose model (forward kinematics for the viewer)
  services/         Qt bridge over the protocol client (signals)
  ui/widgets/       nav rail, safety bar, event strip, emergency stop,
                    status badges, servo table/detail, hexapod view
  ui/pages/         Dashboard, Operate, Configure, Analyze, and Diagnose tools
  app.py            PySide6 entry point  (hexapod-companion)
  main_window.py    nav rail + safety bar + pages + event strip shell
  cli.py            Typer CLI            (hexapod-cli)
tests/              hardware-free unit + UI smoke tests
```

A `.envrc` (direnv) auto-syncs and activates the environment on `cd companion`
— run `direnv allow` once to enable it.

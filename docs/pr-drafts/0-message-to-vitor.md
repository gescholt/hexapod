Hi Vitor,

I opened two draft PRs from my fork (`gescholt/hexapod`), #1 and #2. Both are small and can be reviewed commit by commit:

- **#1. `main` doesn't build** (4 lines). `GoalPosition` is used in the firmware and the companion but never defined, so `openrb150` doesn't compile, no native test builds, and one companion test fails.
- **#2. Movement fixes found with a physics sim** (~470 lines, on top of #1):
  - **servo motion profile written at arming:** no more servo stall at full speed in the sim;
  - **speed cap that keeps the gait within what the servos can follow;**
  - **foot pressure no longer wraps negative under load;**
  - **IMU orientation sent over USB** as a new telemetry stream.

  It has three questions for you, starting with the speed knob, which needs remapping after the cap.

Neither has run on the robot yet. We'll test #2 on the robot this afternoon and post the results on the PR.

FYI, CI on `main` is red, independently of these PRs. The firmware doesn't compile (#1 fixes that). On top of that, 76 protocol tests expect protocol version 3, and ruff reports findings in protocol, companion and jetson. Each PR says which failures it inherits. GitHub also needs you to approve the CI run for PRs from a first-time contributor.

Two more pieces are ready if you want them. Tell me and I'll open them:

- **C. Companion tools for after a test walk:** `hexapod-cli analyze walk / odometry / contact-timing`, and `hexapod-cli contact suggest`, which gives the foot sensors real thresholds (they default to 0, so contact sensing is off).
- **D. A MuJoCo physics simulation** that runs the firmware's own gait and contact code. It's where #2's numbers come from. It's large (~12k lines plus reference data).

One last thing. I wrote a short `CONTRIBUTING.md` on how we could work together (branch names, commit format, draft PRs, only you merge, what AI agents may do). It's on my fork, branch `docs/contributing`. Could you read it and tell me what you'd change, before I send it as a PR?

Georgy

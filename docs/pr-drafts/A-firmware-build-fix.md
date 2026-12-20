# firmware: define the missing GoalPosition servo parameter (main does not build)

**Branch:** `firmware/goal-position-param` · 1 commit · 4 lines

## What this contributes
`main` builds again. `1eecca7` uses `LogicalParam::GoalPosition` (firmware) and `api.DXL_PARAM_GOAL_POSITION` (companion), but neither was ever defined. As a result:
- the `openrb150` firmware does not compile;
- no native firmware test builds;
- `test_generic_dxl_positions_write_all_goals_before_torque` fails in the companion.

This PR adds the two missing definitions.

## Change
| File | Change |
|---|---|
| `firmware/openrb150/src/dxl/dxl_params.h` | `GoalPosition = 24`, `Count = 25`. The addresses already in `dxl_params.cpp` are unchanged: legacy 30 (u16), MX 2.0 116 (u32) |
| `protocol/python/hexapod_protocol/api.py` | `DXL_PARAM_GOAL_POSITION = 24`, `DXL_PARAM_COUNT = 25` |

## Testing
- Firmware native tests: 624 passed (before: none compiled). `openrb150` and HIL images build.
- Companion: all pass (before: one failure).
- CI (`quality.yml`, run locally): this makes the firmware job pass. The protocol and companion jobs still fail on things already on `main` that this PR doesn't touch: 75 old protocol test vectors (they expect protocol version 3), and ruff findings (protocol 47, companion 264, jetson 37).

**If your local copy already uses a different wire value, keep yours and close this.**

🤖 Generated with [Claude Code](https://claude.com/claude-code)

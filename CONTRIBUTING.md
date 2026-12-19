# Contributing

How we work on this repository together. The engineering and safety rules are in
[AGENTS.md §1](AGENTS.md#1-non-negotiable-project-rules); the quality gates are in
[docs/developer_guide.md](docs/developer_guide.md#local-quality-gates). This file
covers the rest: repositories, branches, commits, pull requests and documentation.
The rules apply to people and AI agents alike.

## 1. Repositories

| Remote | Repository | Role |
|---|---|---|
| `upstream` | `vitormhenrique/hexapod` | The project. Changes reach it **only through pull requests**; nobody pushes to it directly |
| `origin` | the contributor's fork | Where branches are pushed and pull requests come from |

Use one clone per person. For parallel work, use `git worktree add ../hexapod-<topic> <branch>`,
not a second clone. Remove the worktree once its branch is merged.

```bash
git remote set-url --push upstream DISABLED-open-a-pull-request   # recommended guard
```

## 2. Branches

- `main` mirrors `upstream/main` exactly. Never commit to it. To sync:
  ```bash
  git fetch upstream && git switch main && git merge --ff-only upstream/main && git push origin main
  ```
- One topic per branch, started from a freshly synced `main`. Name it `<area>/<topic>`,
  where the area is one of `firmware`, `protocol`, `companion`, `sim`, `ros`, `jetson`
  or `docs`. Example: `companion/walk-analysis`.
- Rebase onto `main` before opening a pull request. Only force-push a branch under
  review (`--force-with-lease`) if you tell the reviewer.
- No work stays uncommitted past a session. Commit it to the branch, as a WIP commit if
  needed, and push it to `origin`.

## 3. Commits

- Subject: `<area>: <imperative summary>`, at most 72 characters. Example:
  `companion: add leg odometry analysis`.
- Body: *why* the change was made, plus anything a reviewer can't see from the diff.
- One logical change per commit. Its tests and docs go in the same commit.
- Never commit secrets, local session data (`data/sessions/`), virtualenvs, build output,
  or generated files over 500 KB. Reference data must be named in the pull request.

## 4. Pull requests into upstream

1. **Small and single-topic.** Aim for under about 1,000 lines of reviewed code; lockfiles
   and data don't count. Split larger work into a sequence of PRs that each stand alone.
2. **Open as a draft.** Mark it ready only after both of us have read it.
3. **Description**, in this order and to the point:
   - **Summary**: what it adds, in 2–3 lines.
   - **Why**: the problem it solves.
   - **What changed**: one line per file or folder, in a table.
   - **Changes outside the area**: anything touching shared code, and whether defaults
     or behaviour changed.
   - **How to try it**: commands that run from a clean checkout.
   - **Testing**: suites run and their results; failures that already exist on `main`,
     shown to fail there too; and what has *not* been run on hardware.
   - **Open questions** for the reviewer.
4. **Firmware, protocol and safety-related changes** need hardware-in-the-loop evidence,
   or must say plainly that none has been gathered. Protocol changes stay
   backwards-compatible (AGENTS.md §1.2).
5. Only the upstream maintainer merges into upstream. Nobody merges their own PR.

## 5. Documentation

- Every new top-level folder has a `README.md` with the commands to set up, test and run it.
- New user-facing commands are documented in the README of the component they belong to,
  in the same PR. Add a `just` recipe when the command is used often.
- `AGENTS.md` files describe layout and conventions for agents; keep them in step with the code.
- Write docs short and concrete: commands, numbers, and what is or isn't supported.

## 6. Tests

- Before opening a PR, run the suite of every area you touched. Run `just check` if you
  touched firmware, protocol or companion.
- New behaviour comes with a test that runs without hardware where possible.
- Don't hide a failing test. Fix it, or mark it as an expected failure with a reason and
  a tracking issue.

## 7. Work tracking

Track work in Beads (`bd`), as described in AGENTS.md §2. Don't use Markdown TODO lists.

## 8. AI agents

Agents follow every rule above, and in addition:

- They commit and push only to branches on `origin`.
- They open, update or comment on upstream pull requests only with explicit approval
  from a person, given in that session.
- They never delete branches, worktrees or clones before checking for unpushed work.

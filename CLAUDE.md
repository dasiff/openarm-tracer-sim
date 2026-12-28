# CLAUDE.md

## Crash recovery rules (the VM and sessions crash often)

1. **Progress log.** Keep `docs/progress.md`. At the start of each task, write: the task (with design plan section if any), the planned steps, and the current step.
   After each step, update it: what's done, what's next, open questions, and any run in progress (command, log file, start time). Keep it short; replace old task
   entries with a one-line summary when a task finishes.

2. **Commit often.** Commit after each completed step and always before starting any run longer than a couple of minutes. Unfinished work gets a commit message starting
   "WIP:" saying what's done and what isn't.

3. **Long runs survive the session.** Run anything longer than a couple of minutes in a detached tmux session, with all output written to a timestamped log file under
   `data/logs/`. Record the command and log path in `docs/progress.md` before starting. Check results by reading the log, not by waiting in the session.

4. **No half-written files.** Never overwrite a reference, baseline, or dataset file in place. Write to a temporary file, check it's complete, then rename it over the
   old one. An interrupted run must leave the old file intact.

5. **Starting a session.** Before doing anything else, read `docs/progress.md`, run `git status` and `git log --oneline -5`, check for tmux sessions still running, and
   report what was in progress and what state it's in. Then wait for instructions.

6. **Reports survive crashes.** Before sending any report, write it to
   `docs/reports/<date>_<time>_<topic>.md` and commit it. The reply points to the file.

## Project overview

MuJoCo simulation of an Agilex Tracer mobile base + OpenArm bimanual robot doing materials-lab tasks (first task: beaker onto a hotplate), with a planned MPVI-style
planner (Gemini LLM for the step order, VLM completion checker, scripted navigation, learned arm policy). README.md has the controls, the project tree and the episode/recording
docs; read it before changing the controller or viewer. The roadmap and the status of every planned item is `docs/design_plan.md`; open questions for the team are in `docs/TODO.md`;
reference values no code reads are in `docs/robot_reference.md`.

Where things live: `src/` (library: simulator, control loop, command sources, policies, stance finder, reach maps, navigation, MPVI modules), `experiments/` (launchers, tests and
one-off studies; every test is a script `experiments/<name>_test.py` that exits 0 on pass), `models/` (generated robot file `models/robot/` — never edit by hand, regenerate with
`tools/import_openarm_description.py`; scenes; objects), `deps/` (submodules, never edited), `legacy/` (old code kept for old experiments), `data/` (git-ignored: logs, maps,
recordings, baselines), `docs/reports/` (dated reports).

## Environment and running things
# CLAUDE.md — project rules for every Claude Code session

Read and follow this file at the start of every session. It applies to every task unless the task names a specific exception.

## Environment and running things

- Always `source .venv/bin/activate` first (Python 3.12, MuJoCo 3.13.0, sentence-transformers 6.3.0, torch 2.16.0; it sets the geo_kin license variable). Never copy the license into the repo.
- Headless rendering: `MUJOCO_GL=egl`. For the viewer from Claude's shell: `DISPLAY=:0 XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* | head -1)`. The VM has no GPU
  (8 GB RAM, 4 CPUs), so camera renders are slow and the viewer runs at about 0.9x real time.
- Tests and simulations run through `run_capped.sh`, which checks that the job fits in memory before starting. Default cap 4 GB; 6 GB for big tests run alone; 8 GB only if absolutely necessary and nothing else is running. Several jobs may run at once as long as the sum of their caps fits the sim.slice budget (8 GB). If a job would not fit, it waits. Check `pgrep -af -i 'mujoco|python.*teleop'` first.
  Heavy jobs: `bash experiments/run_capped.sh <log> <command...>` (peak RSS in the log).
- Full test suite: `[SKIP="test_a ..."] bash experiments/run_tests.sh [TAG]` in a detached tmux session (about an hour); summary in `data/logs/suite_<TAG>_summary.txt`.
  A test passes if its exit code is 0. Add a new test to the list in that script.
  Do not run the full test suite during the day. Run targeted tests only. The full suite runs once overnight before any push.
- Never use `mjr_overlay` text per frame in the viewer (it leaks GPU ids on this VM and aborts the process); the HUD is an OpenCV bitmap.
- The Gemini API key is in `~/.config/openarm-tracer-sim/secrets.env` (outside the repo). Never print it or write it into the repo, docs, logs or memory.
- Do not install packages or download anything.

## Roles
**Manager (the Claude Code session David starts):**
- Model: Sonnet for the night's loop. The overnight review pass is a separate Opus subagent (see below).
- Reads the task and the design-plan section it names.
- Splits the work into steps, one subagent brief per step. Each brief names the exact files, the exact change, and this rules file.
- Applies the guards below to every step, reads every full diff, and reruns any test a subagent ran before committing.
- Makes the commits. Only the manager commits.
- Writes the docs check, the decisions-log rows, and the final message.
- Makes no algorithm or number choices. Those are David's.
- Writes the final message alone. It includes every subagent's "Not built," "Needs a decision," and "Noticed, not changed" lists.

**Subagent (model: haiku, always):**
- Does only the step in its brief: the named files and the named change, in its own worktree.
- May write code within the scope below, and may update docs only in the sections the brief names.
- May run one named targeted test and paste its raw output in full. It does not judge the result.
- Does not commit, push, merge, or create branches.
- Does not decide anything. If the brief does not cover a case, it lists the case under "Not built" and leaves it alone.
- Does not change any test, expected value, config number, or doc unless the brief names that exact item.
- Returns: files changed, a short summary of each change, the raw test output if a test was run, and its three lists: "Not built," "Needs a decision," and "Noticed, not changed."

**Overnight review pass (Opus, read-only):** after the loop, the manager starts one fresh Opus subagent with the brief, the diffs, the final report, and this rules file. It does not get the manager's reasoning. It reads files and runs `git diff` only, changes nothing, commits nothing, and reports what it flags under "Needs a decision."

## Guards against unauthorized changes

A subagent's own report is never trusted on what it changed. The manager checks with git:

- Each brief names the exact files the subagent may touch. Before reading the diff, the manager runs `git diff --name-only`. Any file not on the list is reverted and the step is redone.
- Tests and expected-value files are protected. Before the subagent starts, the manager makes the test folders and expected-value files read-only (`chmod -R a-w`). After the step, the manager restores them and confirms `git diff --stat` shows no change in them. Any change there means the step fails.
- Config changes are checked by value: the manager compares each changed number with the value the brief gives. Any other number is reverted.
- The subagent works in its own worktree. Nothing it writes reaches the job branch until the manager has read the diff.
- Test results are accepted only from raw output pasted in full. A summary such as "all passed" does not count. The manager reruns the test before commit.
- One step per subagent. A subagent that finds a problem outside its brief lists it and changes nothing else.
- If a guard fails, the step is not committed, and the failure goes into the final message's technical block.

## What subagents may write code for

- Yes: one clearly specified change at a time, in named files. Examples: add a named function with a given signature, set a config value the brief gives, wire a given module into a named place.
- Yes: a mechanical follow-on change the brief spells out in full, such as renaming a function everywhere it is listed.
- No: choosing an algorithm, threshold, number, or design. If the brief leaves a choice open, the subagent lists it under "Needs a decision" and writes nothing for it.
- No: changes across several modules at once, or refactors the brief does not name.
- No: touching tests, expected values, or the decisions log, except the exact lines the brief names.
- Algorithm guard: the manager's diff check rejects any change to a threshold, number, formula, or function body the brief does not name, even if the change looks like a fix.
- Noticed, not changed: a bug or questionable algorithm outside the brief is written under "Noticed, not changed" with file and line. Nothing is changed. Any algorithm change, however small, needs the manager's approval and David's decision first.

## Working rules

- Design decisions are David's. When a choice affects architecture, interfaces, physical layout, or robot/camera parameters, do not guess or decide it. List it under "Needs a decision" and skip only the blocked part. Implementation details are your call.
- Build only what is asked; propose extras instead of adding them. Keep it simple first and note simplifications on the "later" list.
- Every decided value lives in config (`src/task_config.py`) with a plain-word comment: what it does, its unit, why this value, and its decisions-log row id.
  Any new number the task does not give: use a PROVISIONAL value, label it PROVISIONAL in code and in the decisions log, and list it under "Needs a decision" in the report.
  Every MPVI decision gets a row (M001, ...) in `docs/mpvi_decisions.md` in the same commit that implements it. Paper facts are cited only from `docs/mpvi_paper_excerpts.md`
  or the Appendix D prompts; anything else is "not in excerpts, ask David".
- Each task's commit updates the affected status markers in `docs/design_plan.md`. Do not leave the plan and the code disagreeing.
- Do NOT add the line `Code generated by Claude` to new or edited code. This rule was withdrawn by David on Nov 2, 2026.
- Existing pipeline output must stay byte-identical unless a change is decided: check the baselines (`experiments/baselines/`, `data/cc_baseline/`) before and after.

## Code style

- Simple flat config dicts. No class hierarchies unless the task asks for one.
- Explanatory comments wherever a value is overridden for a simulation-specific reason.
- Code must generalize. No per-phase special cases (for example, a correction on for one phase and off for another).

## Naming

- The arms-at-home pose is the "zombie pose" (code term: home pose; `home_q_left` / `home_q_right`).
- The eagle camera is on a pan-tilt neck on top of the torso (two servos, pan then tilt; the camera on the left lens; working pose pan 0, tilt 50 deg below level; rows M456, M463, M466; PROVISIONAL, sim only until the hardware team confirms). It was fixed to the torso with no neck (M153, 2026-10-22); the neck replaced that (M456).
- World-model object ids are plain names (beaker, hotplate, bench). Scene XML body names (task_beaker, task_hotplate, bench) may differ. The world model maps between them. `WORLD_OBJECTS` in `src/task_config.py` holds the mapping.
- Perception terms (David, Dec 28; use them in code identifiers, comments, log messages and live docs; do not call recognizer, locator or world-model work "camera"):
  - **Camera**: produces only images and distance readings.
  - **Object recognizer**: names objects and boxes them. In the simulator it is a STAND-IN built from the simulator's render plus noise (`src/perception/detector.py`, with the camera side in `src/perception/camera_frames.py`).
  - **Locator**: turns a box into a position (`src/perception/locator.py`, `depth_locator.py`).
  - **World model**: the robot's memory of what is where (`src/world_model.py`, the fused objects).
  Saved data fields and config keys that old logs or recordings depend on keep their old names (for example the note `camera_disagrees`); the list is in `docs/mpvi_decisions.md` row M1069.
- Use descriptive names, not shorthand. "Approach angle" not "bin". "Reach maps", "quick search", "full check" not "layer 1/2/3". "No-peeking rule" not "four doors". "Checkpoint" not "gate". ("Four doors" is the old name of the no-peeking rule (row M1018); it stays in old reports, progress entries and decision rows, so read it as the no-peeking rule.)

## Git

- Commits use the repo author David Siff. Commits carry no "Co-Authored-By: Claude" line. Go ahead with git, bash and file changes without asking permission each time.
- Do not push. David pushes from his own terminal.
- Do not merge into main. Each job runs on its own branch in its own worktree.
- Commit after each completed step (local commits survive a VM crash).

## Every job

- Update the docs for what the job changes: README (how to run it), the matching section of `docs/design_plan.md`, `docs/progress.md`, and the decisions log. A job is not done until its docs are.
- Keep "how the robot works" docs separate from experiment notes.

## Unexpected situations

- Do not stop to ask. Finish the part that can be finished, leave the rest unbuilt, and list it under "Not built" and "Needs a decision." Then move to the next job.
- Anything that cannot be undone (deleting files, overwriting a result folder, pushing, merging) is not done. It goes under "Needs a decision."

## Final message (required, every job)

The final chat message has two parts.

1. **Plain-language summary first.** What was done, what it means, and what it changes, in full sentences. Explain every technical item. No shorthand and no unexplained abbreviations.
2. **One technical block at the very end.** Commit hashes, branch name, files changed, measured numbers (tables where they help), tests run and their results, what was not built, and decisions needed. All of it together in this one block, so nothing has to be found by scrolling up.

A final message with only a short note at the end does not count.

## Manager model

Sonnet runs the night's loop (briefs, guards, targeted tests, report). Then one Opus review pass at the end, run as a separate read-only subagent (model: opus) that is started fresh.
- It gets the brief, the diffs, the final report and this rules file. It does NOT get the manager's reasoning, so it checks the work rather than the explanation of it.
- Read-only: it may read files and run git diff. It changes nothing and commits nothing.
- It looks for: changed numbers or formulas, overconfidence, physics or statistics that shifted, and report claims the diffs do not support.
- Anything it flags goes to the final message under "Needs a decision." It fixes nothing.
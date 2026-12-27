# Part G: backup readiness (read-only; nothing pushed, nothing changed)

Date 2026-12-27, measured at main 07b10e6a. Remote: `https://github.com/dasiff/openarm-tracer-sim.git` (HTTPS, credential helper "store"). `git ls-remote --heads origin main` answers
(network and sign-in work). `origin/main` is 7bdc9d02 (2026-12-22); local main is 314 commits ahead and 0 behind, so a push of main is a plain fast-forward.

## 1. What exists only on this machine

Commits on no remote branch anywhere: **179** (176 of them are on main).

| Branch | Commits not on any remote | Not in main | Note |
|---|---|---|---|
| main | 176 | - | Dec 22 to Dec 27 work: all of the Dec 25 loose-ends, two approved fixes, Shabbat Part 1, rows M1057-M1067, the margin, cards, facing, failing-tests and this report. (314 ahead of `origin/main` in total; the other 138 are already on other remote branches.) |
| hotplate-camera | 167 | 3 (e7b8a28f, 253b12a8, merge 9682ab73) | The camera-sourced hotplate. NOT merged (and not to be). Its 164 other commits are main's. |
| main-test-fixes | 21 | 0 | Already inside main. Only the branch label is local. |
| postplace-fix | 21 | 0 | Already inside main. Only the label is local. |
| p3g4-lost-only | 1 | 0 | Already inside main. Only the label is local. |

All other local branches (about 100) have their tip on a remote branch already.

Not in any commit at all:
- Worktree `~/projects/ot-diag-pp-h` has **staged and unstaged edits** in `experiments/pipeline_pick_place_run.py`, `src/perception/camera_frames.py`, `detector.py`, `log.py`, `source.py` and a new `sighting_diag.py` (6 files with content changes; the rest of the 11 status lines are the symlinked deps and assets). These exist only in that folder. They look like leftover work of branch `diag-post-place-h` (its tip, 493da24a, is on origin). Nobody should delete that worktree before David has looked at them.
- Worktrees `ot-diag-pp`, `ot-pp-fix`, `ot-hotplate-camera`: only my symlinks (`deps`, `assets/private`) show as changes, no content. `ot-hotplate-camera` also holds the uncommitted copy of the new Part A test.
- Git-ignored data on disk, never in git: `data/` 5.1 GB (safety_filter 2.5 GB, logs 1.2 GB, demo_record 1.1 GB, videos 189 MB, pick_end_20261215 92 MB, models 88 MB, camera_head 47 MB, recordings 17 MB), the `.venv`, and the files outside the repo listed in section 3.
- The new Part A test and the `run_tests.sh` edit are uncommitted until Part A's runs end.

## 2. Scan for secrets, private and licence-restricted files, and size

Scanned: the added lines of all 314 commits that origin does not have, plus the current tracked tree. Values were never printed.

| Check | Result |
|---|---|
| Gemini-style key (`AIza...`), OpenAI-style (`sk-...`), GitHub tokens (`ghp_`, `github_pat_`), AWS (`AKIA...`), Slack tokens, private-key blocks, in added lines | **none** |
| Assignments like `api_key = "<8+ characters>"`, `secret`, `password`, `token` in added lines | **0** |
| Files named .env, secret, credential, .pem, .key | **none** tracked. `secrets.env` lives in `~/.config/openarm-tracer-sim/`, outside the repo |
| Gemini key: tracked files that mention the *variable name* (README, design plan, `src/llm_gemini.py`, `src/task_config.py`, one test and two old reports) | name only; no key-shaped text anywhere |
| Licensed geo_kin artifacts | `.gitignore` excludes `*.whl` and `*license*.toml`; none tracked. The licence file is outside the repo |
| **Licence directory name in tracked text** | The environment snapshots (`experiments/baselines/manual_reference_*.environment.txt`, `docs/reports/pip_freeze_20261221.txt`, two housekeeping reports) contain the pip line `geo_kin @ file:///home/vboxuser/licenses/robot-danger-lab/geo_kin-0...whl`. It names a folder and wheel file (which is a licensed artefact) but not its contents. **Six of these files are already on origin; the one from Dec 24 (`manual_reference_20261224_828ed3b.environment.txt`) is new.** Decision for David whether the path is acceptable (see section 4) |
| `assets/private/` (face images) | ignored by `.gitignore` as a directory, never in history (checked all refs). Caution: in the linked worktrees it is a **symlink**, and a pattern ending in `/` does not match a symlink, so `git add -A` in a worktree would stage it. Always stage by explicit path (as the rules already say) or change the pattern to `assets/private` |
| Third-party code | three submodules (`deps/`), unchanged since origin (same commits), so a push adds nothing there. `LICENSE` is MIT, copyright "Georgia Tech Robotics Lab": someone should confirm that is the intended holder |
| Personal data | commit author and committer addresses are a personal gmail address (David Siff); they become public with a push if the repo is public. 128 tracked files contain `/home/vboxuser` paths (harmless) |
| Large files | largest tracked file 8.8 MB (`experiments/baselines/.../liftoff_ticks.csv`, three of about 8.5 MB, already on origin); **no blob over 2 MB in the unpushed history**; `.git` is 406 MB. GitHub's limit is 100 MB per file, so nothing blocks a push. `*.mp4` and `*.avi` are ignored |
| Is the GitHub repository private? | **Not checked** (I made no outward call beyond `ls-remote`). Check it in the GitHub settings before pushing the environment files |

## 3. Things a push does not save (copy by hand to a place David trusts)

- `data/` (5.1 GB, git-ignored): contains baselines the byte-identity checks use (`data/cc_baseline`, `data/pick_end_20261215`) and the test logs.
- `~/.config/openarm-tracer-sim/secrets.env` (Gemini key): a password manager, not git and not the same place as the data.
- The geo_kin licence directory `~/licenses/robot-danger-lab/` (licensed: keep inside whatever the licence allows; never in the repo).
- `~/projects/openarm-tracer-sim/assets/private/` (private images).
- The `.venv` can be rebuilt; it is not needed in a backup, but the exact versions are in `docs/reports/pip_freeze_20261221.txt`.
- The uncommitted edits in `~/projects/ot-diag-pp-h` (section 1).

## 4. Exact commands (nothing has been run)

Memory rule on file: push only when a feature or fix is complete, to `github.com/dasiff` over HTTPS, and David pushes from his own terminal.

```bash
cd ~/projects/openarm-tracer-sim

# 0. look first
git status --short
git fetch origin
git log --oneline origin/main..main | wc -l           # expect about 314
git diff --stat origin/main..main | tail -1

# 1. a safety copy of everything, in one file, outside the repo (private, never uploaded)
git bundle create ~/openarm-tracer-sim_$(date +%Y%m%d).bundle --all
git bundle verify  ~/openarm-tracer-sim_$(date +%Y%m%d).bundle

# 2. main (fast-forward, nothing is overwritten)
git push origin main

# 3. the unmerged camera branch as its own branch (a backup, not a merge)
git push origin hotplate-camera

# 4. optional: the three branch labels that are already inside main
git push origin main-test-fixes postplace-fix p3g4-lost-only

# 5. data and the secrets are NOT pushed. Copy them to a disk or machine of your choice:
rsync -a --info=progress2 ~/projects/openarm-tracer-sim/data/ /path/to/backup/data/
rsync -a ~/.config/openarm-tracer-sim/ /path/to/private/backup/openarm-config/
```

If a push is refused ("non-fast-forward") do not use `--force`: run `git fetch origin` and check what changed on origin first.

To take the Dec 24 environment file (licence folder name) out of the push, David would have to decide first; the files already on origin would stay. Options, not chosen: (a) push as it is,
(b) edit that one line before pushing, (c) make the repository private if it is public.

## Noticed, not changed
- `.gitignore` line `assets/private/` does not cover a symlink of that name (section 2).
- The `LICENSE` copyright holder (section 2).
- Worktree `ot-diag-pp-h` holds uncommitted work (section 1).

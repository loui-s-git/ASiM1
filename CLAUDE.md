# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this repo is

Git repo `loui-s-git/ASiM1` on GitHub. The user usually adds files through GitHub's web upload, so `origin` can be ahead of this clone: fetch before editing.

- `Franka_Dashboard_V18.py` + `Franka_Robot_V18.py`: current NiceGUI web dashboard, the main codebase, split in two files that must sit in the same folder. `Franka_Dashboard_V18.py` (~1,700 lines) is the digital twin and evaluation part and the one that is started; `Franka_Robot_V18.py` (~3,200 lines) is sorting and robot setup and is only imported.
- `drive_dimensions.csv`: datasheet values of 48 real drives (type, length, width, height = thickness, weight, shop link), the training data of the classifier.
- `train_drive_model.py`: reads `drive_dimensions.csv` with `pandas.read_csv` (only `type`, `height_mm`, `weight_g` via `usecols`), trains the classifier with scikit-learn and saves the fitted pipeline with joblib as `drive_model.joblib`. Rerun it (on the robot PC, same scikit-learn version as the dashboard) and commit the new `drive_model.joblib` whenever the data changes.
- `drive_model.joblib`: `{"model": sklearn pipeline, "points": training data, "note": description}`, loaded once at start from next to `Franka_Robot_V18.py`. It has to be copied to the robot PC with the `.py` files; a pickled pipeline needs the same scikit-learn version for training and loading (pinned in `requirements.txt`).
- `requirements.txt`: everything for dashboard and training: numpy, nicegui, panda-python (pinned to the robot PC), scikit-learn (pinned, see above), joblib, scipy, pandas.
- `README.md`: English terminal commands for the robot PC (including training), then the teach-in checklist for all 17 paths (which ones are needed depends on the selected drive types) (formerly `Teach_Ablauf_V18.md`). Update it when path semantics or command-line options change.
- `logs/`: session files copied over from the robot PC for analysis. The files there now (V17 session of 2026-11-23) are the wrong ones according to the user: do not use them as a basis for anything; wait for new logs. The `.gitignore` is GitHub's Visual Studio template, and its `[Ll]ogs/` rule keeps `logs/` out of git.

Referenced below but not in this repo (ask the user for a copy if you need one):

- `franka_sort.py`: original terminal tool (`teach` / `run`). The dashboard mirrors its defaults and the first 17 columns of its CSV (`CSV_FIELDS`); keep those compatible. Its `classify()` threshold rule is gone: the dashboard only classifies with the trained model.
- `franka_measure.py`: standalone grasp-and-weigh demo.
- `install_franka.sh`: Ubuntu setup (venv `~/franka_venv`, numpy + panda-python with bundled libfranka 0.9.2, realtime limits). It does not install nicegui.

## Where things run

The robot PC is Ubuntu (`/home/bloo52/Downloads`, Python 3.12, numpy, nicegui 3.19, panda-python 1.1.1, robot FCI at `172.16.0.2`). This Mac has Python 3.9 without numpy, nicegui or panda_py, so nothing robot-related runs here. Code is edited here and copied to the robot PC (both `.py` files); only the user runs it on the robot.

## Commands

On the robot PC:

```bash
source ~/franka_venv/bin/activate
pip install -r requirements.txt                 # once; install_franka.sh does not install nicegui
python3 train_drive_model.py                    # retrain drive_model.joblib
python3 Franka_Dashboard_V18.py                # opens http://localhost:8080 (worker view: /?view=worker)
```

There are no command-line options and no terminal output (on the user's request: bare bones). Robot IP and waypoints file are settings in the UI, everything else goes to the UI log and the session `.log`; `ui.run` binds to 127.0.0.1 on port 8080. Start it from the folder that holds `waypoints.json` and `drive_model.joblib`: the waypoints file, `dashboard_settings.json` and `logs/` are resolved relative to the working directory.

There are no tests, linters or build steps. The basic check on this Mac is a syntax check:

```bash
python3 -I -c "import ast,sys; [ast.parse(open(f).read(), f) for f in sys.argv[1:]]" Franka_Dashboard_V18.py Franka_Robot_V18.py train_drive_model.py
```

Deeper checks are possible with packages installed into a scratch folder (`pip install --target <dir>`, then `PYTHONPATH=<dir>`): pyflakes for undefined names and unused imports (both `.py` files are clean), and `nicegui==3.6.1` + numpy + `scikit-learn==1.6.1` (the newest for Python 3.9, same pin as on the robot) + scipy for a smoke test without robot. panda_py has no macOS wheel and is imported at module level, so put a stub package `panda_py` (with `fk`, `constants`, `controllers`, `libfranka`, `Panda`) plus a `panda_python-1.1.1.dist-info/METADATA` (for `importlib.metadata`) on `PYTHONPATH`. Then import the dashboard, construct `DashboardController`, build a `Page` inside a `ui.page` and call `_tick_fast()` / `_tick_slow()`. Failed updaters are collected in `Page._errors_reported`. That covers UI wiring only, never robot motion; `Controller._cycle` can also be run against a subclass that overrides the hardware calls (`_move_joints`, `_move_pose`, `_grip_move`, `_grasp`, `_gripper_state`, `_pose`, `_fresh_state`, `_mean_force`, `_descend_impedance`) and records the driven paths. pandas installs the same way for `train_drive_model.py`. Note that `python3 -I` ignores `PYTHONPATH`, so run these without `-I`.

For offline geometry checks (e.g. where a taught joint pose puts the TCP) use the DH table in section 3 of `Franka_Robot_V18.py` with flange 0.107 m, −45° about z and Hand TCP 0.1034 m; that matches `panda_py.fk` (which uses 0.21 m flange-to-TCP) within 0.4 mm.

## Versioning

Each release is a full copy of both files, named `Franka_Dashboard_V<n>.py` and `Franka_Robot_V<n>.py`. A new version changes both filenames, the filenames in both module docstrings, the `from Franka_Robot_V<n> import (...)` line in the dashboard, the robot module's start hint at its end and `APP_TITLE` (in the robot file). The split into two files happened inside V18 without a version bump; the single-file V18 is in git history (commit `05881b0`). Session logs record the version in their header, so check which version produced a log before reasoning about it against the current code. Behaviour changes are annotated inline as `# V<n>: <reason>`, usually with what was observed on the robot. The git commits are bulk uploads ("Add files via upload") with no description of the changes, so these comments remain the real change history; keep the convention.

## Dashboard architecture

Two files with sections separated by `# ═══ <n>. <name>` banners. The import goes one way only: the dashboard imports from the robot module, never the reverse.

- `Franka_Robot_V18.py` (sorting and robot setup): 1 constants (path model, statuses, labels, `STEP_SETS`, `CSV_FIELDS`, `LIMITS`, `STATUS` colours), 2 settings, 3 kinematics, 4 classification (`classify`, `rest_load`), 5 controller, 6 robot panels (`card()` and the `RobotPanels` mixin: input helpers, header, parameter sections, sorting-cycle card, teach-in, test drive, event log and their `_upd_*` methods).
- `Franka_Dashboard_V18.py` (digital twin and evaluation): 1 display constants (`THEMES`, `FONT`, `BENCH_DRAW_DROP`), 2 evaluation (`compute_metrics`, `_stats`, `DashboardController`), 3 web UI (CSS, fullscreen JS, `Twin`, `Page`), 4 main.

When adding code, put it by topic: anything that moves, sorts or configures the robot goes into the robot module; twin, telemetry, charts, KPIs, confusion matrix, results table, summary and worker view go into the dashboard. A name the dashboard needs from the robot module must be added to its import list (pyflakes finds the missing ones).

- **Controller vs Page.** One controller (created in `main()`) owns the robot, jobs, results and logs, shared by all browser tabs. It is a `DashboardController`, i.e. the robot module's `Controller` plus `summary_md()` (the base class only has a stub that raises). Each tab builds a `Page(RobotPanels)`, which never talks to the robot. `Page.__init__` creates the attributes and timers the mixin relies on, and `_tick_fast` / `_tick_slow` list the updaters of both files. It polls the controller with two `ui.timer`s (0.1 s and 0.5 s) and redraws only when a `ctrl.ver[...]` counter changed, so new state shown in the UI needs a `ver` bump.
- **Threading.** `run_job` allows one job thread at a time; every robot and gripper command runs under `hw_lock`. The telemetry thread reads state only when it gets the lock without blocking, because with panda_py ≥ 1.0 `get_state()` may call `readOnce()`. STOP sets the `abort` event; long operations must go through `_check_abort()` / `_sleep()` and raise `Abort`. STOP is a software stop, not a safety function.
- **Settings.** Every tunable is a field of the `Settings` dataclass, clamped by `LIMITS` (several limits come from the Franka manual: payload, 70 N grasp force, 80 mm travel, 30 mm/s). A background loop writes `dashboard_settings.json` within a second of any change. A cycle works on a copy, so changes apply from the next part. `Settings.load` has no migrations (removed with the bare-bones cleanup): unknown keys in the file are ignored, and a changed default only reaches an existing install if its key is missing from `dashboard_settings.json`, so add a migration again (with a `settings_version` bump) when that matters. UI fields are built with `RobotPanels._num` / `_text` / `_switch`; number and text fields commit only on Enter or blur.
- **Paths.** Taught joint paths live in `waypoints.json` (name → list of 7-joint lists, same format as franka_sort.py), backed up to `waypoints.json.bak` on the first save after each dashboard start. `waypoints_lift.json` stores the measured pose above the holder for the `to_weigh` link check. The path model is spread over module constants that must stay consistent: `PATHS` (always required), `TYPE_PATHS` (chain per selectable drive type), `ALL_PATHS`, `CLASS_TO_PATH`, `BENCH_PATH`, `HOME_PATH`, `BENCH_OUT`, `BENCH_REJECT`, `CHAIN_BEFORE`, `ROUTES`, `PATH_LABEL`, `PATH_HINT`, `PATH_CLASS`, plus `Controller._link_targets`, `Controller.chain_before` and `Controller._route_home`. The start point is the first point of `to_holder`. franka_sort.py uses an older path set (a single `to_bench`), so both tools share the file format but not the path semantics.
- **Sort cycle** (`Controller._cycle`, steps in `STEP_SETS`): open, empty trip to the weigh spot and tare, `to_holder`, grasp (finger width = size), lift, `to_weigh`, weigh, classify, `to_bench25`/`to_bench35`, force-guarded descent, open, test, down to the seat, re-grasp, `out_bench*`, then the simulated bench test result (`random` < `defect_pct`, default 50 %): defective → `to_reject25`/`to_reject35` → `home_reject` (on this way home the empty gripper claps between `CLAP_MM` widths in a `clap` thread, `Controller._with_clapping`, at the user's wish; the big untaught arc from the end of `to_reject25` to `home_reject` is wanted too), working → its container path → `home_*`. The result is `res['test']` (CSV `bench_test`); `pred` stays the drive type, so the confusion matrix is not affected. Drive types are selectable (`Settings.use_ssd` / `use_hdd25` / `use_hdd35`, switches under Classification). `Controller.required_paths()` = `PATHS` (`to_holder`, `to_weigh`) plus the whole `TYPE_PATHS` chain of every selected type; `missing_paths()`, `path_issues()` and the readiness chip use it, so a selected type must be complete before a cycle (or the next auto-mode part) starts. A part of an unselected type, or of a selected type whose chain is incomplete, is put back into the holder like a reject without `to_reject`; the dry run to a type without its paths is blocked. With `defect_pct` > 0, `path_issues` also requires `home_reject`, `to_reject25` (SSD or HDD 2.5″ selected) and `to_reject35` (HDD 3.5″ selected). Mode `measure` puts the part back into the holder; mode `dry` drives the paths without a part and with no gripper action except the initial open.
- **Taught vs generated motion.** Taught paths are driven with `move_to_joint_position`, i.e. joint-space interpolation, not straight lines. The only generated moves are vertical Cartesian ones: the lift (`lift_mm`), the bench descent (CartesianImpedance controller from `panda_py.controllers`, down to the seat height), straight down to the bench seat, lowering for the put-back, and the teach-in jog buttons. V18 deliberately has no sideways generated move at the bench; V17's line-up move collided with the 2.5″ bench.
- **Link checks.** `path_gaps` flags paths that do not start or end where their neighbour does (0.15 rad tolerance); the cycle drives such gaps as untaught direct joint moves. There is no seat-geometry check any more (the user had `bench_geometry` / `bench_blockers` removed): the seat is the LOWEST point of `out_bench*` (`Controller._bench_seat`). Points before it are a taught way into the bench, driven slowly with the part; from the last of them the arm descends straight down, force-guarded, to the seat height, opens, tests, goes straight down to the seat and re-grasps, then drives `out_bench*` from the seat on. An exit path that starts at its lowest point (the README way) has no way in and descends from the end of `to_bench*`. The dry run takes the same way. Any x/y/angle offset between the descent end and the taught seat is driven as a joint move after the re-grasp.
- **Classification** (section 4 of the robot module). Only the trained model, no fallback: `drive_model.joblib` must exist next to the `.py` files (the module loads it at import as `DRIVE_MODEL`, the pipeline as `MODEL`).
  - **Model.** scikit-learn's `StandardScaler` + multinomial `LogisticRegression` on [gripper width, ln weight], saved with joblib; `model_proba()` is `MODEL.predict_proba` on [width, ln weight] for one or many parts (the chart's decision regions are one call per grid row), and `classify(..., p=)` accepts precomputed probabilities.
  - **Features.** The robot can only measure gripper width (= drive thickness = CSV `height_mm`) and weight, so length and form-factor width must never become features.
  - **SSD guard.** An SSD decision needs `ssd_min_conf_pct` (default 60 %), otherwise the likelier HDD wins, because HDD → SSD is the data-security KPI.
  - **Reject windows** apply after the model. `classify()` returns `(class, reason, confidence)`; results carry `conf`, the last CSV column.
  - **Scatter chart.** It shades the model's decision regions (`Page._model_regions`, `classify()` evaluated on a grid and cached) and shows the training points.
  - **Training.** `train_drive_model.py` is kept deliberately minimal at the user's request (no CLI options, no extra reports): pandas `read_csv`, stratified `train_test_split` 75/25 with seed 42, then `StandardScaler` + `LogisticRegressionCV` (C ∈ 0.1…100, shuffled stratified 5-fold, log loss) on the training part. It prints test accuracy and the confusion matrix, refits `LogisticRegression` with that C on all rows, and dumps `drive_model.joblib`.
  - **Why not kNN.** kNN was tried and rejected: it forms "SSD islands", where a heavier drive of the same thickness becomes SSD again (1-NN at 7 mm from 98 g on). Logistic regression cannot do that, because at a fixed thickness the SSD/HDD boundary is linear in ln weight.
  - **Small data.** The choice of C changes with the split, and the 12 test drives cannot tell model and old rule apart. Do not over-read single numbers.
- **Go to start.** `_route_home` starts at the taught waypoint nearest to the arm, with no distance limit (removed at the user's request: it only got in the way); from far away the first move to that waypoint is a direct, untaught joint move at `home_speed`.
- **Holder approach.** `Controller.holder_approach()` drops the point above the holder (P4) from `to_holder` for every forward approach from the start point (sort cycle, test drive forwards, `_goto_path_start`): every intermediate point ≤ 15 mm beside and ≥ 30 mm above the grasp pose, by `fk`. On the user's path that leaves P1 P2 P3 P5 P6; straight down from P4 does not work at their holder, the way in is a sideways C-curve over P5. P4 stays stored for the ways back (`back_home`, `_route_home`, put-back after a restart, test drive backwards), which drive the full `to_holder`. The lift after the grasp stays straight up (`lift_mm`).
- **Teach-in editing.** The draft can be the stored path (`teach_edit`, button 'Edit stored path'); each draft row has drive-to (`teach_goto` → `_teach_goto`: along the draft's own points from the one nearest to the arm, no distance limit (a far arm first drives directly to that point), teaching mode paused, `home_speed`, confirm dialog when `confirm_moves`), replace / insert-after with the current pose (`teach_set`) and remove (`teach_remove`); 'Save path' writes it as before.
- **Worker feedback.** The worker view asks "correct / wrong" for `Controller.feedback_target()`, the last part with a decision, also while it is still `sorting`. `worker_feedback()` turns the answer into the 'Actual' label via `set_truth()`. A label given before the part is in `results` waits in `_pending_truth` and is applied in `_add_result()`. Counters `feedback_correct` / `feedback_wrong` appear in the summary.
- **Weighing.** `O_F_ext_hat_K` has a pose-dependent bias, so tare and load are measured at the same weigh spot (last point of `to_weigh`); mass = |ΔF| / g × scale + offset. The stored tare is dropped on reconnect and when the weigh spot moves.
- **Kinematics and other libraries.** Poses come from `panda_py.fk` (Franka Hand TCP, base frame), joint limits and the ready pose from `panda_py.constants`; the DH table (`DH`, `FLANGE`) only builds the 3D twin's geometry. `_bench_seat_z` is the z of `fk(first point of out_bench*)` (no cross-check against `O_T_EE`, no max-descent fallback); the force-guarded descent still stops on contact. The confusion matrix, accuracy, F1 and recall come from `sklearn.metrics` (`compute_metrics`), the twin's cylinder rotations from `scipy.spatial.transform.Rotation`. There is no step-mode descent and no import or value fallback anywhere: all dependencies in `requirements.txt` are assumed to be installed (user's decision). What still catches exceptions is safety and reporting: STOP (`_hw_stop`), disconnect/shutdown cleanup, job and cycle errors (incl. auto-recover), `_step` marking failed steps, the telemetry thread, `Page._safe`, input-field validation and the file/teach actions that report failures in the log.

## panda_py behaviour the code relies on

- `move_to_joint_position` / `move_to_pose` return `False` instead of raising. `_after_motion` reads the robot state and turns that into a `MotionError` unless the arm ended within tolerance.
- panda_py logs through the `panda` logger. `_PandaLogHandler` routes it into the dashboard log and watches for "Control loop interruped" (panda_py's spelling) to detect that the robot rejected or stopped teaching mode.
- Only panda_py ≥ 1.0 is supported (robot PC: 1.1.1): `get_state()` may call `readOnce()`, so telemetry reads only under `hw_lock`.

## Reading session logs

Each session writes `logs/dashboard_<stamp>` files: `.log` (header with versions, settings and waypoints, then every event including debug lines), `.csv` (one row per part), `_steps.csv`, `_weighing.csv`, `_bench.csv` and `_summary.md`. Useful signals:

- `Untaught moves between paths`: path gaps, largest first.
- `cartesian_reflex` together with panda_py's "Motion finished … from the goal": contact during that move. The `move '<label>'` debug line just before it names the motion.
- "User stopped": the user stop button was pressed; that is not a collision.
- `_steps.csv` shows which step failed. The same motion can be booked under different step keys in `sort` and `dry` mode.

## Working with the user

The user writes in German; code, UI text, logs and all documentation (README.md, CLAUDE.md, docstrings) are English — always write docs in English (user's standing request). Changes that affect robot motion cannot be verified here, so say so and name the on-robot check (test drive at speed factor 0.1, then a dry run).

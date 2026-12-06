# Archived 2026-12-06: files the current project does not use

Nothing here is built, launched, tested or maintained. Every file keeps its relative path.
Evidence: a grep of the whole repo (not `archive/`, `install/`, `build/`, `log/`, `.claude/`) for the file name and module name found no live reference (launch file, `setup.py`, import, test, tool, current doc). A reference from another file in this table does not count.

## Moved files

| Old path | Why it is unused | Group |
| :--- | :--- | :--- |
| `docs/COUNCIL_DELIBERATION_REPORT.md`, `.html` | no reference anywhere; one-off council report | old docs |
| `docs/DELEGATE_BRIEF.md`, `_2`, `_3`, `_4`, `_5` | refer only to each other; briefs for finished delegate rounds | old docs |
| `docs/HANDOVER_2026-12-03.md` | no reference; old session handover | old docs |
| `docs/AUDIT_2026-12-03.md` | only referenced by `HANDOVER_2026-12-03.md` | old docs |
| `docs/BNO085_DOUBLE_AUDIT_REPORT.md` | no reference; 2026-11-19 audit | old docs |
| `docs/SENSOR_DRIVERS_DOUBLE_AUDIT_REPORT.md` | no reference; 2026-11-19 audit (old workspace path) | old docs |
| `docs/FULL_CODEBASE_FUNCTION_AUDIT.md` | no reference; 2026-11-19 audit | old docs |
| `docs/NEW_CHAT_PROMPT.md` | no reference; 2026-11-28 start-up prompt, now stale | old docs |
| `docs/RUNNING_THE_3D_DEMO.md` | only referenced by `tools/run_s1_visual.sh` (also moved) | old docs |
| `subsystems/` (31 files: 9 stage folders, `README.md`) | no file outside the folder refers to it; old per-subsystem bring-up kit (APF test, ESP32-era launch files) | subsystems |
| `tools/run_s1_visual.sh` | only referenced by `docs/RUNNING_THE_3D_DEMO.md` | old tools |
| `tools/setup_git_remote.sh` | no reference; one-shot git helper | old tools |
| `tools/simulation/standalone_visual_sim.py` | no reference; standalone sim, not the Gazebo flow | old tools |
| `tools/validation/render_report.py` | no reference | old tools |
| `tools/validation/replay_checker.py` | no reference | old tools |
| `tools/validation/test_traffic_signal_camera.py` | no reference | old tools |
| `tools/validation/verify_finale_comprehensive.py` | no reference | old tools |
| `tools/validation/verify_poc_comprehensive.py` | only referenced by `verify_finale_comprehensive.py` | old tools |
| `tools/validation/verify_gazebo_3d_stages.py` | no reference | old tools |
| `tools/validation/verify_lane_backgrounds.py` | no reference | old tools |
| `tools/validation/verify_simulation_e2e.py` | only referenced by the archived function audit | old tools |
| `tools/validation/robust/s1_fused.py` | no reference | old tools |
| `tools/validation/robust/stop_lag.py` | no reference | old tools |
| `docs/HANDOVER.md` | 2026-11-28 status; superseded by `docs/DECISIONS.md` and the memory notes | old docs |
| `docs/PLAN_NEXT_PHASE.md` | 2026-11 phase plan, finished or replaced by the roadmap | old docs |
| `docs/UPDATES.md` | 2026-11-26 re-baseline log | old docs |
| `docs/COMPETITION_COVERAGE.md` | status dated 2026-11-28 | old docs |
| `docs/SPEC_CONFLICTS.md` | reconciliation of the original report; hardware now in `CLAUDE.md` section 1 | old docs |
| `docs/wiring_guide.md` | ESP32 design (GPIO pins, encoders, MG996R, 40 A fuse, 20 Ah); the Mega wiring is `docs/bringup/WIRING_HARNESS.md` and `firmware/mega_controller/include/config.h` | old docs |
| `docs/COMPLETE_SYSTEM_GUIDE.md` | original-report guide (STM32/ESP32 era); only advertised the old scripts below | old docs |
| `docs/HARDWARE_COST_SPECS_AND_PCB_DESIGN.md` | ESP32-era cost and PCB design; only cited by `SPEC_CONFLICTS.md` | old docs |
| `docs/hardware_procurement_guide.md` | old procurement guide; `docs/BOM_FINAL.md` now points to the archive path | old docs |
| `tools/validation/stage_01_basic_movement.py`, `stage_02_advance_movement.py`, `stage_03_localisation.py`, `stage_04_vision.py` | original-report scripts; no import, test or harness uses them | old tools |
| `tools/validation/verify_grand_finale_suite.py`, `verify_physics_electrical.py`, `verify_poc_round_suite.py`, `verify_vision_stress_suite.py` | original-report scripts; no import, test or harness uses them | old tools |
| `tools/tuning/interactive_apf_tuner.py` | APF planner is retired; `tuner_menu.py` entry 4 now says so | old tools |
| `tools/validation/robust/probe_drive.py`, `s2_capture.py` | one-off probe and capture scripts; no import | old tools |
| `.gemini/rules` | Antigravity rules: old `/home/mouse` paths, ESP32 facts; nothing reads it | tool leftover |

## Restore

```bash
git mv archive/2026-12-06/<path> <path>
# whole folder:
git mv archive/2026-12-06/subsystems subsystems
```

## Kept, and why

- `docs/camera_recommendations.md`: cited by `.agents/` (not touched).
- `tools/gen_textures.py`: makes the textures in `src/igvc_simulation/textures/`.
- `tools/launch_gcs.sh`: `igvc_bringup dashboard_node` still exists (`setup.py`); it works.
- `tools/run_gazebo_gui.sh`, `tools/simulation/interactive_mission_controller.py`: use `simulation.launch.py`, `visual_simulation.launch.py`, `/arm/execute_pickup` (all exist); named in `tools/README.md` and `docs/VISUAL_SIMULATION_GUIDE.md`.
- `tools/validation/robust/s13_lidar_fix.py`, `s14_curve_dynamic.py`: current suites (LiDAR landmark fix, curved dynamic obstacles), not one-off.
- `.hallmark/log.json`: the default log of the `.agents/skills/hallmark` skill (not touched).
- `requirements.txt`: needed.
- `src/`: every file has a live reference; nothing moved.

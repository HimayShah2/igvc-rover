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

## Restore

```bash
git mv archive/2026-12-06/<path> <path>
# whole folder:
git mv archive/2026-12-06/subsystems subsystems
```

## Unsure, not moved

- `docs/HANDOVER.md`, `docs/PLAN_NEXT_PHASE.md`, `docs/UPDATES.md`, `docs/COMPETITION_COVERAGE.md`, `docs/SPEC_CONFLICTS.md`: stale (2026-11-28 and older) but linked from `README.md`, `DECISIONS.md`, code comments or docstrings.
- `docs/COMPLETE_SYSTEM_GUIDE.md`: cited in `arm_manipulator_node.py` and `UPDATES.md`. It is the only doc that names the old `tools/validation/stage_0*.py`, `verify_grand_finale_suite.py`, `verify_physics_electrical.py`, `verify_poc_round_suite.py`, `verify_vision_stress_suite.py`; those scripts stay for the same reason.
- `docs/HARDWARE_COST_SPECS_AND_PCB_DESIGN.md`: ESP32-era, but cited by name in `docs/SPEC_CONFLICTS.md`.
- `docs/hardware_procurement_guide.md`: cited by `docs/BOM_FINAL.md`.
- `docs/camera_recommendations.md`: cited by `.agents/` (not touched).
- `tools/gen_textures.py`: no reference, but it generates the textures in `src/igvc_simulation/textures/`.
- `tools/launch_gcs.sh`: no reference; not checked against current nodes.
- `tools/run_gazebo_gui.sh`, `tools/simulation/interactive_mission_controller.py`: in `tools/README.md` / `docs/VISUAL_SIMULATION_GUIDE.md`.
- `tools/tuning/interactive_apf_tuner.py`: APF is retired, but `tools/tuning/tuner_menu.py` (listed in `README.md`) lists it.
- `tools/validation/robust/probe_drive.py`, `s13_lidar_fix.py`, `s14_curve_dynamic.py`, `s2_capture.py`: referenced only by the robust README or one other script.
- `.gemini/rules`, `.hallmark/log.json`, `requirements.txt`: owner or other-tool files, not checked.
- `src/`: every file has a live reference (launch, `setup.py`, test or world); nothing moved.

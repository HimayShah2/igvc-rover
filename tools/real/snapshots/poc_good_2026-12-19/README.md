# Good PoC run snapshot, 2026-12-19 ~10:45

Full course completed: static box passed left, stop sign halt (5 s), parking, "IGVC Course Fully Completed".
Code: this commit (branch `poc-good-2026-12-19`, tag `poc-good-2026-12-19`).
`rover_params_test.yaml` = the exact params file the Pi ran (copied from ~/rover_params_test.yaml).

Launch used:
    source ~/igvc-rover/tools/real/rover_env.sh && ros2 launch igvc_bringup rover_bringup.launch.py route_file:=$HOME/igvc-rover/tools/real/routes/competition_2026_route_live_avoid.yaml map_file:=$HOME/igvc-rover/tools/real/routes/competition_2026_map.yaml params_file:=$HOME/rover_params_test.yaml top_camera_usb:=true down_camera:=true axis_fixes:=false lane_enabled:=false

Restore: git checkout poc-good-2026-12-19 && cp tools/real/snapshots/poc_good_2026-12-19/rover_params_test.yaml ~/rover_params_test.yaml

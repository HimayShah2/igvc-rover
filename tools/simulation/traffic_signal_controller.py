#!/usr/bin/env python3
"""Gazebo Harmonic 3-state traffic-signal state machine controller.

Cycles the `traffic_signal` lenses in `igvc_arena.sdf` through
RED -> GREEN -> AMBER -> RED by positioning the active lit lens model in
front of the dark signal housing and concealing inactive lenses inside it.
"""

import argparse
import os
import subprocess
import sys
import time
from typing import Dict, Optional, Tuple


# Default sequence: red -> green -> amber
SIGNAL_SEQUENCE: Tuple[str, ...] = ("red", "green", "amber")

# Model names, world coordinates, and vertical lens slots matching igvc_arena.sdf
SIGNAL_MODELS: Dict[str, Tuple[str, float, float, float]] = {
    "red": ("traffic_signal_light_red", 25.375, 3.0, 0.84),
    "amber": ("traffic_signal_light_amber", 25.375, 3.0, 0.68),
    "green": ("traffic_signal_light_green", 25.375, 3.0, 0.52),
}
HIDDEN_X = 25.50  # Concealed inside 0.22 m dark housing centered at x=25.5
LENS_QY = 0.7071068  # +pi/2 pitch so cylinder face points along -X
LENS_QW = 0.7071068


class TrafficSignalStateMachine:
    """State machine controller for the Gazebo Harmonic traffic signal."""

    def __init__(self, world: str = "igvc_arena", env: Optional[dict] = None):
        self.world = world
        self.env = env if env is not None else os.environ.copy()
        # IGVC_SIGNAL_XY="x,y": the signal stands there instead of at (25.5, 3.0) (PoC benchmark maps); it still faces -X.
        self.dx, self.dy = 0.0, 0.0
        if self.env.get("IGVC_SIGNAL_XY"):
            sx, sy = (float(v) for v in self.env["IGVC_SIGNAL_XY"].split(","))
            self.dx, self.dy = sx - 25.5, sy - 3.0
        self.state: str = "red"

    def _set_model_pose(self, model_name: str, x: float, y: float, z: float) -> bool:
        req = (
            f'name: "{model_name}", '
            f"position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, "
            f"orientation: {{y: {LENS_QY:.7f}, w: {LENS_QW:.7f}}}"
        )
        res = subprocess.run(
            [
                "gz",
                "service",
                "-s",
                f"/world/{self.world}/set_pose",
                "--reqtype",
                "gz.msgs.Pose",
                "--reptype",
                "gz.msgs.Boolean",
                "--timeout",
                "3000",
                "--req",
                req,
            ],
            env=self.env,
            capture_output=True,
            text=True,
            check=False,
        )
        return res.returncode == 0 and "true" in res.stdout.lower()

    def set_state(self, state: str) -> bool:
        """Activate `state` ('red', 'green', or 'amber') and conceal the others."""
        norm = state.strip().lower()
        if norm not in SIGNAL_MODELS:
            raise ValueError(f"Unknown traffic signal state: {state!r}")

        all_ok = True
        for name, (model_name, active_x, y, z) in SIGNAL_MODELS.items():
            target_x = (active_x if name == norm else HIDDEN_X) + self.dx
            if not self._set_model_pose(model_name, target_x, y + self.dy, z):
                all_ok = False
        self.state = norm
        return all_ok

    def step(self) -> str:
        """Advance to the next state in RED -> GREEN -> AMBER -> RED."""
        idx = SIGNAL_SEQUENCE.index(self.state)
        nxt = SIGNAL_SEQUENCE[(idx + 1) % len(SIGNAL_SEQUENCE)]
        self.set_state(nxt)
        return nxt

    def cycle(self, dwell_s: float = 4.0, cycles: int = 0) -> None:
        """Continuously cycle RED -> GREEN -> AMBER until interrupted or cycles reached."""
        count = 0
        idx = 0
        while cycles <= 0 or count < cycles * len(SIGNAL_SEQUENCE):
            state = SIGNAL_SEQUENCE[idx]
            ok = self.set_state(state)
            print(f"[traffic_signal] state={state.upper()} ok={ok}", flush=True)
            time.sleep(dwell_s)
            idx = (idx + 1) % len(SIGNAL_SEQUENCE)
            count += 1


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description="Cycle the Gazebo Harmonic traffic_signal model (red -> green -> amber)."
    )
    parser.add_argument("--world", default="igvc_arena", help="Gazebo world name")
    parser.add_argument(
        "--state",
        choices=SIGNAL_SEQUENCE,
        default=None,
        help="Set a single fixed state and exit instead of cycling.",
    )
    parser.add_argument(
        "--dwell",
        type=float,
        default=4.0,
        help="Seconds to hold each state when cycling (default: 4.0).",
    )
    parser.add_argument(
        "--cycles",
        type=int,
        default=0,
        help="Number of full RED->GREEN->AMBER cycles (0 = run forever).",
    )
    args = parser.parse_args(argv)

    sm = TrafficSignalStateMachine(world=args.world)
    if args.state is not None:
        ok = sm.set_state(args.state)
        print(f"[traffic_signal] set_state({args.state.upper()}) -> {ok}")
        return 0 if ok else 1

    try:
        sm.cycle(dwell_s=args.dwell, cycles=args.cycles)
    except KeyboardInterrupt:
        print("\n[traffic_signal] Stopped.")
    return 0


if __name__ == "__main__":
    sys.exit(main())

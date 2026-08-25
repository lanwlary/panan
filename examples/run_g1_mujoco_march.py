#!/usr/bin/env python3
"""Launch the repository's G1 MuJoCo simulator and marching controller."""

import argparse
import os
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Optional, Sequence

import numpy as np


WORKSPACE_ROOT = Path(__file__).resolve().parents[1]
SIMULATOR_DIR = WORKSPACE_ROOT / "third_party" / "unitree_mujoco" / "simulate_python"
SDK_DIR = WORKSPACE_ROOT / "third_party" / "unitree_sdk2_python"
SCENE_PATH = (
    WORKSPACE_ROOT
    / "third_party"
    / "unitree_mujoco"
    / "unitree_robots"
    / "g1"
    / "scene_29dof.xml"
)
CONTROLLER_PATH = Path(__file__).with_name("g1_mujoco_march_controller.py")


def configure_simulator():
    for path in (str(SDK_DIR), str(SIMULATOR_DIR)):
        if path not in sys.path:
            sys.path.insert(0, path)

    import config

    config.ROBOT = "g1"
    config.ROBOT_SCENE = str(SCENE_PATH)
    config.DOMAIN_ID = 1
    config.INTERFACE = "lo"
    config.USE_JOYSTICK = 0
    config.PRINT_SCENE_INFORMATION = False
    config.ENABLE_ELASTIC_BAND = True
    config.SIMULATE_DT = 0.005
    config.VIEWER_DT = 0.02

    import unitree_mujoco

    # The repository's virtual safety tether is intentionally enabled for this
    # open-loop joint demo. At this anchor height its initial upward force is
    # close to the 35 kg model's weight, while the feet remain on the floor.
    unitree_mujoco.elastic_band.point = np.array([0.0, 0.0, 2.56])
    unitree_mujoco.elastic_band.length = 0.0
    unitree_mujoco.elastic_band.stiffness = 200.0
    unitree_mujoco.elastic_band.damping = 100.0
    return unitree_mujoco


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--frequency",
        type=float,
        default=0.75,
        help="march cadence in Hz (0.2-1.5; default: 0.75)",
    )
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if not 0.2 <= args.frequency <= 1.5:
        print("--frequency must be between 0.2 and 1.5 Hz", file=sys.stderr)
        return 2

    simulator = configure_simulator()
    child_env = os.environ.copy()
    old_pythonpath = child_env.get("PYTHONPATH", "")
    child_env["PYTHONPATH"] = os.pathsep.join(
        item for item in (str(SDK_DIR), old_pythonpath) if item
    )
    controller = subprocess.Popen(
        [
            sys.executable,
            str(CONTROLLER_PATH),
            "--domain",
            "1",
            "--interface",
            "lo",
            "--frequency",
            str(args.frequency),
        ],
        cwd=str(WORKSPACE_ROOT),
        env=child_env,
    )

    viewer_thread = threading.Thread(target=simulator.PhysicsViewerThread)
    simulation_thread = threading.Thread(target=simulator.SimulationThread)
    viewer_thread.start()
    simulation_thread.start()

    print("MuJoCo G1 demo started. Close the viewer window to stop.")
    exit_code = 0
    try:
        while simulator.viewer.is_running():
            if controller.poll() is not None:
                exit_code = controller.returncode or 1
                print("Controller exited; closing the viewer.", file=sys.stderr)
                simulator.viewer.close()
                break
            time.sleep(0.1)
    except KeyboardInterrupt:
        simulator.viewer.close()
    finally:
        if controller.poll() is None:
            controller.terminate()
            try:
                controller.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                controller.kill()
                controller.wait()
        viewer_thread.join(timeout=3.0)
        simulation_thread.join(timeout=3.0)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Low-level DDS controller for the G1 MuJoCo marching demo."""

import argparse
import math
import signal
import sys
import time
from pathlib import Path
from typing import Optional, Sequence

import numpy as np


WORKSPACE_ROOT = Path(__file__).resolve().parents[1]
VENDORED_SDK = WORKSPACE_ROOT / "third_party" / "unitree_sdk2_python"
if str(VENDORED_SDK) not in sys.path:
    sys.path.insert(0, str(VENDORED_SDK))

from unitree_sdk2py.core.channel import (  # noqa: E402
    ChannelFactoryInitialize,
    ChannelPublisher,
    ChannelSubscriber,
)
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_  # noqa: E402
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_  # noqa: E402
from unitree_sdk2py.utils.crc import CRC  # noqa: E402


NUM_MOTORS = 29
CONTROL_DT = 0.005
RAMP_DURATION = 2.0

# G1 29-DoF SDK motor order. The six leg joints are:
# hip pitch, hip roll, hip yaw, knee, ankle pitch, ankle roll.
STAND_POSTURE = np.zeros(NUM_MOTORS, dtype=float)
for leg_offset in (0, 6):
    STAND_POSTURE[leg_offset + 0] = -0.18
    STAND_POSTURE[leg_offset + 3] = 0.36
    STAND_POSTURE[leg_offset + 4] = -0.18
STAND_POSTURE[15] = 0.15
STAND_POSTURE[18] = 0.35
STAND_POSTURE[22] = 0.15
STAND_POSTURE[25] = 0.35

KP = np.array(
    [80, 80, 60, 100, 40, 40] * 2 + [60, 40, 40] + [25] * 14,
    dtype=float,
)
KD = np.array(
    [3, 3, 2, 4, 2, 2] * 2 + [2, 2, 2] + [1.5] * 14,
    dtype=float,
)


def desired_posture(elapsed: float, frequency: float) -> np.ndarray:
    """Return a smooth alternating leg-lift and opposite arm-swing posture."""
    target = STAND_POSTURE.copy()
    phase = math.sin(2.0 * math.pi * frequency * elapsed)
    left_lift = max(phase, 0.0)
    right_lift = max(-phase, 0.0)

    for offset, lift in ((0, left_lift), (6, right_lift)):
        target[offset + 0] -= 0.28 * lift
        target[offset + 3] += 0.55 * lift
        target[offset + 4] -= 0.27 * lift

    target[15] -= 0.35 * phase
    target[22] += 0.35 * phase
    return target


class MarchController:
    def __init__(self, domain: int, interface: str, frequency: float):
        ChannelFactoryInitialize(domain, interface)
        self.frequency = frequency
        self.low_state = None
        self.running = True
        self.crc = CRC()

        self.publisher = ChannelPublisher("rt/lowcmd", LowCmd_)
        self.publisher.Init()
        self.subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self.subscriber.Init(self._state_handler, 10)

        self.command = unitree_hg_msg_dds__LowCmd_()
        self.command.mode_pr = 0
        for index in range(NUM_MOTORS):
            motor = self.command.motor_cmd[index]
            motor.mode = 1
            motor.q = 0.0
            motor.dq = 0.0
            motor.kp = float(KP[index])
            motor.kd = float(KD[index])
            motor.tau = 0.0

    def _state_handler(self, message: LowState_) -> None:
        self.low_state = message

    def stop(self, _signum=None, _frame=None) -> None:
        self.running = False

    def wait_for_simulator(self, timeout: float = 15.0) -> np.ndarray:
        deadline = time.monotonic() + timeout
        print("Controller: waiting for MuJoCo low-state DDS...")
        while self.running and self.low_state is None and time.monotonic() < deadline:
            time.sleep(0.05)
        if self.low_state is None:
            raise RuntimeError("timed out waiting for rt/lowstate from MuJoCo")
        return np.array(
            [self.low_state.motor_state[i].q for i in range(NUM_MOTORS)],
            dtype=float,
        )

    def publish_posture(self, target: np.ndarray) -> None:
        if self.low_state is not None:
            self.command.mode_machine = self.low_state.mode_machine
        for index in range(NUM_MOTORS):
            self.command.motor_cmd[index].q = float(target[index])
        self.command.crc = self.crc.Crc(self.command)
        self.publisher.Write(self.command)

    def run(self) -> None:
        initial = self.wait_for_simulator()
        started = time.monotonic()
        next_tick = started
        announced = False

        while self.running:
            now = time.monotonic()
            elapsed = now - started
            if elapsed < RAMP_DURATION:
                # Smoothstep avoids a torque impulse when control first arrives.
                ratio = elapsed / RAMP_DURATION
                blend = ratio * ratio * (3.0 - 2.0 * ratio)
                target = initial + blend * (STAND_POSTURE - initial)
            else:
                if not announced:
                    print("Controller: G1 is marching; close the viewer or press Ctrl-C to stop.")
                    announced = True
                target = desired_posture(elapsed - RAMP_DURATION, self.frequency)

            self.publish_posture(target)
            next_tick += CONTROL_DT
            delay = next_tick - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            else:
                next_tick = time.monotonic()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--domain", type=int, default=1)
    parser.add_argument("--interface", default="lo")
    parser.add_argument("--frequency", type=float, default=0.75)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    if not 0.2 <= args.frequency <= 1.5:
        print("--frequency must be between 0.2 and 1.5 Hz", file=sys.stderr)
        return 2

    controller = MarchController(args.domain, args.interface, args.frequency)
    signal.signal(signal.SIGINT, controller.stop)
    signal.signal(signal.SIGTERM, controller.stop)
    try:
        controller.run()
        return 0
    except Exception as exc:
        print(f"Controller failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

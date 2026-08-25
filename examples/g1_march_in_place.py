#!/usr/bin/env python3
"""Make a Unitree G1 march in place through the SDK2 high-level API."""

import argparse
import signal
import socket
import sys
import time
from pathlib import Path
from typing import Callable, Optional, Sequence


WORKSPACE_ROOT = Path(__file__).resolve().parents[1]
VENDORED_SDK = WORKSPACE_ROOT / "third_party" / "unitree_sdk2_python"


class CommandError(RuntimeError):
    """Raised when the robot rejects an RPC command."""


def require_success(operation: str, code: int) -> None:
    if code != 0:
        raise CommandError(f"{operation} failed, SDK error code: {code}")


def march_in_place(
    client,
    duration: float,
    *,
    prepare: bool = False,
    wait: Callable[[float], None] = time.sleep,
) -> None:
    """Enter continuous gait at zero velocity, then always return to balance stand."""
    code, fsm_id = client.GetFsmId()
    require_success("GetFsmId", code)
    print(f"Connected; current FSM ID: {fsm_id}")

    if prepare:
        print("Switching to the G1 locomotion/standing FSM (500)...")
        require_success("SetFsmId(500)", client.SetFsmId(500))
        wait(3.0)

    gait_enabled = False
    try:
        # The current vendored Python SDK does not expose the newer
        # ContinuousGait() convenience wrapper. Its official implementation is
        # exactly SetBalanceMode(1), so use the stable low-level RPC wrapper.
        require_success("SetBalanceMode(1)", client.SetBalanceMode(1))
        gait_enabled = True
        require_success(
            "SetVelocity(0, 0, 0)",
            client.SetVelocity(0.0, 0.0, 0.0, duration),
        )
        print(f"Marching in place for {duration:g} seconds; press Ctrl-C to stop.")
        wait(duration)
    finally:
        if gait_enabled:
            cleanup_errors = []
            try:
                code = client.SetVelocity(0.0, 0.0, 0.0, 1.0)
                if code != 0:
                    cleanup_errors.append(f"stop velocity returned {code}")
            except Exception as exc:  # best-effort safety cleanup
                cleanup_errors.append(f"stop velocity raised {exc!r}")

            try:
                code = client.SetBalanceMode(0)
                if code != 0:
                    cleanup_errors.append(f"balance stand returned {code}")
            except Exception as exc:  # best-effort safety cleanup
                cleanup_errors.append(f"balance stand raised {exc!r}")

            if cleanup_errors:
                print(
                    "WARNING: cleanup problem: " + "; ".join(cleanup_errors),
                    file=sys.stderr,
                )
            else:
                print("Stopped; restored balance-stand mode.")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Control a Unitree G1 to march in place using SDK2 high-level locomotion."
    )
    parser.add_argument(
        "interface", help="Ethernet interface connected to the G1, e.g. enp3s0"
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=10.0,
        help="march duration in seconds (1-60; default: 10)",
    )
    parser.add_argument(
        "--prepare",
        action="store_true",
        help=(
            "first request FSM 500; use only when the upright robot is not "
            "already in locomotion mode"
        ),
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="send commands to the real robot (without this flag, only print the plan)",
    )
    return parser


def validate_args(args: argparse.Namespace) -> None:
    if not 1.0 <= args.duration <= 60.0:
        raise ValueError("--duration must be between 1 and 60 seconds")

    try:
        interfaces = {name for _, name in socket.if_nameindex()}
    except OSError:
        # Some containers block the netlink call used by if_nameindex().
        sysfs_net = Path("/sys/class/net")
        interfaces = (
            {entry.name for entry in sysfs_net.iterdir()}
            if sysfs_net.is_dir()
            else set()
        )
    if args.interface not in interfaces:
        known = ", ".join(sorted(interfaces)) or "(none)"
        raise ValueError(
            f"network interface {args.interface!r} does not exist; available: {known}"
        )


def countdown(seconds: int = 5) -> None:
    for remaining in range(seconds, 0, -1):
        print(f"Starting in {remaining}s...", flush=True)
        time.sleep(1)


def handle_termination(_signum, _frame) -> None:
    raise KeyboardInterrupt


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        validate_args(args)
    except ValueError as exc:
        print(f"Argument error: {exc}", file=sys.stderr)
        return 2

    print(
        "Plan: continuous gait ON -> velocity (0, 0, 0) -> "
        "wait -> stop -> balance stand"
    )
    print(
        f"Interface: {args.interface}; duration: {args.duration:g}s; "
        f"prepare: {args.prepare}"
    )
    if not args.execute:
        print(
            "Dry run only. Add --execute after securing the robot and clearing the area."
        )
        return 0

    print("WARNING: REAL ROBOT COMMANDS WILL BE SENT.")
    print("Keep the wireless remote ready, use a safety gantry, and keep people clear.")

    # SIGTERM becomes KeyboardInterrupt so the same finally cleanup path runs.
    signal.signal(signal.SIGTERM, handle_termination)

    try:
        countdown()
        if str(VENDORED_SDK) not in sys.path:
            sys.path.insert(0, str(VENDORED_SDK))
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

        ChannelFactoryInitialize(0, args.interface)
        client = LocoClient()
        client.SetTimeout(5.0)
        client.Init()
        march_in_place(client, args.duration, prepare=args.prepare)
        return 0
    except KeyboardInterrupt:
        print("Interrupted by user.")
        return 130
    except Exception as exc:
        print(f"Control failed: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""
Calibration script for Allegro Hand.

This script helps you find the actual range of motion for each joint,
particularly useful for the thumb which may have different limits than expected.

Usage:
    python calibrate_hand.py                    # Calibrate all joints
    python calibrate_hand.py --thumb-only       # Only calibrate thumb
    python calibrate_hand.py --joint 12         # Calibrate specific joint
"""

import argparse
import json
import time
from pathlib import Path

import numpy as np

from allegro_hand import AllegroHand


# Joint names for display
JOINT_NAMES = [
    "Index Spread (0)",   "Index MCP (1)",   "Index PIP (2)",   "Index DIP (3)",
    "Middle Spread (4)",  "Middle MCP (5)",  "Middle PIP (6)",  "Middle DIP (7)",
    "Ring Spread (8)",    "Ring MCP (9)",    "Ring PIP (10)",   "Ring DIP (11)",
    "Thumb Rot (12)",     "Thumb MCP (13)",  "Thumb PIP (14)",  "Thumb DIP (15)",
]

# Default expected ranges (from URDF) - these may not match your actual hand
DEFAULT_RANGES = {
    0: (-0.3, 0.3),    1: (-0.01, 1.6),   2: (-0.07, 1.86),  3: (-0.02, 2.01),
    4: (-0.26, 0.26),  5: (-0.21, 1.79),  6: (-0.12, 1.86),  7: (-0.21, 1.85),
    8: (-0.26, 0.29),  9: (-0.21, 1.79),  10: (-0.12, 1.86), 11: (-0.21, 1.85),
    12: (0.0, 1.78),   13: (-0.26, 1.65), 14: (-0.05, 1.85), 15: (-0.09, 1.80),
}


def calibrate_joint_interactive(hand, joint_idx: int) -> tuple:
    """
    Interactively calibrate a single joint.

    Returns (min_pos, max_pos) tuple.
    """
    name = JOINT_NAMES[joint_idx]
    default_min, default_max = DEFAULT_RANGES[joint_idx]

    print(f"\n{'='*60}")
    print(f"Calibrating: {name}")
    print(f"Expected range: [{default_min:.3f}, {default_max:.3f}] rad")
    print(f"{'='*60}")

    # Enable gravity compensation so user can move the joint
    hand.gravity_comp()
    time.sleep(0.5)

    recorded_positions = []

    print("\nInstructions:")
    print("  1. Manually move the joint through its FULL range of motion")
    print("  2. Move it to the MIN position, then to the MAX position")
    print("  3. Press ENTER when done recording")
    print("\nRecording positions... (move the joint now)")

    try:
        import sys
        import select

        start_time = time.time()
        while True:
            # Record current position
            pos = hand.get_positions()[joint_idx]
            recorded_positions.append(pos)

            # Display current position
            if len(recorded_positions) > 1:
                min_so_far = min(recorded_positions)
                max_so_far = max(recorded_positions)
                print(f"\r  Current: {pos:+.3f} | Min: {min_so_far:+.3f} | Max: {max_so_far:+.3f}  ", end="", flush=True)

            # Check for Enter key (non-blocking)
            if sys.stdin in select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()
                break

            time.sleep(0.02)

    except KeyboardInterrupt:
        pass

    if len(recorded_positions) < 10:
        print("\nNot enough data recorded, using defaults")
        return default_min, default_max

    min_pos = min(recorded_positions)
    max_pos = max(recorded_positions)

    print(f"\n\nCalibrated range: [{min_pos:.3f}, {max_pos:.3f}] rad")
    print(f"Range size: {max_pos - min_pos:.3f} rad ({np.degrees(max_pos - min_pos):.1f} deg)")

    return min_pos, max_pos


def calibrate_joint_automatic(hand, joint_idx: int, duration: float = 5.0) -> tuple:
    """
    Automatically record joint range while user moves it.

    Returns (min_pos, max_pos) tuple.
    """
    name = JOINT_NAMES[joint_idx]

    print(f"\nCalibrating {name}...")
    print(f"  Move joint to its limits within {duration}s")

    hand.gravity_comp()
    time.sleep(0.3)

    recorded_positions = []
    start_time = time.time()

    while time.time() - start_time < duration:
        pos = hand.get_positions()[joint_idx]
        recorded_positions.append(pos)

        min_so_far = min(recorded_positions)
        max_so_far = max(recorded_positions)
        remaining = duration - (time.time() - start_time)
        print(f"\r  [{remaining:.1f}s] Current: {pos:+.3f} | Range: [{min_so_far:+.3f}, {max_so_far:+.3f}]  ", end="", flush=True)

        time.sleep(0.02)

    min_pos = min(recorded_positions)
    max_pos = max(recorded_positions)
    print(f"\n  Result: [{min_pos:.3f}, {max_pos:.3f}]")

    return min_pos, max_pos


def display_current_positions(hand):
    """Display current positions of all joints."""
    print("\nCurrent joint positions:")
    print("-" * 50)

    positions = hand.get_positions()

    for finger_name, start_idx in [("Index", 0), ("Middle", 4), ("Ring", 8), ("Thumb", 12)]:
        finger_pos = positions[start_idx:start_idx+4]
        print(f"{finger_name:8s}: {finger_pos[0]:+.3f} {finger_pos[1]:+.3f} {finger_pos[2]:+.3f} {finger_pos[3]:+.3f}")

    print("-" * 50)


def live_position_monitor(hand, duration: float = 30.0):
    """
    Live monitor of all joint positions.
    Useful for understanding the hand's current state.
    """
    print("\nLive Position Monitor")
    print("=" * 70)
    print("Put hand in gravity comp mode - move joints to see positions")
    print("Press Ctrl+C to stop\n")

    hand.gravity_comp()

    try:
        while True:
            positions = hand.get_positions()

            # Clear line and print
            print("\r", end="")
            print(f"Idx[{positions[0]:+.2f},{positions[1]:+.2f},{positions[2]:+.2f},{positions[3]:+.2f}] ", end="")
            print(f"Mid[{positions[4]:+.2f},{positions[5]:+.2f},{positions[6]:+.2f},{positions[7]:+.2f}] ", end="")
            print(f"Rng[{positions[8]:+.2f},{positions[9]:+.2f},{positions[10]:+.2f},{positions[11]:+.2f}] ", end="")
            print(f"Thm[{positions[12]:+.2f},{positions[13]:+.2f},{positions[14]:+.2f},{positions[15]:+.2f}]", end="", flush=True)

            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\n\nStopped monitoring")


def main():
    parser = argparse.ArgumentParser(description="Calibrate Allegro Hand joint ranges")
    parser.add_argument("--hand", type=str, default="left", choices=["left", "right"])
    parser.add_argument("--can", type=str, default="can0")
    parser.add_argument("--thumb-only", action="store_true", help="Only calibrate thumb joints")
    parser.add_argument("--joint", type=int, help="Calibrate specific joint (0-15)")
    parser.add_argument("--monitor", action="store_true", help="Live position monitor mode")
    parser.add_argument("--auto", action="store_true", help="Automatic timed calibration")
    parser.add_argument("--duration", type=float, default=5.0, help="Duration per joint for auto mode")
    parser.add_argument("--output", type=str, help="Save calibration to JSON file")
    args = parser.parse_args()

    print("Allegro Hand Calibration")
    print("=" * 60)

    hand = AllegroHand(hand_type=args.hand, can_channel=args.can)

    try:
        print(f"\nConnecting to {args.hand} hand on {args.can}...")
        hand.connect()
        print("Connected!\n")

        # Show current positions first
        display_current_positions(hand)

        if args.monitor:
            live_position_monitor(hand)
            return

        # Determine which joints to calibrate
        if args.joint is not None:
            joints_to_calibrate = [args.joint]
        elif args.thumb_only:
            joints_to_calibrate = [12, 13, 14, 15]
        else:
            joints_to_calibrate = list(range(16))

        # Calibrate
        calibration = {}

        print("\n" + "=" * 60)
        print("CALIBRATION MODE")
        print("=" * 60)

        if args.auto:
            print(f"\nAutomatic calibration: {args.duration}s per joint")
            print("Move each joint through its full range when prompted\n")

            for joint_idx in joints_to_calibrate:
                min_pos, max_pos = calibrate_joint_automatic(hand, joint_idx, args.duration)
                calibration[joint_idx] = {"min": min_pos, "max": max_pos}
        else:
            print("\nInteractive calibration")
            print("For each joint, move it through its full range, then press ENTER\n")

            for joint_idx in joints_to_calibrate:
                min_pos, max_pos = calibrate_joint_interactive(hand, joint_idx)
                calibration[joint_idx] = {"min": min_pos, "max": max_pos}

        # Display results
        print("\n" + "=" * 60)
        print("CALIBRATION RESULTS")
        print("=" * 60)
        print(f"{'Joint':<25} {'Min':>10} {'Max':>10} {'Range':>10}")
        print("-" * 60)

        for joint_idx, data in calibration.items():
            name = JOINT_NAMES[joint_idx]
            min_pos = data["min"]
            max_pos = data["max"]
            range_size = max_pos - min_pos
            print(f"{name:<25} {min_pos:>+10.3f} {max_pos:>+10.3f} {range_size:>10.3f}")

        # Save to file if requested
        if args.output:
            output_path = Path(args.output)
            # Convert int keys to strings for JSON
            json_data = {
                "hand_type": args.hand,
                "calibration_date": time.strftime("%Y-%m-%d %H:%M:%S"),
                "joints": {str(k): v for k, v in calibration.items()}
            }
            with open(output_path, "w") as f:
                json.dump(json_data, f, indent=2)
            print(f"\nCalibration saved to: {output_path}")

        # Print as Python dict for easy copy-paste
        print("\n" + "=" * 60)
        print("COPY-PASTE FORMAT (Python dict):")
        print("=" * 60)
        print("CALIBRATED_RANGES = {")
        for joint_idx, data in calibration.items():
            print(f"    {joint_idx}: ({data['min']:.3f}, {data['max']:.3f}),")
        print("}")

    except KeyboardInterrupt:
        print("\n\nCalibration interrupted")
    except Exception as e:
        print(f"\nError: {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("\nDisconnecting...")
        hand.disconnect()


if __name__ == "__main__":
    main()

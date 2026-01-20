#!/usr/bin/env python3
"""
Position control example for Allegro Hand.

This example demonstrates:
- Moving to specific joint positions with smooth trajectories
- Using the duration parameter for controlled motion speed
- Monitoring position tracking
- Using callbacks for real-time data
"""

import time

import numpy as np

from allegro_hand import AllegroHand


# Calibrated thumb ranges for LEFT hand (may differ for right hand)
# Run calibrate_hand.py to get values for your specific hand
LEFT_THUMB_RANGES = {
    12: (0.009, -1.865),
    13: (1.415, 3.376),
    14: (-1.894, 0.089),
    15: (-1.835, 0.043),
}

def thumb_pos(rot_frac: float, mcp_frac: float, pip_frac: float, dip_frac: float) -> list:
    """
    Create thumb position from fractions (0=min, 1=max) of calibrated range.
    This makes it easy to specify poses without knowing exact encoder values.
    """
    def interp(joint_idx, frac):
        min_val, max_val = LEFT_THUMB_RANGES[joint_idx]
        return min_val + frac * (max_val - min_val)

    return [interp(12, rot_frac), interp(13, mcp_frac), interp(14, pip_frac), interp(15, dip_frac)]


# Some predefined poses (radians)
# Thumb values use calibrated ranges for LEFT hand
POSES = {
    "open": np.array([
        0.0, 0.0, 0.0, 0.0,  # Index
        0.0, 0.0, 0.0, 0.0,  # Middle
        0.0, 0.0, 0.0, 0.0,  # Ring
        # Thumb: rotated away, fingers extended (toward max/0)
        *thumb_pos(0.3, 0.0, 1.0, 1.0),
    ]),
    "fist": np.array([
        0.0, 1.4, 1.4, 1.4,  # Index
        0.0, 1.4, 1.4, 1.4,  # Middle
        0.0, 1.4, 1.4, 1.4,  # Ring
        # Thumb: rotated in, fingers flexed (toward min)
        *thumb_pos(1.0, 0.8, 0.2, 0.2),
    ]),
    "point": np.array([
        0.0, 0.0, 0.0, 0.0,  # Index (extended)
        0.0, 1.4, 1.4, 1.4,  # Middle (closed)
        0.0, 1.4, 1.4, 1.4,  # Ring (closed)
        # Thumb: rotated in, fingers flexed
        *thumb_pos(1.0, 0.8, 0.2, 0.2),
    ]),
    "thumbs_up": np.array([
        0.0, 1.4, 1.4, 1.4,  # Index (closed)
        0.0, 1.4, 1.4, 1.4,  # Middle (closed)
        0.0, 1.4, 1.4, 1.4,  # Ring (closed)
        # Thumb: rotated away, fingers extended
        *thumb_pos(0.2, 0.0, 1.0, 1.0),
    ]),
    "pinch_ready": np.array([
        0.0, 0.8, 0.8, 0.8,  # Index (partially closed)
        0.0, 1.4, 1.4, 1.4,  # Middle (closed)
        0.0, 1.4, 1.4, 1.4,  # Ring (closed)
        # Thumb: positioned for pinch
        *thumb_pos(0.8, 0.5, 0.5, 0.5),
    ]),
}


def main():
    print("Allegro Hand Position Control Example")
    print("=" * 40)

    hand = AllegroHand(
        hand_type="left",
        hardware_type="B",
        can_channel="can0",
    )

    # Motion duration in seconds (adjust for faster/slower movement)
    motion_duration = 2.0

    try:
        print("\n1. Connecting...")
        hand.connect()

        print(f"\n2. Moving through predefined poses (duration={motion_duration}s each)...")

        for pose_name, pose in POSES.items():
            print(f"\n   Moving to '{pose_name}'...")

            # Move to pose with smooth trajectory interpolation
            reached = hand.move_to(
                pose,
                wait=True,
                timeout=motion_duration + 2.0,
                threshold=0.1,
                duration=motion_duration,  # Smooth motion over this duration
            )

            if reached:
                print(f"   Reached '{pose_name}'")
            else:
                print(f"   Timeout reaching '{pose_name}'")

            # Show current position
            current = hand.get_positions()
            error = np.abs(current - pose).max()
            print(f"   Max position error: {error:.4f} rad")

            time.sleep(0.5)

        # Demonstrate different motion speeds
        print("\n3. Demonstrating different motion speeds...")

        # Fast motion (1 second)
        print("   Fast motion to fist (1.0s)...")
        hand.move_to(POSES["fist"], duration=1.0)
        time.sleep(0.5)

        # Slow motion (3 seconds)
        print("   Slow motion to open (3.0s)...")
        hand.move_to(POSES["open"], duration=3.0)
        time.sleep(0.5)

        # Gradual finger closing with smooth motion
        print("\n4. Gradually closing index finger...")
        current_pose = hand.get_positions()
        for angle in np.linspace(0, 1.4, 5):
            target_pose = current_pose.copy()
            target_pose[1] = angle  # Index MCP
            target_pose[2] = angle  # Index PIP
            target_pose[3] = angle  # Index DIP
            hand.move_to(target_pose, duration=0.5)
            current_pose = target_pose

        time.sleep(0.5)

        # Return to open pose
        print("   Returning to open pose...")
        hand.move_to(POSES["open"], duration=2.0)

    except KeyboardInterrupt:
        print("\n\nInterrupted by user")
    except Exception as e:
        print(f"\nError: {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("\n5. Disconnecting...")
        hand.disconnect()


def example_with_callback():
    """Example using position callback for real-time monitoring."""
    print("\nPosition tracking with callback:")

    position_log = []

    def position_callback(time_s: float, positions: np.ndarray):
        """Called every control cycle (~500Hz)."""
        # Log data (be careful not to do heavy processing here)
        if len(position_log) < 1000:  # Limit log size
            position_log.append((time_s, positions.copy()))

    with AllegroHand(hand_type="right", can_channel="can0") as hand:
        # Set callback
        hand.set_position_callback(position_callback)

        # Move with smooth trajectories and record
        hand.move_to(POSES["fist"], duration=2.0)
        time.sleep(0.5)
        hand.move_to(POSES["open"], duration=2.0)

        # Remove callback
        hand.set_position_callback(None)

    # Analyze recorded data
    print(f"Recorded {len(position_log)} samples")
    if position_log:
        times = [p[0] for p in position_log]
        dt = np.diff(times)
        print(f"Average sample period: {np.mean(dt) * 1000:.2f} ms")
        print(f"Sample frequency: {1.0 / np.mean(dt):.1f} Hz")


if __name__ == "__main__":
    main()
    # example_with_callback()

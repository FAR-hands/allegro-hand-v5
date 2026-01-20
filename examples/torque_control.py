#!/usr/bin/env python3
"""
Advanced torque control example for Allegro Hand.

This example demonstrates:
- Direct torque control
- Gravity compensation
- Custom control loops

WARNING: Direct torque control bypasses safety features.
Use with caution and ensure proper understanding of the system.
"""

import time

import numpy as np

from allegro_hand import AllegroHand


def gravity_compensation_example():
    """
    Demonstrate gravity compensation mode.

    In this mode, the hand compensates for gravity allowing
    you to manually move the fingers while they maintain their position.
    """
    print("Gravity Compensation Example")
    print("=" * 40)
    print("The hand will enter gravity compensation mode.")
    print("You can manually move the fingers and they will hold position.")
    print("Press Ctrl+C to exit.\n")

    with AllegroHand(hand_type="right", can_channel="can0") as hand:
        # First go to home position
        print("Moving to home position...")
        hand.home()
        time.sleep(2.0)

        # Enter gravity compensation mode
        print("Entering gravity compensation mode...")
        print("Try moving the fingers by hand!")
        hand.gravity_comp()

        # Monitor and print positions
        try:
            while True:
                pos = hand.get_positions()
                # Print finger positions in a compact format
                print(
                    f"\rPositions: I[{pos[0]:.2f},{pos[1]:.2f}] "
                    f"M[{pos[4]:.2f},{pos[5]:.2f}] "
                    f"R[{pos[8]:.2f},{pos[9]:.2f}] "
                    f"T[{pos[12]:.2f},{pos[13]:.2f}]",
                    end="",
                    flush=True,
                )
                time.sleep(0.05)
        except KeyboardInterrupt:
            print("\n\nExiting...")


def direct_torque_example():
    """
    Demonstrate direct torque control.

    WARNING: This bypasses the BHand safety features.
    Use small torque values and be prepared to emergency stop.
    """
    print("Direct Torque Control Example")
    print("=" * 40)
    print("WARNING: Direct torque control can be dangerous!")
    print("Start with very small values.\n")

    with AllegroHand(hand_type="right", can_channel="can0", strict=True) as hand:
        # Start in home position
        print("Moving to home position...")
        hand.home()
        time.sleep(2.0)

        print("Entering torque control mode...")
        print("Applying small oscillating torque to index finger...")

        # Use the torque_mode context for safety
        with hand.torque_mode():
            try:
                t = 0.0
                while t < 5.0:  # Run for 5 seconds
                    # Create small oscillating torque for index finger
                    torques = np.zeros(16)

                    # Small sinusoidal torque on index finger joints
                    amplitude = 0.01  # Very small torque
                    torques[1] = amplitude * np.sin(2 * np.pi * t)  # Index MCP
                    torques[2] = amplitude * np.sin(2 * np.pi * t)  # Index PIP

                    hand.set_torques(torques)

                    # Monitor position
                    pos = hand.get_positions()
                    print(
                        f"\rt={t:.1f}s tau={torques[1]:.4f} pos={pos[1]:.3f}",
                        end="",
                        flush=True,
                    )

                    time.sleep(0.01)
                    t += 0.01

            except KeyboardInterrupt:
                print("\n\nInterrupted!")

        # Automatically returns to gravity_comp mode when exiting context
        print("\n\nReturned to safe mode")


def custom_pd_control():
    """
    Implement custom PD control using direct torque control.

    This shows how to implement your own control law.
    """
    print("Custom PD Control Example")
    print("=" * 40)

    # PD gains (tune these carefully!)
    Kp = 0.5  # Proportional gain
    Kd = 0.01  # Derivative gain

    # Target position for index finger
    target = np.zeros(16)
    target[1] = 0.5  # Index MCP target
    target[2] = 0.5  # Index PIP target

    with AllegroHand(hand_type="right", can_channel="can0") as hand:
        print("Moving to home position...")
        hand.home()
        time.sleep(2.0)

        print("Starting custom PD control...")
        print("Target: index finger partially closed")
        print("Press Ctrl+C to stop\n")

        with hand.torque_mode():
            prev_error = np.zeros(16)

            try:
                while True:
                    # Read current state
                    pos = hand.get_positions()
                    vel = hand.get_velocities()

                    # Compute error
                    error = target - pos

                    # PD control law
                    torques = Kp * error - Kd * vel

                    # Only apply to index finger, zero others
                    torques[0] = 0  # Index rotation
                    torques[3] = 0  # Index DIP
                    torques[4:] = 0  # All other fingers

                    # Clamp torques for safety
                    torques = np.clip(torques, -0.1, 0.1)

                    # Apply torques
                    hand.set_torques(torques)

                    # Display
                    print(
                        f"\rError: {error[1]:.3f} {error[2]:.3f} | "
                        f"Torque: {torques[1]:.4f} {torques[2]:.4f}",
                        end="",
                        flush=True,
                    )

                    prev_error = error.copy()
                    time.sleep(0.002)  # ~500Hz

            except KeyboardInterrupt:
                print("\n\nStopped")


if __name__ == "__main__":
    import sys

    if len(sys.argv) > 1:
        if sys.argv[1] == "gravity":
            gravity_compensation_example()
        elif sys.argv[1] == "torque":
            direct_torque_example()
        elif sys.argv[1] == "pd":
            custom_pd_control()
        else:
            print(f"Unknown example: {sys.argv[1]}")
            print("Usage: python torque_control.py [gravity|torque|pd]")
    else:
        print("Torque Control Examples")
        print("Usage: python torque_control.py [gravity|torque|pd]")
        print("\nExamples:")
        print("  gravity - Gravity compensation (safe to try)")
        print("  torque  - Direct torque control (careful!)")
        print("  pd      - Custom PD control (educational)")
        print("\nRunning gravity compensation example by default...\n")
        gravity_compensation_example()

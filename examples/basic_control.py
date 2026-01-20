#!/usr/bin/env python3
"""
Basic control example for Allegro Hand.

This example demonstrates:
- Connecting to the hand
- Executing predefined grasps
- Reading sensor data
- Using the context manager
"""

import time

from allegro_hand import AllegroHand


def main():
    print("Allegro Hand Basic Control Example")
    print("=" * 40)

    # Create hand interface
    # Change can_channel to match your setup (e.g., "can0", "can1")
    hand = AllegroHand(
        hand_type="left",
        hardware_type="B",  # "A" for non-geared, "B" for geared
        can_channel="can0",
    )

    try:
        # Connect to hand
        print("\n1. Connecting to hand...")
        hand.connect()
        print(f"   Connected: {hand.hand_info}")

        # Move to home position
        print("\n2. Moving to home position...")
        hand.home()
        time.sleep(2.0)

        # Read current positions
        positions = hand.get_positions()
        print(f"\n3. Current positions (radians):")
        print(f"   Index:  {positions[0:4]}")
        print(f"   Middle: {positions[4:8]}")
        print(f"   Ring:   {positions[8:12]}")
        print(f"   Thumb:  {positions[12:16]}")

        # Execute some grasps
        print("\n4. Executing grasps...")

        print("   - 3-finger grasp")
        hand.grasp_3()
        time.sleep(2.0)

        print("   - Home")
        hand.home()
        time.sleep(2.0)

        print("   - 4-finger grasp")
        hand.grasp_4()
        time.sleep(2.0)

        print("   - Home")
        hand.home()
        time.sleep(2.0)

        print("   - Pinch (index-thumb)")
        hand.pinch_it()
        time.sleep(2.0)

        # Read tactile sensors
        tactile = hand.get_tactile()
        print(f"\n5. Tactile readings: {tactile}")

        # Control loop statistics
        if hand.stats:
            print(f"\n6. Control loop stats:")
            print(f"   Iterations: {hand.stats.iterations}")
            print(f"   Avg period: {hand.stats.avg_period * 1000:.2f} ms")
            print(f"   Missed deadlines: {hand.stats.missed_deadlines}")

        # Return to home
        print("\n7. Returning to home...")
        hand.home()
        time.sleep(1.0)

    except KeyboardInterrupt:
        print("\n\nInterrupted by user")
    except Exception as e:
        print(f"\nError: {e}")
    finally:
        # Disconnect
        print("\n8. Disconnecting...")
        hand.disconnect()
        print("   Done!")


def example_with_context_manager():
    """Alternative using context manager."""
    print("\nUsing context manager:")

    with AllegroHand(hand_type="right", can_channel="can0") as hand:
        hand.home()
        time.sleep(1.0)

        positions = hand.get_positions()
        print(f"Positions: {positions}")

        hand.grasp_3()
        time.sleep(1.0)

    # Automatically disconnected here
    print("Disconnected automatically")


if __name__ == "__main__":
    main()

# Allegro Hand Python Library

A pure Python library for controlling Allegro Hand V5 robotic hand **without ROS dependencies**.

## Features

- **No ROS required** - Direct CAN communication via SocketCAN
- **Simple API** - High-level methods for grasps and position control
- **Smooth motion** - Minimum-jerk trajectory interpolation for controlled movements
- **Real-time control** - ~500Hz control loop with BHand grasp algorithms
- **Full access** - Position reading, torque control, tactile sensing
- **Visualization** - Optional 3D visualization using viser and URDF
- **Calibration tools** - Scripts to calibrate joint ranges for your specific hand
- **Pythonic** - Context managers, callbacks, NumPy arrays

## Installation

### Prerequisites

1. **Linux with SocketCAN support** (Ubuntu 20.04/22.04 recommended)

2. **Set up CAN interface:**
   ```bash
   # Load kernel modules
   sudo modprobe can
   sudo modprobe can_raw
   sudo modprobe vcan  # For testing without hardware

   # Configure CAN interface (adjust for your hardware)
   sudo ip link set can0 type can bitrate 1000000
   sudo ip link set can0 up

   # Verify
   ip link show can0
   ```

### Install from source

```bash
cd allegro-hand
pip install -e .
```

### Install with visualization support

```bash
pip install -e ".[viz]"
```

### Install with development tools

```bash
pip install -e ".[dev]"
```

### Using pixi (recommended)

```bash
# Install pixi if you haven't
curl -fsSL https://pixi.sh/install.sh | bash

# Default environment (core only)
pixi install

# With visualization
pixi install -e viz

# With dev tools + visualization
pixi install -e dev
```

## Quick Start

```python
from allegro_hand import AllegroHand

# Connect to hand
hand = AllegroHand(hand_type="right", can_channel="can0")
hand.connect()

# Execute grasps
hand.home()
hand.grasp_3()
hand.pinch()

# Read sensor data
positions = hand.get_positions()  # 16 joint angles in radians
tactile = hand.get_tactile()      # 4 fingertip force values

# Position control with smooth motion (2 second trajectory)
target = [0.0] * 16
target[1] = 0.5  # Bend index finger
hand.move_to(target, duration=2.0)

# Disconnect
hand.disconnect()
```

### Using Context Manager

```python
with AllegroHand(hand_type="right", can_channel="can0") as hand:
    hand.home()
    hand.grasp_4()
    positions = hand.get_positions()
# Automatically disconnects
```

## API Reference

### Control Modes Overview

The library provides three levels of control, from highest to lowest level:

| Mode | Methods | Description |
|------|---------|-------------|
| **BHand Grasps** | `home()`, `grasp_3()`, `grasp_4()`, `pinch_it()`, `pinch_mt()`, `envelop()`, `gravity_comp()` | Predefined motions using the BHand library. Trajectories and torques computed internally. |
| **Direct Position** | `move_to(positions, duration=...)` | Specify target positions with smooth interpolation. You control the trajectory timing. |
| **Direct Torque** | `set_torques()` in `torque_mode()` | Raw torque commands. Full control, no safety limits. |

### Constructor

```python
AllegroHand(
    hand_type="right",      # "left" or "right"
    hardware_type="B",      # "A" (non-geared) or "B" (geared)
    can_channel="can0",     # CAN interface name
    control_frequency=500,  # Control loop Hz
    strict=False,           # Raise exceptions on errors
)
```

### Connection

| Method | Description |
|--------|-------------|
| `connect()` | Connect to hand and start control loop |
| `disconnect()` | Stop control loop and disconnect |
| `set_strict_mode(bool)` | Enable/disable exception raising |

### BHand Grasps (Library-Controlled)

These methods use the **BHand library** (`libBHand.so`) for trajectory generation and torque computation. The library handles the motion internally with its own timing and PD gains.

| Method | Description |
|--------|-------------|
| `home()` | Move to home position |
| `grasp_3()` | 3-finger grasp (index, middle, thumb) |
| `grasp_4()` | 4-finger grasp (all fingers) |
| `pinch_it()` | Index-thumb pinch |
| `pinch_mt()` | Middle-thumb pinch |
| `envelop()` | Enveloping grasp |
| `gravity_comp()` | Gravity compensation mode (motors active, hand compliant) |
| `off()` | Turn off motors |

**Note:** Use `set_motion_time()` and `set_grasp_force()` to adjust BHand grasp behavior.

### Direct Position Control

These methods bypass BHand's trajectory generation and give you direct control over joint positions.

| Method | Description |
|--------|-------------|
| `move_to(positions, duration=None)` | Move to joint positions with optional smooth trajectory |
| `get_positions()` | Get current joint positions |
| `get_velocities()` | Get current joint velocities |
| `get_torques()` | Get commanded torques |

#### Smooth Motion (Recommended)

Use the `duration` parameter for smooth, controlled motion with minimum-jerk trajectory interpolation:

```python
# Smooth 2-second motion (minimum-jerk trajectory, library-independent)
hand.move_to(target_positions, duration=2.0)

# Instant target change (uses BHand's PD controller, can be jerky)
hand.move_to(target_positions)
```

When `duration` is specified, the library computes intermediate waypoints using a minimum-jerk trajectory (S-curve), resulting in smooth acceleration and deceleration. Without `duration`, the target is sent directly to BHand's PD controller, which can produce abrupt motion.

### Sensing

| Method | Description |
|--------|-------------|
| `get_tactile()` | Get tactile sensor readings (4 values) |
| `get_fingertip_positions()` | Get FK fingertip positions (x, y, z) |

### BHand Parameters

These parameters configure the BHand library's internal behavior for grasp commands.

| Method | Description |
|--------|-------------|
| `set_motion_time(seconds)` | Set movement duration for BHand grasps |
| `set_grasp_force(force)` | Set grasping force for BHand grasps |
| `set_orientation(roll, pitch, yaw)` | Set palm orientation for gravity compensation |
| `set_pd_gains(kp, kd)` | Set PD control gains used by BHand |

**Note:** These parameters only affect BHand-controlled motions (`home()`, `grasp_3()`, etc.). They do not affect `move_to()` with `duration` specified.

### Direct Torque Control

Bypass all position control and send torques directly to the motors. Use with caution.

```python
# Direct torque control (bypasses BHand entirely)
with hand.torque_mode():
    hand.set_torques([...])  # 16 torque values in Nm
```

### Callbacks

```python
# Called every control cycle (~500Hz)
def on_position(time_s, positions):
    print(f"Time: {time_s}, Pos: {positions}")

hand.set_position_callback(on_position)
```

### Emergency Stop

```python
hand.emergency_stop()       # Immediately stop
hand.reset_emergency_stop() # Allow operation again
```

## Joint Ordering

The hand has 16 joints (4 per finger):

| Index | Finger | Joint |
|-------|--------|-------|
| 0-3 | Index | rotation, MCP, PIP, DIP |
| 4-7 | Middle | rotation, MCP, PIP, DIP |
| 8-11 | Ring/Pinky | rotation, MCP, PIP, DIP |
| 12-15 | Thumb | rotation, MCP, PIP, DIP |

## Examples

See the `examples/` directory:

| Example | Description |
|---------|-------------|
| `basic_control.py` | Connect, grasp, read sensors |
| `position_control.py` | Move to specific positions with smooth trajectories |
| `torque_control.py` | Gravity compensation, direct torque control |
| `calibrate_hand.py` | Calibrate joint ranges for your specific hand |
| `visualize_hand.py` | 3D visualization with viser (requires `viz` extras) |

### Running Examples

```bash
# Basic examples (default environment)
pixi run python examples/basic_control.py
pixi run python examples/position_control.py
pixi run python examples/torque_control.py gravity

# Calibration
pixi run python examples/calibrate_hand.py --monitor --hand left
pixi run python examples/calibrate_hand.py --thumb-only --auto --hand left

# Visualization (requires viz environment)
pixi run -e viz python examples/visualize_hand.py --no-hardware
pixi run -e viz python examples/visualize_hand.py --hand left --can can0
```

### Calibration

Each hand may have different encoder offsets. Use the calibration script to find the actual joint ranges:

```bash
# Live monitor - see positions as you move the hand
pixi run python examples/calibrate_hand.py --monitor --hand left

# Calibrate thumb joints (5 seconds per joint)
pixi run python examples/calibrate_hand.py --thumb-only --auto --duration 5 --hand left

# Save calibration to file
pixi run python examples/calibrate_hand.py --output my_hand_calibration.json --hand left
```

### Visualization

Real-time 3D visualization of the hand using actual URDF meshes:

```bash
# Demo mode (no hardware) - use sliders to control
pixi run -e viz python examples/visualize_hand.py --no-hardware --port 8080

# Connected to real hand
pixi run -e viz python examples/visualize_hand.py --hand left --can can0 --port 8080
```

Then open http://localhost:8080 in your browser.

## Architecture

```
allegro_hand/
├── hand.py          # High-level AllegroHand class
├── control_loop.py  # 500Hz control thread
├── can_driver.py    # SocketCAN communication
├── bhand.py         # ctypes wrapper for libBHand.so
├── urdf/            # URDF files for visualization
├── meshes/          # STL mesh files
└── lib/
    └── libBHand.so  # Precompiled grasp algorithm library
```

### Control Flow

```
User API (hand.py)
       │
       ▼
Control Loop (500Hz thread)
       │
       ├──► BHand Library (grasp algorithms)
       │           │
       │           ▼
       │    Compute torques
       │
       ▼
CAN Driver (python-can)
       │
       ▼
SocketCAN → Allegro Hand Hardware
```

## Hardware Setup

### CAN Interface

The Allegro Hand communicates over CAN bus at 1 Mbps. Common setups:

**USB-CAN Adapter (e.g., PCAN-USB):**
```bash
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

**Built-in CAN (e.g., Raspberry Pi with MCP2515):**
```bash
# Add to /boot/config.txt:
# dtoverlay=mcp2515-can0,oscillator=16000000,interrupt=25

sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
```

### Permissions

To use CAN without sudo, add your user to the `dialout` group:
```bash
sudo usermod -a -G dialout $USER
# Log out and back in
```

Or set capabilities:
```bash
sudo setcap cap_net_admin,cap_net_raw+ep $(which python3)
```

## Troubleshooting

### "Network is down"

CAN interface not configured:
```bash
sudo ip link set can0 up
```

### "No buffer space available"

CAN transmit queue full. The hand may not be connected or powered:
```bash
# Check CAN statistics
ip -s link show can0

# Reset interface
sudo ip link set can0 down
sudo ip link set can0 up
```

### "libBHand.so not found"

The library should be bundled with the package. If not:
```bash
# Install system-wide
sudo cp libBHand.so /usr/local/lib/
sudo ldconfig
```

### Connection timeout

- Check CAN wiring
- Verify hand is powered
- Try `candump can0` to see if messages are received

### Thumb positions look wrong

Each hand has different encoder calibration. Run the calibration script:
```bash
pixi run python examples/calibrate_hand.py --thumb-only --monitor --hand left
```

## BHand Library

The BHand library (`libBHand.so`) is a precompiled grasp algorithm library from Wonik Robotics. It provides:

- Predefined grasp primitives
- PD joint control
- Gravity compensation
- Forward kinematics

**Supported architectures:**
- x86-64 (default)
- ARM64 (download from [Wonikrobotics-git/Bhandlib_ARM](https://github.com/Wonikrobotics-git/Bhandlib_ARM))

## License

This project is licensed under the **MIT License** - see [LICENSE](LICENSE) for details.

### Third-Party Licenses

The following components are derived from Wonik Robotics and are licensed under the **BSD 3-Clause License** (see [LICENSES/WONIK-BSD-3-CLAUSE.txt](LICENSES/WONIK-BSD-3-CLAUSE.txt)):

- `src/allegro_hand/lib/libBHand.so` - BHand grasp algorithm library
- `src/allegro_hand/urdf/*.urdf` - URDF robot description files
- `src/allegro_hand/meshes/*.stl` - 3D mesh files

## Credits

- **Wonik Robotics** for the Allegro Hand hardware, BHand library, URDF models, and mesh files
- Original ROS drivers by Sean Yi and the Wonik Robotics team

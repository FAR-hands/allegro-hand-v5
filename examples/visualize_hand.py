#!/usr/bin/env python3
"""
Real-time visualization of Allegro Hand using viser with URDF.

This script:
1. Loads the official Allegro Hand URDF with meshes
2. Connects to the physical hand (optional)
3. Visualizes the hand in real-time as it moves

Usage:
    python visualize_hand.py                    # Right hand, type B
    python visualize_hand.py --hand left        # Left hand
    python visualize_hand.py --type A           # Non-geared type A
    python visualize_hand.py --no-hardware      # Visualization only (no hand)
"""

import argparse
import time
from pathlib import Path

import numpy as np
import trimesh
import trimesh.transformations as tra
import viser


def get_urdf_path(hand_type: str = "right", hardware_type: str = "B") -> Path:
    """Get the path to the appropriate URDF file."""
    import allegro_hand

    package_dir = Path(allegro_hand.__file__).parent
    urdf_name = f"allegro_hand_description_{hand_type}_{hardware_type}.urdf"
    return package_dir / "urdf" / urdf_name


def get_meshes_dir() -> Path:
    """Get the path to the meshes directory."""
    import allegro_hand

    package_dir = Path(allegro_hand.__file__).parent
    return package_dir / "meshes"


def patch_yourdfpy():
    """Patch yourdfpy to fix a bug in FK computation with list-based dof indices."""
    from yourdfpy import URDF

    def patched_fk(self, joint, q=None):
        origin = np.eye(4) if joint.origin is None else joint.origin

        if joint.mimic is not None:
            if joint.mimic.joint in self.actuated_joint_names:
                mimic_joint_index = self.actuated_joint_names.index(joint.mimic.joint)
                q = (
                    self._cfg[mimic_joint_index] * joint.mimic.multiplier
                    + joint.mimic.offset
                )
            else:
                q = 0.0 + joint.mimic.offset

        if joint.type in ["revolute", "prismatic", "continuous"]:
            if q is None:
                dof_idx = self.actuated_dof_indices[
                    self.actuated_joint_names.index(joint.name)
                ]
                # FIX: dof_idx is a list, we need the first element
                if isinstance(dof_idx, list):
                    dof_idx = dof_idx[0]
                q = self.cfg[dof_idx]
                # FIX: q might still be an array
                if isinstance(q, np.ndarray):
                    q = float(q.item() if q.size == 1 else q[0])

            if joint.type == "prismatic":
                matrix = origin @ tra.translation_matrix(q * joint.axis)
            else:
                matrix = origin @ tra.rotation_matrix(float(q), joint.axis)
        else:
            matrix = origin

        return matrix, q

    URDF._forward_kinematics_joint = patched_fk


# Apply patch before any URDF loading
patch_yourdfpy()


# Joint name mapping from URDF to our index
JOINT_NAMES = [
    "joint_0_0",  # Index spread
    "joint_1_0",  # Index MCP
    "joint_2_0",  # Index PIP
    "joint_3_0",  # Index DIP
    "joint_4_0",  # Middle spread
    "joint_5_0",  # Middle MCP
    "joint_6_0",  # Middle PIP
    "joint_7_0",  # Middle DIP
    "joint_8_0",  # Ring spread
    "joint_9_0",  # Ring MCP
    "joint_10_0",  # Ring PIP
    "joint_11_0",  # Ring DIP
    "joint_12_0",  # Thumb rotation
    "joint_13_0",  # Thumb MCP
    "joint_14_0",  # Thumb PIP
    "joint_15_0",  # Thumb DIP
]


def matrix_to_pos_wxyz(matrix: np.ndarray) -> tuple:
    """Extract position and wxyz quaternion from 4x4 transformation matrix."""
    pos = matrix[:3, 3]
    # Convert rotation matrix to quaternion (wxyz format)
    quat = tra.quaternion_from_matrix(matrix)  # Returns wxyz
    return pos, quat


class AllegroHandVisualizer:
    """Real-time visualizer for Allegro Hand using viser and URDF."""

    def __init__(
        self,
        server: viser.ViserServer,
        hand_type: str = "right",
        hardware_type: str = "B",
    ):
        self.server = server
        self.hand_type = hand_type
        self.hardware_type = hardware_type
        self.joint_positions = np.zeros(16)

        # Load URDF
        urdf_path = get_urdf_path(hand_type, hardware_type)
        meshes_dir = get_meshes_dir()

        if not urdf_path.exists():
            raise FileNotFoundError(f"URDF not found: {urdf_path}")

        # Load URDF with yourdfpy
        from yourdfpy import URDF

        self.urdf = URDF.load(
            str(urdf_path),
            mesh_dir=str(meshes_dir),
        )

        self._setup_scene()
        self._mesh_handles = {}
        self._load_meshes()

    def _setup_scene(self):
        """Set up the scene."""
        self.server.scene.add_grid(
            "/grid",
            width=0.3,
            height=0.3,
            width_segments=6,
            height_segments=6,
            plane="xy",
        )

    def _load_meshes(self):
        """Load all link meshes into viser."""
        scene = self.urdf.scene

        # Get all geometry nodes from the scene
        for node_name in scene.graph.nodes_geometry:
            # Get the geometry for this node
            transform, geometry_name = scene.graph[node_name]

            if geometry_name is None:
                continue

            geometry = scene.geometry.get(geometry_name)
            if geometry is None:
                continue

            # Convert to trimesh if needed
            if isinstance(geometry, trimesh.Trimesh):
                mesh = geometry
            elif hasattr(geometry, "to_mesh"):
                mesh = geometry.to_mesh()
            else:
                continue

            # Add mesh to viser
            pos, wxyz = matrix_to_pos_wxyz(transform)
            handle = self.server.scene.add_mesh_trimesh(
                f"/hand/{node_name}",
                mesh,
                position=pos,
                wxyz=wxyz,
            )
            self._mesh_handles[node_name] = handle

    def update(self, joint_positions: np.ndarray):
        """Update the visualization with new joint positions."""
        self.joint_positions = joint_positions.copy()

        # Build configuration dict for yourdfpy
        config = {name: float(joint_positions[i]) for i, name in enumerate(JOINT_NAMES)}

        # Update URDF configuration
        self.urdf.update_cfg(config)

        # Update mesh transforms
        scene = self.urdf.scene
        for node_name, handle in self._mesh_handles.items():
            transform, _ = scene.graph[node_name]
            pos, wxyz = matrix_to_pos_wxyz(transform)
            handle.position = pos
            handle.wxyz = wxyz


def main():
    parser = argparse.ArgumentParser(description="Visualize Allegro Hand in real-time")
    parser.add_argument(
        "--hand",
        type=str,
        default="right",
        choices=["left", "right"],
        help="Hand type (left or right)",
    )
    parser.add_argument(
        "--type",
        type=str,
        default="B",
        choices=["A", "B"],
        help="Hardware type (A=non-geared, B=geared)",
    )
    parser.add_argument(
        "--can",
        type=str,
        default="can0",
        help="CAN interface name",
    )
    parser.add_argument(
        "--no-hardware",
        action="store_true",
        help="Run without hardware (demo mode with sliders)",
    )
    parser.add_argument(
        "--port",
        type=int,
        default=8080,
        help="Viser server port",
    )
    args = parser.parse_args()

    # Create viser server
    server = viser.ViserServer(port=args.port)
    print(f"Viser server started at http://localhost:{args.port}")

    # Create visualizer
    visualizer = AllegroHandVisualizer(
        server, hand_type=args.hand, hardware_type=args.type
    )

    if args.no_hardware:
        # Demo mode with sliders
        print("Running in demo mode (no hardware)")
        print("Use the sliders in the viser GUI to control the hand")

        # Add sliders for each joint
        sliders = {}
        finger_names = ["Index", "Middle", "Ring", "Thumb"]
        joint_names = ["Spread", "MCP", "PIP", "DIP"]

        with server.gui.add_folder("Joint Controls"):
            for i in range(16):
                finger = finger_names[i // 4]
                joint = joint_names[i % 4]

                if i % 4 == 0:
                    # Spread joints have different range
                    slider = server.gui.add_slider(
                        f"{finger} {joint}",
                        min=-0.5,
                        max=0.5,
                        step=0.01,
                        initial_value=0.0,
                    )
                else:
                    slider = server.gui.add_slider(
                        f"{finger} {joint}",
                        min=-0.1,
                        max=1.8,
                        step=0.01,
                        initial_value=0.3 if joint != "Spread" else 0.0,
                    )
                sliders[i] = slider

        # Add preset buttons
        with server.gui.add_folder("Presets"):
            home_btn = server.gui.add_button("Home")
            fist_btn = server.gui.add_button("Fist")
            open_btn = server.gui.add_button("Open")
            point_btn = server.gui.add_button("Point")

        # Preset positions
        presets = {
            "home": np.array([0.0, 0.3, 0.3, 0.3] * 3 + [1.0, 0.3, 0.3, 0.3]),
            "fist": np.array([0.0, 1.5, 1.5, 1.5] * 3 + [1.2, 0.8, 1.2, 1.2]),
            "open": np.array([0.0, 0.0, 0.0, 0.0] * 3 + [0.5, 0.0, 0.0, 0.0]),
            "point": np.array(
                [0.0, 0.0, 0.0, 0.0]  # Index extended
                + [0.0, 1.5, 1.5, 1.5] * 2  # Middle, Ring closed
                + [1.2, 0.8, 1.2, 1.2]  # Thumb closed
            ),
        }

        def apply_preset(name):
            for i, val in enumerate(presets[name]):
                sliders[i].value = val

        @home_btn.on_click
        def _(_):
            apply_preset("home")

        @fist_btn.on_click
        def _(_):
            apply_preset("fist")

        @open_btn.on_click
        def _(_):
            apply_preset("open")

        @point_btn.on_click
        def _(_):
            apply_preset("point")

        # Update loop
        try:
            while True:
                positions = np.array([sliders[i].value for i in range(16)])
                visualizer.update(positions)
                time.sleep(0.02)
        except KeyboardInterrupt:
            print("\nShutting down...")

    else:
        # Hardware mode
        try:
            from allegro_hand import AllegroHand
        except ImportError:
            print("Error: allegro_hand package not found")
            print("Install with: pip install -e .")
            return

        print(f"Connecting to {args.hand} hand on {args.can}...")

        # Add status display
        with server.gui.add_folder("Status"):
            status_text = server.gui.add_text("Status", initial_value="Connecting...")
            freq_text = server.gui.add_text("Update Rate", initial_value="-- Hz")

        # Add grasp buttons
        with server.gui.add_folder("Grasps"):
            home_btn = server.gui.add_button("Home")
            grasp3_btn = server.gui.add_button("Grasp 3")
            grasp4_btn = server.gui.add_button("Grasp 4")
            pinch_btn = server.gui.add_button("Pinch")
            gravity_btn = server.gui.add_button("Gravity Comp")
            off_btn = server.gui.add_button("Off")

        hand = None

        try:
            hand = AllegroHand(
                hand_type=args.hand,
                hardware_type=args.type,
                can_channel=args.can,
            )
            hand.connect()
            status_text.value = "Connected"

            # Set up button callbacks
            @home_btn.on_click
            def _(_):
                hand.home()

            @grasp3_btn.on_click
            def _(_):
                hand.grasp_3()

            @grasp4_btn.on_click
            def _(_):
                hand.grasp_4()

            @pinch_btn.on_click
            def _(_):
                hand.pinch()

            @gravity_btn.on_click
            def _(_):
                hand.gravity_comp()

            @off_btn.on_click
            def _(_):
                hand.off()

            # Main loop
            last_time = time.time()
            frame_count = 0

            while True:
                # Get current positions
                positions = hand.get_positions()
                visualizer.update(positions)

                # Update frequency display
                frame_count += 1
                current_time = time.time()
                if current_time - last_time >= 1.0:
                    freq_text.value = f"{frame_count:.0f} Hz"
                    frame_count = 0
                    last_time = current_time

                time.sleep(0.02)  # ~50Hz visualization update

        except KeyboardInterrupt:
            print("\nShutting down...")
        except Exception as e:
            print(f"Error: {e}")
            import traceback

            traceback.print_exc()
        finally:
            if hand:
                hand.disconnect()


if __name__ == "__main__":
    main()

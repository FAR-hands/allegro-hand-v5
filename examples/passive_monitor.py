#!/usr/bin/env python3
"""
Allegro Hand status monitor.

Reads CAN packets from can0, decodes joint positions, fingertip pressure,
hand info and error frames. Displays a live-updating terminal view.

Note: Temperature (0x38-0x3B) and SET_PERIOD (0x81) are NOT part of the
AllegroHand V5 CAN protocol (see user manual section 11.2).

Usage:
    python passive_monitor.py [--channel can0]
"""

import argparse
import signal
import struct
import time
from datetime import timedelta

import can
import math

# CAN Message IDs (AllegroHand V5, user manual section 11.2)
ID_CMD_SYSTEM_ON  = 0x40
ID_CMD_SYSTEM_OFF = 0x41
ID_RTR_HAND_INFO  = 0x80   # RTR: product info + servo status
ID_RTR_SERIAL     = 0x88   # RTR: serial number
ID_RTR_FINGER_POSE = 0x20  # RTR base; +0..3 per finger
ID_MSG_FINGERTIP_1 = 0x50  # unsolicited: pressure sensors #1
ID_MSG_FINGERTIP_2 = 0x52  # unsolicited: pressure sensors #2
ID_MSG_ERROR      = 0xEE   # error frame from hand

NUM_FINGERS = 4
NUM_JOINTS_PER_FINGER = 4
NUM_JOINTS = NUM_FINGERS * NUM_JOINTS_PER_FINGER

POSITION_SCALE = (math.pi / 180.0) * 0.088  # raw int16 -> radians

FINGER_NAMES = ["Index ", "Middle", "Ring  ", "Thumb "]


def clear_screen():
    print("\033[2J\033[H", end="", flush=True)


class HandMonitor:
    def __init__(self, channel: str):
        self.channel = channel

        self.bus = None
        self.running = False
        self.start_time = 0.0

        # Hand info
        self.hw_version = "?"
        self.fw_version = "?"
        self.serial = "?"
        self.hand_type = "?"
        self.hardware_type = "?"
        self.servo_on = False

        # Sensor state
        self.positions = [0.0] * NUM_JOINTS
        self.fingertip = [0, 0, 0, 0]      # pressure (raw) per finger
        self.pos_received = [False] * NUM_FINGERS
        self.fingertip_received = False

        # Stats
        self.msg_count = 0
        self.pos_count = 0
        self.error_count = 0
        self.last_rate_time = 0.0
        self.last_msg_count = 0
        self.msg_rate = 0.0
        self.last_errors: list[str] = []

    # ------------------------------------------------------------------
    # CAN helpers  (wire ID = logical ID << 2)
    # ------------------------------------------------------------------

    def _send(self, arb_id: int, data: bytes = b"", is_rtr: bool = False):
        msg = can.Message(
            arbitration_id=arb_id << 2,
            data=data,
            is_remote_frame=is_rtr,
            is_extended_id=False,
        )
        self.bus.send(msg)

    def _recv(self, timeout: float = 0.002):
        msg = self.bus.recv(timeout=timeout)
        if msg is None or msg.is_error_frame:
            return None
        arb_id = msg.arbitration_id >> 2
        return arb_id, bytes(msg.data)

    # ------------------------------------------------------------------
    # Protocol helpers
    # ------------------------------------------------------------------

    def _flush(self):
        for _ in range(200):
            if self.bus.recv(timeout=0.001) is None:
                break

    def _request_hand_info(self):
        self._send(ID_RTR_HAND_INFO, is_rtr=True)

    def _request_serial(self):
        self._send(ID_RTR_SERIAL, is_rtr=True)

    def _request_all_positions(self):
        for i in range(NUM_FINGERS):
            self._send(ID_RTR_FINGER_POSE + i, is_rtr=True)

    # ------------------------------------------------------------------
    # Packet parsers
    # ------------------------------------------------------------------

    def _parse(self, arb_id: int, data: bytes):
        self.msg_count += 1

        if arb_id == ID_RTR_HAND_INFO and len(data) >= 7:
            self.hw_version = f"0x{data[1]:02X}{data[0]:02X}"
            self.fw_version = f"0x{data[3]:02X}{data[2]:02X}"
            self.servo_on = bool(data[6] & 0x01)

        elif arb_id == ID_RTR_SERIAL and len(data) >= 8:
            self.serial = data[:8].decode("ascii", errors="replace").strip("\x00")
            if len(self.serial) > 3:
                self.hand_type = "right" if self.serial[3] == "R" else "left"
            if len(self.serial) > 2:
                self.hardware_type = self.serial[2]

        elif ID_RTR_FINGER_POSE <= arb_id <= ID_RTR_FINGER_POSE + 3:
            finger_idx = arb_id - ID_RTR_FINGER_POSE
            if len(data) >= 8:
                raw = struct.unpack("<hhhh", data[:8])
                base = finger_idx * NUM_JOINTS_PER_FINGER
                for i, v in enumerate(raw):
                    self.positions[base + i] = v * POSITION_SCALE
                self.pos_received[finger_idx] = True
                self.pos_count += 1

        elif arb_id in (ID_MSG_FINGERTIP_1, ID_MSG_FINGERTIP_2) and len(data) >= 8:
            t1, t2 = struct.unpack("<ii", data[:8])
            if arb_id == ID_MSG_FINGERTIP_1:
                self.fingertip[0] = t1
                self.fingertip[1] = t2
            else:
                self.fingertip[2] = t1
                self.fingertip[3] = t2
            self.fingertip_received = True

        elif arb_id == ID_MSG_ERROR:
            self.error_count += 1
            err_hex = data.hex() if data else "(no payload)"
            self.last_errors.append(f"t={time.time()-self.start_time:.1f}s  {err_hex}")
            self.last_errors = self.last_errors[-5:]   # keep last 5

    # ------------------------------------------------------------------
    # Display
    # ------------------------------------------------------------------

    def _render(self):
        now = time.time()
        elapsed = now - self.start_time
        td = str(timedelta(seconds=int(elapsed)))

        if now - self.last_rate_time >= 1.0:
            dt = now - self.last_rate_time if self.last_rate_time else 1.0
            self.msg_rate = (self.msg_count - self.last_msg_count) / dt
            self.last_msg_count = self.msg_count
            self.last_rate_time = now

        clear_screen()
        print("=" * 62)
        print("  Allegro Hand V5 Monitor — Ctrl+C to exit")
        print("=" * 62)
        print(f"  Uptime: {td}  |  CAN: {self.channel}  |  "
              f"Msgs: {self.msg_count} ({self.msg_rate:.0f}/s)  |  "
              f"Errors: {self.error_count}")
        print()

        # Hand info
        print("  HAND INFO")
        print(f"    HW: {self.hw_version}   FW: {self.fw_version}")
        print(f"    Serial: {self.serial}   Type: {self.hand_type}   "
              f"Hardware: {self.hardware_type}")
        servo_str = "\033[92mON\033[0m" if self.servo_on else "\033[91mOFF\033[0m"
        print(f"    Servo : {servo_str}")
        print()

        # Positions
        print("  POSITIONS (radians)")
        any_pos = any(self.pos_received)
        for f in range(NUM_FINGERS):
            base = f * NUM_JOINTS_PER_FINGER
            vals = self.positions[base:base + NUM_JOINTS_PER_FINGER]
            if any_pos:
                cells = "  ".join(
                    f"J{j}:{vals[j]:+6.3f}" for j in range(NUM_JOINTS_PER_FINGER)
                )
            else:
                cells = "(waiting for data...)"
            print(f"    {FINGER_NAMES[f]}: {cells}")
        print(f"    Position packets: {self.pos_count}")
        print()

        # Fingertip pressure
        print("  FINGERTIP PRESSURE")
        if self.fingertip_received:
            for f in range(NUM_FINGERS):
                bar_width = 20
                val = max(0, min(self.fingertip[f], 5000))
                filled = int(val / 5000 * bar_width)
                bar = "#" * filled + "-" * (bar_width - bar_width and 0 or bar_width - filled)
                print(f"    {FINGER_NAMES[f]}: {self.fingertip[f]:5d}  [{bar}]")
        else:
            print("    (no data)")
        print()

        # Recent errors
        if self.last_errors:
            print("  RECENT ERRORS (0xEE)")
            for e in self.last_errors:
                print(f"    {e}")
            print()

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------

    def run(self):
        print(f"Connecting to {self.channel} ...")
        self.bus = can.Bus(channel=self.channel, interface="socketcan", bitrate=1_000_000)
        self.start_time = time.time()
        self.last_rate_time = self.start_time
        self.running = True

        signal.signal(signal.SIGINT, self._on_sigint)
        signal.signal(signal.SIGTERM, self._on_sigint)

        try:
            self._flush()

            last_display = 0.0
            last_info_request = 0.0

            while self.running:
                result = self._recv(timeout=0.001)
                if result:
                    self._parse(*result)

                now = time.time()

                # Refresh display at ~10 Hz
                if now - last_display >= 0.1:
                    self._render()
                    last_display = now

                # Re-request hand info every 5 s
                if now - last_info_request >= 5.0:
                    self._request_hand_info()
                    last_info_request = now

        finally:
            self._shutdown()

    def _on_sigint(self, *_):
        self.running = False

    def _shutdown(self):
        print("\nShutting down...")
        try:
            if self.bus:
                self.bus.shutdown()
        except Exception:
            pass
        print("Done.")


def main():
    parser = argparse.ArgumentParser(description="Allegro Hand V5 status monitor")
    parser.add_argument("--channel", default="can0", help="CAN interface (default: can0)")
    args = parser.parse_args()

    monitor = HandMonitor(channel=args.channel)
    monitor.run()


if __name__ == "__main__":
    main()

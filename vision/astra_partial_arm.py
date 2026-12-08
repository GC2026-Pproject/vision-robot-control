"""Read two OMX-F joints and show their link-to-hand distance in Astra RGB-D."""

from contextlib import contextmanager
import math
import time

import cv2
import numpy as np

from geometry import invert_se3, nearest_capsule, partial_arm_capsules, transform_points


MOTOR_IDS = (11, 12)
POSITION_ADDRESS = 132


def joint_radians(raw_position):
    signed = int.from_bytes(raw_position.to_bytes(4, "little"), "little", signed=True)
    return (signed - 2048) * math.tau / 4096


@contextmanager
def open_joint_reader():
    try:
        from dynamixel_sdk import PacketHandler, PortHandler
        from serial import SerialException
        from serial.tools.list_ports import comports
    except ImportError as error:
        raise RuntimeError("Install dynamixel-sdk and pyserial before reading OMX-F joints") from error

    boards = [p.device for p in comports() if (p.vid, p.pid) == (0x2F5D, 0x2202)]
    if len(boards) != 1:
        raise RuntimeError(f"Expected one OpenRB-150 on Windows, found {len(boards)}")
    port = PortHandler(boards[0])
    packets = PacketHandler(2.0)
    try:
        if not port.setBaudRate(1_000_000):
            raise RuntimeError(f"Could not open {boards[0]} at 1 Mbaud")
        time.sleep(0.6)

        def positions():
            angles = []
            for motor in MOTOR_IDS:
                value, communication, error = packets.read4ByteTxRx(port, motor, POSITION_ADDRESS)
                if communication or error:
                    return None
                angles.append(joint_radians(value))
            return tuple(angles)

        for motor in MOTOR_IDS:
            model, communication, error = packets.read2ByteTxRx(port, motor, 0)
            if communication or error or model != 1060:
                raise RuntimeError(f"ID {motor}: expected an XL430-W250 at 1 Mbaud")
            drive, communication, error = packets.read1ByteTxRx(port, motor, 10)
            if communication or error or drive & 1:
                raise RuntimeError(f"ID {motor}: normal encoder direction is required")
            offset, communication, error = packets.read4ByteTxRx(port, motor, 20)
            if communication or error or offset:
                raise RuntimeError(f"ID {motor}: current homing offset needs a separate calibration")

        print(f"{boards[0]} | read-only Present Position on ID 11 and ID 12", flush=True)
        yield positions
    except SerialException as error:
        raise RuntimeError(f"OpenRB-150 serial error on {boards[0]}: {error}") from error
    finally:
        if port.is_open:
            port.closePort()


class PartialArmOverlay:
    def __init__(self, base_from_camera, intrinsics):
        self.camera_from_base = invert_se3(base_from_camera)
        self.intrinsics = intrinsics
        self.aligned = False

    def project(self, points_base):
        points_camera = transform_points(self.camera_from_base, points_base)
        if np.any(points_camera[:, 2] < 0.05):
            return None
        projected = points_camera @ self.intrinsics.T
        return np.rint(projected[:, :2] / projected[:, 2:3]).astype(int)

    def draw(self, image, angles, hands):
        if angles is None:
            self.aligned = False
            return "Joint data unavailable | ID 11 and 12 both required", "Distance unavailable"

        capsules = partial_arm_capsules(*angles)
        for _, start_m, end_m, _ in capsules:
            pixels = self.project(np.stack((start_m, end_m)))
            if pixels is not None:
                start, end = map(tuple, pixels)
                cv2.line(image, start, end, (252, 191, 82), 3, cv2.LINE_AA)
                cv2.circle(image, end, 6, (252, 191, 82), 2, cv2.LINE_AA)

        angles_display = f"ID 11 {math.degrees(angles[0]):+.1f} deg | ID 12 {math.degrees(angles[1]):+.1f} deg"
        if not self.aligned:
            return angles_display, "Confirm overlay on base and upper arm  |  V enable distance  |  Q quit"

        closest = None
        min_gap = math.inf
        for hand in hands:
            gap, point_index, link_name, surface = nearest_capsule(hand.points_base_m, capsules)
            if gap < min_gap:
                min_gap = gap
                closest = hand, surface, link_name, hand.valid_indices[point_index]
        if closest is None:
            info = "Hand depth missing" if hands else "No hand detected"
            return angles_display, f"{info} | distance unavailable | V disable | Q quit"

        hand, surface, link_name, landmark = closest
        projected = self.project(surface[None, :])
        if projected is not None:
            tip = tuple(np.rint(hand.landmarks_px[landmark]).astype(int))
            cv2.line(image, tuple(projected[0]), tip, (239, 175, 255), 2, cv2.LINE_AA)
        label = link_name.replace("_", " ")
        details = f"Estimated gap {min_gap * 100:.1f} cm | {label} | hand depth {len(hand.valid_indices)}/21"
        return f"{angles_display} | {details}", "V disable distance | SPACE freeze | Q quit"

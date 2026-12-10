"""Astra UVC color and Orbbec OpenNI2 depth on native Linux."""
from contextlib import contextmanager
import ctypes as ct
from ctypes.util import find_library
import os
from pathlib import Path

import cv2
from openni_depth import (Frame, VideoMode, WIDTH, HEIGHT, DEPTH_SENSOR, DEPTH_1_MM,
                          VIDEO_MODE, check, read_depth)


def single_astra_uri(lib):
    # The URI is the first field in both the Orbbec and standard OpenNI2 ABI.
    # The later fields and array stride vary between the two SDKs.
    devices, count = ct.c_void_p(), ct.c_int()
    check(lib, "Enumerate depth devices", lib.oniGetDeviceList(ct.byref(devices), ct.byref(count)))
    try:
        if count.value != 1 or not devices:
            raise RuntimeError(f"Expected one OpenNI depth device, found {count.value}. Check the Orbbec driver and USB permissions.")
        uri = ct.string_at(devices, 256).split(b"\0", 1)[0]
        if not uri:
            raise RuntimeError("OpenNI returned an empty device URI")
        usb = Path("/sys/bus/usb/devices")
        astra = [f for f in usb.glob("*/idVendor") if f.read_text().strip().lower() == "2bc5"
                 and (f.parent / "idProduct").read_text().strip().lower() == "0403"]
        if len(astra) != 1:
            raise RuntimeError("Expected the single calibrated Astra Pro depth device (2bc5:0403)")
        return uri
    finally:
        lib.oniReleaseDeviceList(devices)


@contextmanager
def color_camera():
    device = os.environ.get("ASTRA_COLOR_DEVICE", "/dev/video2")
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            raise RuntimeError(f"Cannot open Astra RGB {device}")
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        cap.set(cv2.CAP_PROP_FPS, 30)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        yield cap
    finally:
        cap.release()


@contextmanager
def rgbd_camera():
    root = os.environ.get("ASTRA_OPENNI_DIR")
    lib = ct.CDLL(str(Path(root) / "libOpenNI2.so") if root else
                  (find_library("OpenNI2") or "libOpenNI2.so"))
    lib.oniGetExtendedError.restype = ct.c_char_p
    lib.oniFrameRelease.argtypes = [ct.POINTER(Frame)]
    lib.oniCoordinateConverterDepthToWorld.argtypes = [
        ct.c_void_p, ct.c_float, ct.c_float, ct.c_float, *([ct.POINTER(ct.c_float)] * 3)]
    if lib.oniInitialize(2003):
        check(lib, "Initialize OpenNI2", lib.oniInitialize(2002))
    device, stream = ct.c_void_p(), ct.c_void_p()
    started = False
    try:
        check(lib, "Open Astra", lib.oniDeviceOpen(single_astra_uri(lib), ct.byref(device)))
        check(lib, "Create depth stream", lib.oniDeviceCreateStream(device, DEPTH_SENSOR, ct.byref(stream)))
        for prop, value in ((VIDEO_MODE, VideoMode(DEPTH_1_MM, WIDTH, HEIGHT, 30)), (7, ct.c_int(0))):
            check(lib, "Configure depth stream", lib.oniStreamSetProperty(stream, prop, ct.byref(value), ct.sizeof(value)))
        check(lib, "Start depth stream", lib.oniStreamStart(stream))
        started = True
        read_depth(lib, stream)
        with color_camera() as cap:
            yield cap, lib, stream
    finally:
        if started:
            lib.oniStreamStop(stream)
        if stream:
            lib.oniStreamDestroy(stream)
        if device:
            lib.oniDeviceClose(device)
        lib.oniShutdown()


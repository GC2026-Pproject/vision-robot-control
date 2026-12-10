"""OpenNI C bindings for millimetre depth from the legacy Astra Pro on Windows."""

import ctypes as ct

import numpy as np


ASTRA_DEPTH_USB_ID = (0x2BC5, 0x0403)
DEPTH_SENSOR = 3
DEPTH_1_MM = 100
VIDEO_MODE = 3
WIDTH, HEIGHT = 640, 480


class DeviceInfo(ct.Structure):
    _fields_ = [
        ("uri", ct.c_char * 256),
        ("vendor", ct.c_char * 256),
        ("name", ct.c_char * 256),
        ("serial", ct.c_char * 256),
        ("vid", ct.c_uint16),
        ("pid", ct.c_uint16),
    ]


class VideoMode(ct.Structure):
    _fields_ = [("format", ct.c_int), ("width", ct.c_int),
                ("height", ct.c_int), ("fps", ct.c_int)]


class Frame(ct.Structure):
    _fields_ = [
        ("size", ct.c_int), ("data", ct.c_void_p), ("sensor", ct.c_int),
        ("timestamp", ct.c_uint64), ("index", ct.c_int),
        ("width", ct.c_int), ("height", ct.c_int), ("mode", VideoMode),
        ("crop", ct.c_int), ("crop_x", ct.c_int), ("crop_y", ct.c_int),
        ("stride", ct.c_int),
    ]


def check(library, operation, status):
    if status:
        detail = (library.oniGetExtendedError() or b"").decode(errors="replace").strip()
        raise RuntimeError(f"{operation} ({status}) {detail}")


def astra_uri(library):
    devices = ct.POINTER(DeviceInfo)()
    count = ct.c_int()
    check(library, "List OpenNI devices", library.oniGetDeviceList(ct.byref(devices), ct.byref(count)))
    try:
        uris = [bytes(info.uri) for info in devices[:count.value]
                if (info.vid, info.pid) == ASTRA_DEPTH_USB_ID]
    finally:
        library.oniReleaseDeviceList(devices)
    if len(uris) != 1:
        raise RuntimeError(f"Expected one Astra depth device, found {len(uris)}")
    return uris[0]


def read_depth(library, stream, *, with_id=False):
    index = ct.c_int()
    check(library, "Wait for depth frame",
          library.oniWaitForAnyStream(ct.byref(stream), 1, ct.byref(index), 2000))
    frame_ref = ct.POINTER(Frame)()
    check(library, "Read depth frame", library.oniStreamReadFrame(stream, ct.byref(frame_ref)))
    try:
        frame = frame_ref.contents
        if (
            not frame.data or frame.sensor != DEPTH_SENSOR or frame.mode.format != DEPTH_1_MM
            or frame.width <= 0 or frame.height <= 0 or frame.stride % 2
            or frame.stride < 2 * frame.width or frame.size < frame.stride * frame.height
        ):
            raise RuntimeError("Unexpected OpenNI depth frame format")
        data = ct.string_at(frame.data, frame.stride * frame.height)
        depth = np.frombuffer(data, dtype="<u2").reshape(frame.height, frame.stride // 2)
        pixels = depth[:, :frame.width]
        return (pixels, (frame.index, frame.timestamp)) if with_id else pixels
    finally:
        library.oniFrameRelease(frame_ref)

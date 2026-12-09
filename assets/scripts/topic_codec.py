# Copyright (c) Ranch Hand Robotics. All rights reserved.
# Licensed under the MIT License.

"""Pure framing and QoS decisions for the generic topic monitor.

This module does not import rclpy so it can be tested on a machine without ROS.
The subscriber process converts these decisions into Humble-compatible QoS profiles.
"""

import array
import json
import math
import struct

FRAME_MAGIC = b"RDE2"
FRAME_HEADER = struct.Struct("<4sII")
MAX_METADATA_BYTES = 1024 * 1024
MAX_PAYLOAD_BYTES = 32 * 1024 * 1024
BLOB_THRESHOLD = 4096
MAX_STRING_CHARS = 8192

# High-rate sensor types. The standard sensor profile is used only when it is
# already compatible with every publisher (best effort + volatile), or when no
# publisher has appeared yet. Reliable and transient-local publishers are matched
# instead, so latched maps and reliable sensors still connect.
SENSOR_TYPES = frozenset({
    "sensor_msgs/msg/Image",
    "sensor_msgs/msg/CompressedImage",
    "sensor_msgs/msg/PointCloud2",
    "sensor_msgs/msg/PointCloud",
    "sensor_msgs/msg/LaserScan",
    "sensor_msgs/msg/MultiEchoLaserScan",
    "sensor_msgs/msg/Imu",
    "sensor_msgs/msg/NavSatFix",
    "sensor_msgs/msg/Range",
    "sensor_msgs/msg/MagneticField",
    "sensor_msgs/msg/FluidPressure",
    "sensor_msgs/msg/Illuminance",
    "sensor_msgs/msg/RelativeHumidity",
    "sensor_msgs/msg/Temperature",
    "sensor_msgs/msg/Joy",
    "sensor_msgs/msg/JointState",
})


def clamp_rate(value, default=10.0):
    try:
        rate = float(value)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(rate):
        return default
    return min(30.0, max(1.0, rate))


def select_qos(publishers, message_type):
    """Choose one subscription profile compatible with every known publisher.

    Reliability request/offering: a best-effort subscription still receives from
    reliable publishers, but a reliable subscription does not receive from a
    best-effort publisher. Durability is the same shape: volatile hears
    transient-local publishers (without history), while transient-local does not
    connect to a volatile publisher. When publishers disagree, pick the looser
    policy so every endpoint matches. Transient-local is kept when every
    publisher offers it, which is what delivers a latched map immediately.
    """
    if not publishers:
        if message_type in SENSOR_TYPES:
            return {"reliability": "best_effort", "durability": "volatile",
                    "depth": 5, "sensor_profile": True}
        return {"reliability": "reliable", "durability": "volatile",
                "depth": 10, "sensor_profile": False}

    reliability = "best_effort" if any(p.get("reliability") == "best_effort" for p in publishers) else "reliable"
    durability = "volatile" if any(p.get("durability") != "transient_local" for p in publishers) else "transient_local"
    depth = 1
    for publisher in publishers:
        try:
            depth = max(depth, int(publisher.get("depth") or 1))
        except (TypeError, ValueError):
            continue
    depth = min(10, depth)
    sensor = (message_type in SENSOR_TYPES and reliability == "best_effort"
              and durability == "volatile")
    if sensor:
        depth = 5
    return {"reliability": reliability, "durability": durability,
            "depth": depth, "sensor_profile": sensor}


def _blob(blobs, raw, encoding, count):
    blobs.append(raw)
    return {"$blob": len(blobs) - 1, "encoding": encoding, "count": count, "bytes": len(raw)}


def _pack_numbers(values):
    """Pack a homogeneous numeric list. Returns None when the list should stay JSON."""
    floats = False
    min_v = 0
    max_v = 0
    for value in values:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None
        if isinstance(value, float) and not value.is_integer():
            floats = True
        if not floats:
            number = int(value)
            if number < min_v:
                min_v = number
            elif number > max_v:
                max_v = number
    if floats or any(isinstance(v, float) and not math.isfinite(v) for v in values):
        return array.array("d", (float(v) for v in values)).tobytes(), "f64"
    if -128 <= min_v and max_v <= 127:
        return array.array("b", (int(v) for v in values)).tobytes(), "i8"
    if 0 <= min_v and max_v <= 255:
        return array.array("B", (int(v) for v in values)).tobytes(), "u8"
    if -32768 <= min_v and max_v <= 32767:
        return array.array("h", (int(v) for v in values)).tobytes(), "i16"
    if -2147483648 <= min_v and max_v <= 2147483647:
        return array.array("i", (int(v) for v in values)).tobytes(), "i32"
    return array.array("q", (int(v) for v in values)).tobytes(), "i64"


def _array_encoding(values):
    code = values.typecode
    if code == "f":
        return "f32"
    if code == "d":
        return "f64"
    signed = code in "bhilq"
    return ("i" if signed else "u") + str(values.itemsize * 8)


def to_jsonable(value, blobs, threshold):
    if hasattr(value, "get_fields_and_field_types"):
        return {name: to_jsonable(getattr(value, name), blobs, threshold)
                for name in value.get_fields_and_field_types()}
    if isinstance(value, (bytes, bytearray)):
        if len(value) >= threshold:
            return _blob(blobs, bytes(value), "u8", len(value))
        return list(value)
    if isinstance(value, array.array):
        if len(value) >= threshold:
            raw = values_to_bytes(value)
            return _blob(blobs, raw, _array_encoding(value), len(value))
        return list(value)
    if isinstance(value, dict):
        return {str(key): to_jsonable(item, blobs, threshold) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        if len(value) >= threshold:
            packed = _pack_numbers(value)
            if packed is not None:
                raw, encoding = packed
                return _blob(blobs, raw, encoding, len(value))
        return [to_jsonable(item, blobs, threshold) for item in value]
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, str) and len(value) > MAX_STRING_CHARS:
        return value[:MAX_STRING_CHARS] + "… <truncated " + str(len(value)) + " chars>"
    return value


def values_to_bytes(values):
    # array.array.tobytes follows native endianness. x86 and arm64 are little-endian,
    # which is the endianness the preview summary assumes. The bytes are not decoded
    # in the webview; they exist so the process does not expand the array into JSON.
    return values.tobytes()


def encode_message(topic, message, threshold=BLOB_THRESHOLD):
    """Return (metadata, payload). Large primitive arrays become payload blobs."""
    blobs = []
    data = to_jsonable(message, blobs, threshold)
    payload = b"".join(blobs)
    metadata = {"op": "message", "topic": topic, "data": data}
    encoded = json.dumps(metadata, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8")
    if len(encoded) > MAX_METADATA_BYTES or len(payload) > MAX_PAYLOAD_BYTES:
        metadata = {"op": "message", "topic": topic, "data": {
            "_truncated": True,
            "note": "Message exceeds the preview size limit",
        }}
        payload = b""
    return metadata, payload


def encode_frame(metadata, payload=b""):
    if not isinstance(metadata, dict):
        raise ValueError("Frame metadata must be an object")
    body = json.dumps(metadata, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode("utf-8")
    if len(body) > MAX_METADATA_BYTES or len(payload) > MAX_PAYLOAD_BYTES:
        raise ValueError("Frame exceeds the transport limit")
    return FRAME_HEADER.pack(FRAME_MAGIC, len(body), len(payload)) + body + payload


def write_frame(output, metadata, payload=b""):
    frame = encode_frame(metadata, payload)
    view = memoryview(frame)
    while view:
        written = output.write(view)
        if not isinstance(written, int) or written <= 0 or written > len(view):
            raise BrokenPipeError("Incomplete topic frame write")
        view = view[written:]
    output.flush()

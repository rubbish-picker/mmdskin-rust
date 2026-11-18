"""Create the model-owned idle pose from its original finger/upper-body animation."""
import math
import struct
from pathlib import Path

root = Path(__file__).resolve().parents[1]
source = root / "common/src/main/resources/assets/mmdskin/default_anim/idle.vmd"
target = root / "rendering-profiles/vodyanitsa-idle.vmd"
data = source.read_bytes()
count = struct.unpack_from("<I", data, 50)[0]
frames = {}
for index in range(count):
    offset = 54 + index * 111
    name = data[offset:offset + 15].split(b"\0")[0].decode("shift_jis")
    frame, *values = struct.unpack_from("<I7f", data, offset + 15)
    if frame == 0:
        frames[name] = (values[:3], values[3:])

def turn_z(quaternion, degrees):
    x, y, z, w = quaternion
    angle = math.radians(degrees) / 2
    s, c = math.sin(angle), math.cos(angle)
    return (c * x - s * y, c * y + s * x, c * z + s * w, c * w - s * z)

def turn_x(quaternion, degrees):
    x, y, z, w = quaternion
    s, c = math.sin(math.radians(degrees) / 2), math.cos(math.radians(degrees) / 2)
    return (c * x + s * w, c * y - s * z, c * z + s * y, c * w - s * x)

frames["上半身"] = ([0, 0, 0], turn_z([0, 0, 0, 1], 2))
pitch = math.radians(-3) / 2
yaw = 0
frames["頭"] = ([0, 0, 0], [math.sin(pitch) * math.cos(yaw),
    math.sin(yaw) * math.cos(pitch), -math.sin(pitch) * math.sin(yaw),
    math.cos(pitch) * math.cos(yaw)])
frames["頭"] = (frames["頭"][0], turn_z(frames["頭"][1], -2))
for side, direction in [("左", 1), ("右", -1)]:
    # Match the open stance and relaxed arms in the supplied character reference.
    foot_yaw = math.radians(-direction * 6) / 2
    frames[side + "足ＩＫ"] = ([direction * 1.15, .25 if side == "右" else 0, 0],
                              [0, math.sin(foot_yaw), 0, math.cos(foot_yaw)])
    position, quaternion = frames[side + "腕"]
    frames[side + "腕"] = (position, turn_z(quaternion, direction * (2 if side == "左" else 10)))
    frames[side + "手首"] = ([0, 0, 0], turn_x(turn_z([0, 0, 0, 1], direction * 4), direction * 15))
    for name in list(frames):
        if name.startswith(side) and any(finger in name for finger in ["人指", "中指", "薬指", "小指"]):
            position, quaternion = frames[name]
            # Retain the model's authored palm orientation while opening curled fingers.
            x, y, z, w = quaternion
            q = (x * .65, y * .65, z * .65, 1 - (1 - w) * .65)
            length = math.sqrt(sum(v * v for v in q))
            frames[name] = (position, [v / length for v in q])

interpolation = bytes([20] * 4 + [20] * 4 + [107] * 4 + [107] * 4) * 4
output = bytearray(b"Vocaloid Motion Data 0002".ljust(30, b"\0"))
output.extend("沃雅妮莎".encode("shift_jis", errors="replace").ljust(20, b"\0"))
output.extend(struct.pack("<I", len(frames) * 2))
for name, (position, rotation) in frames.items():
    for frame in [0, 120]:
        output.extend(name.encode("shift_jis").ljust(15, b"\0"))
        output.extend(struct.pack("<I7f", frame, *position, *rotation))
        output.extend(interpolation)
morphs = {"にやり": .9, "口角上げ": .8, "なごみ": .04}
output.extend(struct.pack("<I", len(morphs) * 2))
for name, weight in morphs.items():
    for frame in [0, 120]:
        output.extend(name.encode("shift_jis").ljust(15, b"\0"))
        output.extend(struct.pack("<If", frame, weight))
output.extend(struct.pack("<4I", 0, 0, 0, 0))
target.write_bytes(output)
print(target)

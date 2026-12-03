"""Validate headset / grip targets and drive the USD avatar.

Protocol (unchanged): a JSON object with ``head``, ``left`` and ``right``
targets, each ``{"position": [x, y, z], "orientation_xyzw": [x, y, z, w]}``
in metres, avatar-root frame (faces -Y, +Z up).

Beyond the original head + two-bone arm IK this solver now also:
* clamps the headset to a comfortable neck workspace,
* leans the spine toward the headset for a livelier full-body read,
* returns every joint position so visualisation layers can draw the skeleton.
"""
import math

from pxr import Gf, UsdGeom

from scene_config import (
    FOREARM, HEAD_MAX_OFFSET, HEAD_MAX_Z, HEAD_MIN_Z, HEAD_REST, HIP_L, HIP_R,
    KNEE_L, KNEE_R, FOOT_L, FOOT_R, NECK, PELVIS, REST_POSE, SHOULDER_X,
    SHOULDER_Z, SPINE_MAX_TILT_DEG, SPINE_PIVOT, TORSO_TOP, UPPER_ARM,
)

AVATAR = "/World/Avatar"


def vector(values, length):
    if not isinstance(values, list) or len(values) != length or not all(
        type(value) in (int, float) and abs(value) <= 1000 for value in values
    ):
        raise ValueError(f"Expected {length} finite numeric values of magnitude at most 1000")
    return values


def decode_pose(packet):
    if not isinstance(packet, dict):
        raise ValueError("Expected a JSON object")
    result = {}
    for name in REST_POSE:
        target = packet.get(name)
        if not isinstance(target, dict):
            raise ValueError(f"Missing target {name}")
        position = Gf.Vec3d(*vector(target.get("position"), 3))
        x, y, z, w = vector(target.get("orientation_xyzw"), 4)
        magnitude = math.hypot(x, y, z, w)
        if magnitude < 1e-8:
            raise ValueError(f"Invalid quaternion for {name}")
        result[name] = (position, Gf.Quatd(w, Gf.Vec3d(x, y, z)).GetNormalized())
    return result


def smooth_pose(previous, packet, alpha):
    """Exponential smoothing of raw targets to suppress tracker jitter."""
    if previous is None or not 0.0 < alpha <= 1.0:
        return packet
    out = {}
    for name in REST_POSE:
        prev, new = previous.get(name), packet.get(name)
        if not isinstance(prev, dict) or not isinstance(new, dict):
            out[name] = new
            continue
        merged = {}
        for key in ("position", "orientation_xyzw"):
            a, b = prev.get(key), new.get(key)
            if isinstance(a, list) and isinstance(b, list) and len(a) == len(b):
                merged[key] = [alpha * n + (1 - alpha) * p for p, n in zip(a, b)]
            else:
                merged[key] = b
        out[name] = merged
    return out


def _clamp_head(position):
    rest = Gf.Vec3d(*HEAD_REST)
    offset = position - rest
    length = offset.GetLength()
    if length > HEAD_MAX_OFFSET:
        position = rest + offset * (HEAD_MAX_OFFSET / length)
    z = min(max(position[2], HEAD_MIN_Z), HEAD_MAX_Z)
    return Gf.Vec3d(position[0], position[1], z)


def _spine_rotation(head_pos):
    pivot = Gf.Vec3d(*SPINE_PIVOT)
    to_head = head_pos - pivot
    horiz = Gf.Vec3d(to_head[0], to_head[1], 0.0)
    horiz_len = horiz.GetLength()
    if horiz_len < 1e-6:
        return Gf.Quatd(1), pivot
    tilt = min(math.radians(SPINE_MAX_TILT_DEG),
               math.atan2(horiz_len, max(to_head[2], 0.2)) * 0.6)
    direction = horiz.GetNormalized() * math.sin(tilt) + Gf.Vec3d(0, 0, math.cos(tilt))
    return Gf.Rotation(Gf.Vec3d(0, 0, 1), direction).GetQuat(), pivot


def apply_pose(stage, packet):
    decoded = decode_pose(packet)

    def set_transform(name, position, orientation=None, length=None):
        transform = UsdGeom.Xformable(stage.GetPrimAtPath(f"{AVATAR}/{name}"))
        ops = {op.GetOpName(): op for op in transform.GetOrderedXformOps()}
        ops["xformOp:translate"].Set(position)
        if orientation is not None and "xformOp:orient" in ops:
            ops["xformOp:orient"].Set(orientation)
        if length is not None:
            ops["xformOp:scale"].Set(Gf.Vec3f(1, 1, length))

    head_pos = _clamp_head(decoded["head"][0])
    head_orient = decoded["head"][1]
    set_transform("Head", head_pos, head_orient)

    spine_rot, pivot = _spine_rotation(head_pos)
    set_transform("Spine", pivot, spine_rot)
    rot = Gf.Rotation(spine_rot)
    neck = pivot + rot.TransformDir(Gf.Vec3d(*NECK) - pivot)
    torso_top = pivot + rot.TransformDir(Gf.Vec3d(*TORSO_TOP) - pivot)

    joints = {
        "head": head_pos, "neck": neck, "torso_top": torso_top,
        "pelvis": Gf.Vec3d(*PELVIS),
        "hip_l": Gf.Vec3d(*HIP_L), "hip_r": Gf.Vec3d(*HIP_R),
        "knee_l": Gf.Vec3d(*KNEE_L), "knee_r": Gf.Vec3d(*KNEE_R),
        "foot_l": Gf.Vec3d(*FOOT_L), "foot_r": Gf.Vec3d(*FOOT_R),
    }
    orients = {"head": head_orient}

    for key, sign in [("left", 1), ("right", -1)]:
        label = key.title()
        side = "l" if sign > 0 else "r"
        shoulder = Gf.Vec3d(sign * SHOULDER_X, 0, SHOULDER_Z)
        hand_target, orientation = decoded[key]
        offset = hand_target - shoulder
        direction = offset.GetNormalized() if offset.GetLength() > 1e-8 else Gf.Vec3d(0, 0, -1)
        upper, lower = UPPER_ARM, FOREARM
        distance = min(max(offset.GetLength(), abs(upper - lower) + .001), upper + lower - .001)
        along = (upper**2 - lower**2 + distance**2) / (2 * distance)
        pole = Gf.Vec3d(sign, .5, 0)
        perpendicular = Gf.Cross(direction, Gf.Cross(pole, direction))
        if perpendicular.GetLength() < 1e-8:
            perpendicular = Gf.Cross(direction, Gf.Vec3d(0, 0, 1))
        elbow = shoulder + direction * along + perpendicular.GetNormalized() * math.sqrt(max(upper**2 - along**2, 0))
        hand = shoulder + direction * distance
        set_transform(f"{label}Hand", hand, orientation)
        set_transform(f"{label}Elbow", elbow)
        for name, start, end in [("UpperArm", shoulder, elbow), ("Forearm", elbow, hand)]:
            axis = end - start
            rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), axis.GetNormalized()).GetQuat()
            set_transform(f"{label}{name}", (start + end) * .5, rotation, axis.GetLength())
        joints[f"shoulder_{side}"] = shoulder
        joints[f"elbow_{side}"] = elbow
        joints[f"hand_{side}"] = hand
        orients[key] = orientation

    return {"joints": joints, "orients": orients}
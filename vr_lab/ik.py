"""Pure-Python forward / inverse kinematics mirror of ``pose.py``.

No USD dependency, so the lightweight local preview can solve the same avatar
without usd-core. Returns plain tuples keyed like ``scene_config.SKELETON_EDGES``.
"""
import math

from scene_config import (
    FOREARM, HEAD_MAX_OFFSET, HEAD_MAX_Z, HEAD_MIN_Z, HEAD_REST, HIP_L, HIP_R,
    KNEE_L, KNEE_R, FOOT_L, FOOT_R, NECK, PELVIS, SHOULDER_X, SHOULDER_Z,
    SPINE_MAX_TILT_DEG, SPINE_PIVOT, TORSO_TOP, UPPER_ARM,
)


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def _scale(a, s):
    return tuple(x * s for x in a)


def _length(a):
    return math.sqrt(sum(x * x for x in a))


def _norm(a):
    L = _length(a)
    return _scale(a, 1.0 / L) if L > 1e-9 else (0.0, 0.0, -1.0)


def _cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def _rotate_z(vec, quat):
    x, y, z, w = quat
    # rotate vector by quaternion (xyzw)
    qv = (x, y, z)
    t = _scale(_cross(qv, vec), 2.0)
    return _add(_add(vec, _scale(t, w)), _cross(qv, t))


def solve(packet):
    head = tuple(packet["head"]["position"])
    rest = HEAD_REST
    off = _sub(head, rest)
    L = _length(off)
    if L > HEAD_MAX_OFFSET:
        head = _add(rest, _scale(off, HEAD_MAX_OFFSET / L))
    head = (head[0], head[1], min(max(head[2], HEAD_MIN_Z), HEAD_MAX_Z))

    pivot = SPINE_PIVOT
    to_head = _sub(head, pivot)
    horiz = (to_head[0], to_head[1], 0.0)
    hl = _length(horiz)
    if hl > 1e-6:
        tilt = min(math.radians(SPINE_MAX_TILT_DEG),
                   math.atan2(hl, max(to_head[2], 0.2)) * 0.6)
        d = _add(_scale(_norm(horiz), math.sin(tilt)), (0, 0, math.cos(tilt)))
        axis = _cross((0, 0, 1), d)
        ang = math.acos(max(-1, min(1, d[2])))
        quat = _axis_angle(axis, ang)
    else:
        quat = (0, 0, 0, 1)
    neck = _add(pivot, _rotate_z(_sub(NECK, pivot), quat))
    torso_top = _add(pivot, _rotate_z(_sub(TORSO_TOP, pivot), quat))

    joints = {
        "head": head, "neck": neck, "torso_top": torso_top, "pelvis": PELVIS,
        "hip_l": HIP_L, "hip_r": HIP_R, "knee_l": KNEE_L, "knee_r": KNEE_R,
        "foot_l": FOOT_L, "foot_r": FOOT_R,
    }
    for key, sign in [("left", 1), ("right", -1)]:
        side = "l" if sign > 0 else "r"
        shoulder = (sign * SHOULDER_X, 0.0, SHOULDER_Z)
        target = tuple(packet[key]["position"])
        offset = _sub(target, shoulder)
        direction = _norm(offset)
        upper, lower = UPPER_ARM, FOREARM
        dist = min(max(_length(offset), abs(upper-lower)+.001), upper+lower-.001)
        along = (upper**2 - lower**2 + dist**2) / (2*dist)
        pole = (sign, .5, 0)
        perp = _cross(direction, _cross(pole, direction))
        if _length(perp) < 1e-8:
            perp = _cross(direction, (0, 0, 1))
        elbow = _add(_add(shoulder, _scale(direction, along)),
                     _scale(_norm(perp), math.sqrt(max(upper**2 - along**2, 0))))
        hand = _add(shoulder, _scale(direction, dist))
        joints[f"shoulder_{side}"] = shoulder
        joints[f"elbow_{side}"] = elbow
        joints[f"hand_{side}"] = hand
    return joints


def _axis_angle(axis, angle):
    L = _length(axis)
    if L < 1e-9:
        return (0, 0, 0, 1)
    x, y, z = _scale(axis, 1.0 / L)
    s = math.sin(angle / 2)
    return (x*s, y*s, z*s, math.cos(angle / 2))
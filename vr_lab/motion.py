"""Deterministic demo motion for testing the pose pipeline without a headset."""
import math

from scene_config import REST_POSE


def yaw_pitch_quat(yaw, pitch=0.0):
    """XYZW quaternion: yaw about +Z then pitch about +X."""
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return [sy * cp, cy * sp, -sy * sp, cy * cp]


def demo_pose(t):
    """A looping 'look around + wave' motion, t in seconds."""
    head = {
        "position": [0.05 * math.sin(t * 0.4), 0.02 * math.sin(t * 0.7),
                     1.66 + 0.03 * math.sin(t * 0.9)],
        "orientation_xyzw": yaw_pitch_quat(0.5 * math.sin(t * 0.5),
                                           0.12 * math.sin(t * 0.33)),
    }
    left = {
        "position": [0.35 + 0.12 * math.sin(t * 1.2),
                     -0.30 + 0.10 * math.cos(t * 1.2),
                     1.10 + 0.15 * math.sin(t * 0.8)],
        "orientation_xyzw": yaw_pitch_quat(0.3 * math.sin(t * 1.2)),
    }
    right = {
        "position": [-0.34 - 0.06 * math.sin(t * 0.6),
                     -0.30 + 0.05 * math.sin(t * 1.5),
                     1.00 + 0.40 * (0.5 + 0.5 * math.sin(t * 1.5))],
        "orientation_xyzw": [0, 0, 0, 1],
    }
    return {"head": head, "left": left, "right": right}


def rest_pose():
    return {k: {"position": list(v["position"]),
                "orientation_xyzw": list(v["orientation_xyzw"])}
            for k, v in REST_POSE.items()}
"""Shared scene / avatar constants (pure Python, no USD dependency).

Imported by the USD builder, the pose solver, the Isaac runtime and the
lightweight local preview so every consumer agrees on the same skeleton.
Coordinate frame: avatar root at origin, faces -Y, +Z up, -X is avatar right.
"""

# Arm two-bone IK.
SHOULDER_X = 0.218
SHOULDER_Z = 1.36
UPPER_ARM = 0.25
FOREARM = 0.24
REACH = UPPER_ARM + FOREARM

# Spine / head.
SPINE_PIVOT = (0.0, 0.0, 1.02)
HEAD_REST = (0.0, 0.0, 1.66)
HEAD_MAX_OFFSET = 0.45      # metres the headset may stray from rest
HEAD_MIN_Z, HEAD_MAX_Z = 1.15, 2.15
SPINE_MAX_TILT_DEG = 22.0

# Rest targets for the UDP protocol (head / left / right).
REST_POSE = {
    "head": {"position": list(HEAD_REST), "orientation_xyzw": [0, 0, 0, 1]},
    "left": {"position": [0.343, -0.105, 0.949], "orientation_xyzw": [0, 0, 0, 1]},
    "right": {"position": [-0.343, -0.105, 0.949], "orientation_xyzw": [0, 0, 0, 1]},
}

# Static lower-body joints used by the skeleton overlay.
HIP_L = (0.121, 0.0, 0.95)
HIP_R = (-0.121, 0.0, 0.95)
KNEE_L = (0.131, -0.012, 0.55)
KNEE_R = (-0.131, -0.012, 0.55)
FOOT_L = (0.136, -0.063, 0.11)
FOOT_R = (-0.136, -0.063, 0.11)
NECK = (0.0, 0.0, 1.49)
PELVIS = (0.0, 0.0, 0.95)
TORSO_TOP = (0.0, 0.0, 1.40)

# Skeleton edges (joint-name pairs) for the debug overlay and local preview.
SKELETON_EDGES = [
    ("head", "neck"), ("neck", "torso_top"), ("torso_top", "pelvis"),
    ("torso_top", "shoulder_l"), ("shoulder_l", "elbow_l"), ("elbow_l", "hand_l"),
    ("torso_top", "shoulder_r"), ("shoulder_r", "elbow_r"), ("elbow_r", "hand_r"),
    ("pelvis", "hip_l"), ("hip_l", "knee_l"), ("knee_l", "foot_l"),
    ("pelvis", "hip_r"), ("hip_r", "knee_r"), ("knee_r", "foot_r"),
]

# Lab bounding geometry for the local wireframe preview (metres).
LAB = {
    "floor_half": (3.4, 2.9),
    "back_wall_y": 2.55,
    "side_wall_x": -3.32,
    "wall_height": 2.54,
    "bench_x": 1.9,
    "bench_y": 1.63,
}

TRAIL_LEN = 120
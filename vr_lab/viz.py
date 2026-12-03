"""Debug / telemetry visualisation layers written as USD BasisCurves.

These overlays live under ``/World/Avatar/DebugViz`` and are marked as
``guide`` purpose so they never pollute final renders. They are hidden by
default in the shipped stage; ``run_isaac.py --debug`` (or the local preview)
turns them on. Everything here is pure pxr so it runs inside Isaac Sim and in
the lightweight offline preview alike.
"""
from pxr import Gf, UsdGeom

DEBUG_ROOT = "/World/Avatar/DebugViz"


def _curve(stage, name, points, counts, color, width):
    path = f"{DEBUG_ROOT}/{name}"
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return
    curves = UsdGeom.BasisCurves(prim)
    curves.CreateTypeAttr(UsdGeom.Tokens.linear)
    curves.CreateWrapAttr(UsdGeom.Tokens.nonperiodic)
    curves.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
    curves.CreateCurveVertexCountsAttr(counts)
    curves.CreateWidthsAttr([width])
    curves.SetWidthsInterpolation(UsdGeom.Tokens.constant)
    curves.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.guide)


def set_debug_visible(stage, visible):
    prim = stage.GetPrimAtPath(DEBUG_ROOT)
    if prim:
        UsdGeom.Imageable(prim).CreateVisibilityAttr(
            UsdGeom.Tokens.inherited if visible else UsdGeom.Tokens.invisible)


def _segments(pairs):
    points, counts = [], []
    for a, b in pairs:
        points.extend([a, b])
        counts.append(2)
    return points, counts


def update_debug_viz(stage, solved, trails=None):
    """Refresh skeleton, gaze ray, controller axes and motion trails.

    ``solved`` is the dict returned by ``pose.apply_pose``. ``trails`` maps
    ``head`` / ``left`` / ``right`` to iterables of recent positions.
    """
    joints = solved["joints"]
    orients = solved["orients"]

    from scene_config import SKELETON_EDGES
    pairs = [(joints[a], joints[b]) for a, b in SKELETON_EDGES if a in joints and b in joints]
    points, counts = _segments(pairs)
    _curve(stage, "Skeleton", points, counts, (0.1, 0.9, 0.95), 0.012)

    head = joints["head"]
    forward = Gf.Rotation(orients["head"]).TransformDir(Gf.Vec3d(0, -1, 0))
    _curve(stage, "GazeRay", [head, head + forward * 1.6], [2], (0.95, 0.6, 0.1), 0.006)

    for key, name, color in [("left", "LeftAxes", (0.95, 0.3, 0.3)),
                             ("right", "RightAxes", (0.4, 0.95, 0.4))]:
        hand = joints[f"hand_{'l' if key == 'left' else 'r'}"]
        rot = Gf.Rotation(orients[key])
        axes = [rot.TransformDir(v) * 0.12 for v in
                (Gf.Vec3d(1, 0, 0), Gf.Vec3d(0, 1, 0), Gf.Vec3d(0, 0, 1))]
        pts, cnt = _segments([(hand, hand + a) for a in axes])
        _curve(stage, name, pts, cnt, color, 0.006)

    trails = trails or {}
    for key, name, color in [("head", "HeadTrail", (0.95, 0.6, 0.1)),
                             ("left", "LeftTrail", (0.1, 0.9, 0.95)),
                             ("right", "RightTrail", (0.8, 0.85, 0.9))]:
        pts = list(trails.get(key, []))
        if len(pts) >= 2:
            _curve(stage, name, pts, [len(pts)], color, 0.008)
        else:
            _curve(stage, name, [], [], color, 0.008)


def reach_circle_points(center, radius, segments=48):
    """Three orthogonal great circles describing an arm's reach envelope."""
    import math
    cx, cy, cz = center
    points, counts = [], []
    for plane in ("xy", "xz", "yz"):
        ring = []
        for i in range(segments + 1):
            t = math.tau * i / segments
            a, b = radius * math.cos(t), radius * math.sin(t)
            if plane == "xy":
                ring.append((cx + a, cy + b, cz))
            elif plane == "xz":
                ring.append((cx + a, cy, cz + b))
            else:
                ring.append((cx, cy + a, cz + b))
        points.extend(ring)
        counts.append(len(ring))
    return points, counts
"""Procedural solid body meshes (numpy) for a model-like local preview.

Builds low-poly ellipsoids / capsules per body part so the matplotlib preview
can render a shaded 3D body instead of stick lines. No USD dependency.
"""
import numpy as np

SKIN = (0.83, 0.62, 0.52)
HAIR = (0.10, 0.08, 0.06)
SUIT = (0.16, 0.22, 0.30)
NAVY = (0.05, 0.09, 0.15)


def _basis(d):
    d = np.asarray(d, float)
    d = d / (np.linalg.norm(d) + 1e-9)
    helper = np.array([0, 0, 1.0]) if abs(d[2]) < 0.9 else np.array([1.0, 0, 0])
    x = np.cross(helper, d); x /= np.linalg.norm(x) + 1e-9
    y = np.cross(d, x)
    return np.stack([x, y, d], axis=1)


def ellipsoid(center, radii, direction=(0, 0, 1), sides=10, rings=7):
    center = np.asarray(center, float)
    radii = np.asarray(radii, float)
    M = _basis(direction)
    verts = [center + M @ np.array([0, 0, radii[2]])]
    for r in range(1, rings):
        phi = np.pi * r / rings
        for s in range(sides):
            th = 2 * np.pi * s / sides
            local = np.array([np.sin(phi)*np.cos(th)*radii[0],
                              np.sin(phi)*np.sin(th)*radii[1],
                              np.cos(phi)*radii[2]])
            verts.append(center + M @ local)
    verts.append(center + M @ np.array([0, 0, -radii[2]]))
    verts = np.array(verts)
    faces = []
    for s in range(sides):
        f = (s + 1) % sides
        faces.append([0, 1 + s, 1 + f])
        for r in range(rings - 2):
            a = 1 + r * sides
            faces.append([a+s, a+sides+s, a+sides+f, a+f])
        a = 1 + (rings - 2) * sides
        faces.append([len(verts)-1, a+f, a+s])
    return verts, faces


def capsule(a, b, radius, sides=10, rings=7):
    a, b = np.asarray(a, float), np.asarray(b, float)
    axis = b - a
    length = np.linalg.norm(axis)
    center = (a + b) / 2
    return ellipsoid(center, (radius, radius, length/2 + radius*0.4),
                     direction=axis, sides=sides, rings=rings)


def body_parts(j):
    """Return [(verts, faces, color), ...] for the whole body."""
    parts = []
    head = j["head"]
    parts.append((*ellipsoid(head, (.115, .12, .145)), SKIN))
    parts.append((*ellipsoid(np.array(head)+(0, .025, .055), (.122, .128, .115)), HAIR))
    parts.append((*ellipsoid(j["pelvis"], (.19, .11, .14)), NAVY))
    parts.append((*capsule(j["pelvis"], j["torso_top"], .21), SUIT))
    for side in ("l", "r"):
        parts.append((*capsule(j[f"shoulder_{side}"], j[f"elbow_{side}"], .07), SUIT))
        parts.append((*capsule(j[f"elbow_{side}"], j[f"hand_{side}"], .065), SUIT))
        parts.append((*ellipsoid(j[f"hand_{side}"], (.06, .07, .08)), NAVY))
        parts.append((*capsule(j[f"hip_{side}"], j[f"knee_{side}"], .09), SUIT))
        parts.append((*capsule(j[f"knee_{side}"], j[f"foot_{side}"], .08), SUIT))
        parts.append((*ellipsoid(j[f"foot_{side}"], (.09, .17, .08)), NAVY))
    return parts


def shade(verts, faces, color, light=(-0.4, -0.6, 0.7)):
    light = np.asarray(light, float); light /= np.linalg.norm(light)
    cols = []
    for f in faces:
        p = verts[f]
        n = np.cross(p[1]-p[0], p[2]-p[0])
        L = np.linalg.norm(n)
        n = n / L if L > 1e-9 else np.array([0, 0, 1.0])
        d = max(0.15, abs(float(n @ light)))
        cols.append(tuple(min(1, c * (0.35 + 0.75 * d)) for c in color))
    return cols
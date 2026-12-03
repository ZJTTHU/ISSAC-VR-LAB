"""Lightweight local 3D preview of the VR lab + avatar (no Isaac Sim / Blender).

Solves the same skeleton as the USD stage (via ``ik.py``) and renders the lab
wireframe, the avatar, motion trails, gaze ray and reach envelopes with
matplotlib. Useful on any machine for debugging the pose stream.

Examples:
    python vr_lab/preview_pose.py --demo --save preview.gif
    python vr_lab/preview_pose.py --replay session.jsonl --save session.gif
    python vr_lab/preview_pose.py --pose vr_lab/example_pose.json --save pose.png
    python vr_lab/preview_pose.py --live --port 8765
"""
import argparse
import json
import math
import socket
import sys
from collections import deque
from pathlib import Path

import matplotlib
# Saving uses a non-interactive backend; live / on-screen use a GUI backend.
if "--save" in sys.argv and "--live" not in sys.argv:
    matplotlib.use("Agg")
else:
    try:
        matplotlib.use("MacOSX")
    except Exception:
        pass
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection

import ik
import body_mesh
from motion import demo_pose
from scene_config import LAB, REACH, SHOULDER_X, SHOULDER_Z, SKELETON_EDGES, TRAIL_LEN

BG = "#0b1020"
FG = "#cfd8e3"


def draw_lab(ax):
    fx, fy = LAB["floor_half"]
    h = LAB["wall_height"]
    segs = []
    # floor
    segs += [[(-fx, -fy, 0), (fx, -fy, 0)], [(fx, -fy, 0), (fx, fy, 0)],
             [(fx, fy, 0), (-fx, fy, 0)], [(-fx, fy, 0), (-fx, -fy, 0)]]
    # back wall
    y = LAB["back_wall_y"]
    segs += [[(-fx, y, 0), (fx, y, 0)], [(-fx, y, h), (fx, y, h)],
             [(-fx, y, 0), (-fx, y, h)], [(fx, y, 0), (fx, y, h)]]
    # side wall
    x = LAB["side_wall_x"]
    segs += [[(x, -fy, 0), (x, y, 0)], [(x, -fy, h), (x, y, h)],
             [(x, -fy, 0), (x, -fy, h)], [(x, y, 0), (x, y, h)]]
    # benches
    for sx in (-1, 1):
        bx, by = sx * LAB["bench_x"], LAB["bench_y"]
        w, d, bh = .57, .35, 1.0
        for z in (0, bh):
            segs += [[(bx-w, by-d, z), (bx+w, by-d, z)], [(bx+w, by-d, z), (bx+w, by+d, z)],
                     [(bx+w, by+d, z), (bx-w, by+d, z)], [(bx-w, by+d, z), (bx-w, by-d, z)]]
        for cx, cy in [(bx-w, by-d), (bx+w, by-d), (bx+w, by+d), (bx-w, by+d)]:
            segs.append([(cx, cy, 0), (cx, cy, bh)])
    ax.add_collection3d(Line3DCollection(segs, colors="#2a3550", linewidths=0.8))


def reach_segs():
    segs = []
    for sign in (1, -1):
        c = (sign * SHOULDER_X, 0, SHOULDER_Z)
        for plane in ("xy", "xz", "yz"):
            ring = []
            for i in range(49):
                t = math.tau * i / 48
                a, b = REACH * math.cos(t), REACH * math.sin(t)
                p = {"xy": (c[0]+a, c[1]+b, c[2]),
                     "xz": (c[0]+a, c[1], c[2]+b),
                     "yz": (c[0], c[1]+a, c[2]+b)}[plane]
                ring.append(p)
            segs += [[ring[i], ring[i+1]] for i in range(48)]
    return segs


class Preview:
    def __init__(self, ax, trails=True, gaze=True, reach=False, focus=False,
                 turntable=False, solid=False):
        self.ax = ax
        self.trails_on, self.gaze_on = trails, gaze
        self.focus = focus
        self.turntable = turntable
        self.solid = solid
        self._body_cols = None
        self.hist = {k: deque(maxlen=TRAIL_LEN) for k in ("head", "left", "right")}
        draw_lab(ax)
        if reach:
            ax.add_collection3d(Line3DCollection(reach_segs(), colors="#3a4660", linewidths=0.5))
        self.skel = {}
        for a, b in SKELETON_EDGES:
            line, = ax.plot([], [], [], color="#e8ecf2", linewidth=2.2, zorder=5)
            self.skel[(a, b)] = line
        self.head, = ax.plot([], [], [], "o", color="#f2b04a", markersize=9, zorder=6)
        self.hands = {}
        for side, col in (("l", "#37d6de"), ("r", "#9fe870")):
            self.hands[side], = ax.plot([], [], [], "o", color=col, markersize=6, zorder=6)
        self.trail_lines = {}
        for key, col in (("head", "#f2b04a"), ("left", "#37d6de"), ("right", "#9fe870")):
            self.trail_lines[key], = ax.plot([], [], [], color=col, linewidth=1.0, alpha=0.6)
        self.gaze, = ax.plot([], [], [], color="#f2b04a", linewidth=1.0, alpha=0.8)
        if focus:
            ax.set_xlim(-1.1, 1.1); ax.set_ylim(-1.6, 1.0); ax.set_zlim(0, 2.2)
            ax.set_box_aspect((2.2, 2.6, 2.2))
        else:
            ax.set_xlim(-3.5, 3.5); ax.set_ylim(-3, 3); ax.set_zlim(0, 2.8)
            ax.set_box_aspect((7, 6, 2.8))
        ax.view_init(elev=16, azim=-64)
        ax.set_axis_off()
        ax.set_facecolor(BG)

    def set_view(self, frame, total):
        if self.turntable:
            self.ax.view_init(elev=18, azim=-64 + 360.0 * frame / max(total, 1))

    def _draw_solid(self, joints):
        parts = body_mesh.body_parts(joints)
        if self._body_cols is None:
            self._body_cols = []
            for verts, faces, color in parts:
                col = Poly3DCollection([verts[f] for f in faces], zorder=4)
                col.set_facecolor(body_mesh.shade(verts, faces, color))
                col.set_edgecolor("none")
                self.ax.add_collection3d(col)
                self._body_cols.append(col)
        else:
            for col, (verts, faces, color) in zip(self._body_cols, parts):
                col.set_verts([verts[f] for f in faces])
                col.set_facecolor(body_mesh.shade(verts, faces, color))

    def update(self, packet):
        joints = ik.solve(packet)
        if self.solid:
            self._draw_solid(joints)
        else:
            for (a, b), line in self.skel.items():
                pa, pb = joints[a], joints[b]
                line.set_data_3d([pa[0], pb[0]], [pa[1], pb[1]], [pa[2], pb[2]])
            hp = joints["head"]
            self.head.set_data_3d([hp[0]], [hp[1]], [hp[2]])
            for side in ("l", "r"):
                p = joints[f"hand_{side}"]
                self.hands[side].set_data_3d([p[0]], [p[1]], [p[2]])
        hp = joints["head"]
        self.hist["head"].append(hp)
        self.hist["left"].append(joints["hand_l"])
        self.hist["right"].append(joints["hand_r"])
        if self.trails_on:
            for key, line in self.trail_lines.items():
                pts = list(self.hist[key])
                line.set_data_3d([p[0] for p in pts], [p[1] for p in pts], [p[2] for p in pts])
        if self.gaze_on:
            q = packet["head"]["orientation_xyzw"]
            f = ik._rotate_z((0, -1, 0), q)
            end = tuple(hp[i] + f[i] * 1.6 for i in range(3))
            self.gaze.set_data_3d([hp[0], end[0]], [hp[1], end[1]], [hp[2], end[2]])
        return list(self.skel.values()) + [self.head, *self.hands.values(),
                                           *self.trail_lines.values(), self.gaze]


def load_frames(args):
    if args.pose:
        return [json.loads(args.pose.read_text(encoding="utf-8"))], True
    if args.replay:
        return [json.loads(l)["pose"] for l in
                args.replay.read_text(encoding="utf-8").splitlines() if l.strip()], False
    n = int(args.duration * args.fps)
    return [demo_pose(i / args.fps) for i in range(n)], False


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--demo", action="store_true")
    p.add_argument("--replay", type=Path)
    p.add_argument("--pose", type=Path)
    p.add_argument("--live", action="store_true")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--save", type=Path)
    p.add_argument("--duration", type=float, default=8.0)
    p.add_argument("--fps", type=int, default=24)
    p.add_argument("--no-trails", action="store_true")
    p.add_argument("--no-gaze", action="store_true")
    p.add_argument("--reach", action="store_true")
    p.add_argument("--focus", action="store_true", help="tight camera on the avatar")
    p.add_argument("--turntable", action="store_true", help="orbit the camera 360°")
    p.add_argument("--solid", action="store_true", help="shaded solid body instead of stick lines")
    args = p.parse_args()

    fig = plt.figure(figsize=(10, 7), facecolor=BG)
    ax = fig.add_subplot(projection="3d", facecolor=BG)
    preview = Preview(ax, trails=not args.no_trails, gaze=not args.no_gaze,
                      reach=args.reach, focus=args.focus, turntable=args.turntable,
                      solid=args.solid)

    if args.live:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", args.port))
        sock.settimeout(0.05)
        print(f"Live preview listening on 127.0.0.1:{args.port}")
        plt.ion(); plt.show()
        try:
            while True:
                try:
                    data, _ = sock.recvfrom(65535)
                    preview.update(json.loads(data))
                    fig.canvas.draw_idle(); plt.pause(0.001)
                except socket.timeout:
                    plt.pause(0.01)
        except KeyboardInterrupt:
            pass
        return

    frames, single = load_frames(args)
    if single or (args.save and args.save.suffix.lower() == ".png"):
        preview.update(frames[0])
        if args.save:
            args.save.parent.mkdir(parents=True, exist_ok=True)
            fig.savefig(args.save, facecolor=BG, dpi=110, bbox_inches="tight")
            print(f"Saved {args.save}")
        return

    def step(i):
        preview.set_view(i, len(frames))
        return preview.update(frames[i % len(frames)])

    anim = FuncAnimation(fig, step, frames=len(frames),
                         interval=1000 / args.fps, blit=False)
    if args.save:
        args.save.parent.mkdir(parents=True, exist_ok=True)
        if args.save.suffix.lower() == ".gif":
            anim.save(args.save, writer=PillowWriter(fps=args.fps))
        else:
            anim.save(args.save, fps=args.fps)
        print(f"Saved {args.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
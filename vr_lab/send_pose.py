"""Stream demo (or recorded) poses over UDP to drive the Isaac Sim avatar.

Examples:
    python vr_lab/send_pose.py --duration 20 --rate 60 --record session.jsonl
    python vr_lab/send_pose.py --replay session.jsonl --rate 60
    python vr_lab/send_pose.py --pose vr_lab/example_pose.json
"""
import argparse
import json
import socket
import time
from pathlib import Path

from motion import demo_pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--rate", type=float, default=60.0, help="packets per second")
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--record", type=Path, help="also write a .jsonl session log")
    parser.add_argument("--replay", type=Path, help="replay a .jsonl session log")
    parser.add_argument("--pose", type=Path, help="send a single JSON pose and exit")
    args = parser.parse_args()

    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    log = args.record.open("w", encoding="utf-8") if args.record else None

    def send(packet, stamp):
        data = json.dumps(packet).encode("utf-8")
        sender.sendto(data, (args.host, args.port))
        if log:
            log.write(json.dumps({"t": stamp, "pose": packet}) + "\n")
            log.flush()

    try:
        if args.pose:
            send(json.loads(args.pose.read_text(encoding="utf-8")), 0.0)
            print(f"Sent {args.pose} to {args.host}:{args.port}")
            return
        if args.replay:
            frames = [json.loads(line) for line in
                      args.replay.read_text(encoding="utf-8").splitlines() if line.strip()]
            period = 1.0 / args.rate
            start = time.monotonic()
            for i, frame in enumerate(frames):
                send(frame["pose"], frame.get("t", i * period))
                target = start + (i + 1) * period
                time.sleep(max(0.0, target - time.monotonic()))
            print(f"Replayed {len(frames)} frames")
            return
        period = 1.0 / args.rate
        count = int(args.duration * args.rate)
        start = time.monotonic()
        for i in range(count):
            t = i * period
            send(demo_pose(t), t)
            target = start + (i + 1) * period
            time.sleep(max(0.0, target - time.monotonic()))
        print(f"Sent {count} demo frames to {args.host}:{args.port}")
    finally:
        sender.close()
        if log:
            log.close()


if __name__ == "__main__":
    main()
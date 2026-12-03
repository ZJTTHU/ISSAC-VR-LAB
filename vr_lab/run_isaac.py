"""Open the lab in Isaac Sim 5.x, drive the avatar from local VR pose packets,
and optionally show telemetry overlays, a status HUD, and record the session.

    /path/to/isaac-sim/python.sh vr_lab/run_isaac.py --debug --record session.jsonl

Flags:
    --headless      run without a window (use with --frames / --screenshot)
    --frames N      exit after N updates (0 = run until closed)
    --port P        UDP listen port (default 8765)
    --debug         show skeleton / trails / gaze / controller-axis overlays
    --smooth A      exponential smoothing of targets, 0<A<=1 (1 = no smoothing)
    --record FILE   append received poses to a .jsonl session log
    --screenshot F  save a viewport PNG after the run (headless friendly)
"""
import argparse
from collections import deque
import json
from pathlib import Path
import socket
import sys
import time

from isaacsim import SimulationApp

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--frames", type=int, default=0)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--debug", action="store_true")
    parser.add_argument("--smooth", type=float, default=1.0)
    parser.add_argument("--record", type=Path)
    parser.add_argument("--screenshot", type=Path)
    args = parser.parse_args()

    app = SimulationApp({"headless": args.headless})
    try:
        import omni.timeline
        import omni.usd
        from pxr import Gf

        from pose import apply_pose, REST_POSE, smooth_pose
        from scene_config import TRAIL_LEN
        from viz import set_debug_visible, update_debug_viz

        context = omni.usd.get_context()
        scene = Path(__file__).with_name("lab.usda").resolve()
        if not context.open_stage(str(scene)):
            raise RuntimeError(f"Could not open {scene}")
        while context.is_stage_loading():
            app.update()
        stage = context.get_stage()
        if stage is None:
            raise RuntimeError("Isaac Sim did not open the USD stage")
        # Live transforms go to the session layer so the rest pose stays on disk.
        stage.SetEditTarget(stage.GetSessionLayer())
        solved = apply_pose(stage, REST_POSE)
        set_debug_visible(stage, args.debug)

        trails = {k: deque(maxlen=TRAIL_LEN) for k in ("head", "left", "right")}
        log = args.record.open("a", encoding="utf-8") if args.record else None

        # Optional status HUD (windowed mode only).
        hud = None
        if not args.headless:
            try:
                import omni.ui as ui
                hud = ui.Window("VR Lab Telemetry", width=280, height=150)
                with hud.frame:
                    with ui.VStack():
                        hud_fps = ui.Label("FPS: --")
                        hud_pkt = ui.Label("Packets: 0")
                        hud_head = ui.Label("Head: --")
                        hud_hint = ui.Label("overlays: " + ("on" if args.debug else "off"))
            except Exception as error:  # HUD is best-effort
                print(f"HUD unavailable: {error}", file=sys.stderr)
                hud = None

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", args.port))
            receiver.setblocking(False)
            omni.timeline.get_timeline_interface().play()
            print(f"Lab ready. Listening on 127.0.0.1:{args.port}", flush=True)
            frames = packets = 0
            previous = None
            last_hud = time.monotonic()
            fps_clock = time.monotonic()
            while app.is_running() and (args.frames == 0 or frames < args.frames):
                for _ in range(32):
                    try:
                        data = receiver.recv(65535)
                    except BlockingIOError:
                        break
                    try:
                        packet = json.loads(data)
                        packet = smooth_pose(previous, packet, args.smooth)
                        previous = packet
                        solved = apply_pose(stage, packet)
                        packets += 1
                        if log:
                            log.write(json.dumps({"t": time.monotonic(), "pose": packet}) + "\n")
                        j = solved["joints"]
                        trails["head"].append(j["head"])
                        trails["left"].append(j["hand_l"])
                        trails["right"].append(j["hand_r"])
                    except (UnicodeError, ValueError) as error:
                        print(f"Invalid pose: {error}", file=sys.stderr)
                if args.debug:
                    update_debug_viz(stage, solved, trails)
                app.update()
                frames += 1
                now = time.monotonic()
                if hud and now - last_hud > 0.25:
                    fps = frames / max(now - fps_clock, 1e-6)
                    hud_fps.text = f"FPS: {fps:.0f}"
                    hud_pkt.text = f"Packets: {packets}"
                    h = solved["joints"]["head"]
                    hud_head.text = f"Head: {h[0]:.2f}, {h[1]:.2f}, {h[2]:.2f}"
                    last_hud = now

        if args.screenshot:
            try:
                from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
                args.screenshot.parent.mkdir(parents=True, exist_ok=True)
                capture_viewport_to_file(get_active_viewport(), str(args.screenshot))
                for _ in range(10):
                    app.update()
                print(f"Screenshot: {args.screenshot}", flush=True)
            except Exception as error:
                print(f"Screenshot unavailable: {error}", file=sys.stderr)
        if log:
            log.close()
    finally:
        app.close()
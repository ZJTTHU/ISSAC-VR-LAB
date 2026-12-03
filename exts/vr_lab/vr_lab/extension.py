"""Isaac Sim extension entry point for the VR lab avatar.

Load this extension (Window > Extensions > add the repo ``exts`` folder as a
search path, then enable "VR Lab Avatar") to open ``vr_lab/lab.usda`` and drive
the avatar from local UDP pose packets without launching a separate script.
"""
from collections import deque
import json
from pathlib import Path
import socket
import sys

import carb
import omni.ext
import omni.kit.app
import omni.timeline
import omni.usd

# Make the shared solver / viz modules (repo vr_lab/) importable.
_REPO_VR_LAB = Path(__file__).resolve().parents[3] / "vr_lab"
if str(_REPO_VR_LAB) not in sys.path:
    sys.path.insert(0, str(_REPO_VR_LAB))

from pose import apply_pose, REST_POSE  # noqa: E402
from scene_config import TRAIL_LEN  # noqa: E402
from viz import set_debug_visible, update_debug_viz  # noqa: E402


class VrLabExtension(omni.ext.IExt):
    def on_startup(self, ext_id):
        self._settings = carb.settings.get_settings()
        port = self._settings.get("/exts/vr_lab/pose_port") or 8765
        self._debug = bool(self._settings.get("/exts/vr_lab/debug_overlays"))
        self._trails = {k: deque(maxlen=TRAIL_LEN) for k in ("head", "left", "right")}
        self._solved = None

        context = omni.usd.get_context()
        scene = _REPO_VR_LAB / "lab.usda"
        if context.open_stage(str(scene)):
            stage = context.get_stage()
            stage.SetEditTarget(stage.GetSessionLayer())
            self._solved = apply_pose(stage, REST_POSE)
            set_debug_visible(stage, self._debug)
            omni.timeline.get_timeline_interface().play()
        else:
            carb.log_error(f"[vr_lab] could not open {scene}")

        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind(("127.0.0.1", int(port)))
        self._socket.setblocking(False)
        self._sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._on_update, name="vr_lab_pose_receiver")
        carb.log_info(f"[vr_lab] listening on 127.0.0.1:{port}")

    def _on_update(self, event):
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        for _ in range(32):
            try:
                data, _ = self._socket.recvfrom(65535)
            except BlockingIOError:
                break
            try:
                self._solved = apply_pose(stage, json.loads(data))
                j = self._solved["joints"]
                self._trails["head"].append(j["head"])
                self._trails["left"].append(j["hand_l"])
                self._trails["right"].append(j["hand_r"])
            except (UnicodeError, ValueError) as error:
                carb.log_warn(f"[vr_lab] invalid pose: {error}")
        if self._debug and self._solved:
            update_debug_viz(stage, self._solved, self._trails)

    def on_shutdown(self):
        if getattr(self, "_sub", None):
            self._sub.unsubscribe()
            self._sub = None
        if getattr(self, "_socket", None):
            self._socket.close()
            self._socket = None
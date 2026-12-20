"""Render high-res hover PNG, 360-deg turntable MP4, and 7.5s flight mission MP4."""

from __future__ import annotations

import math
from pathlib import Path
import types
import av
import mujoco
import numpy as np
from PIL import Image

import sim_plugin


REPO_DIR = Path(__file__).resolve().parents[2]
MEDIA_DIR = REPO_DIR / "media"
MEDIA_DIR.mkdir(parents=True, exist_ok=True)


def write_mp4(frames: list[np.ndarray], out_path: Path, fps: int = 30) -> None:
    h, w, _ = frames[0].shape
    container = av.open(str(out_path), mode="w")
    stream = container.add_stream("libx264", rate=fps)
    stream.width = w
    stream.height = h
    stream.pix_fmt = "yuv420p"
    stream.options = {"crf": "20", "preset": "fast"}
    for rgb in frames:
        frame = av.VideoFrame.from_ndarray(rgb, format="rgb24")
        for pkt in stream.encode(frame):
            container.mux(pkt)
    for pkt in stream.encode():
        container.mux(pkt)
    container.close()
    print(f"Saved video: {out_path} ({len(frames)} frames, {out_path.stat().st_size} bytes)")


def main() -> None:
    sp = sim_plugin.SimPlugin()
    spec = sp.build_spec()
    spec.visual.global_.offwidth = 1280
    spec.visual.global_.offheight = 720
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    # 1. 360-deg Turntable MP4 (4s @ 30fps = 120 frames)
    renderer_tt = mujoco.Renderer(model, height=480, width=640)
    cam_tt = mujoco.MjvCamera()
    cam_tt.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam_tt.trackbodyid = model.body("drone_base").id
    cam_tt.distance = 0.24
    cam_tt.elevation = -24
    tt_frames = []
    for i in range(120):
        cam_tt.azimuth = (i * 3.0) % 360.0
        renderer_tt.update_scene(data, camera=cam_tt)
        tt_frames.append(renderer_tt.render().copy())
    write_mp4(tt_frames, MEDIA_DIR / "mujoco_turntable.mp4", fps=30)

    # 2. 7.5s Flight Mission MP4 (30 fps -> render every 16 or 17 physics steps at dt=0.002s -> 15 steps = 33.3ms)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    sp.mode = "mission"
    sp.z_int = sp.x_int = sp.y_int = 0.0
    ev = types.SimpleNamespace(model=model, data=data)

    renderer_fl = mujoco.Renderer(model, height=480, width=640)
    cam_fl = mujoco.MjvCamera()
    cam_fl.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam_fl.trackbodyid = model.body("drone_base").id
    cam_fl.distance = 0.48
    cam_fl.azimuth = 135
    cam_fl.elevation = -22

    fl_frames = []
    hover_saved = False
    for step in range(3750):  # 7.5 s at dt=0.002
        sp.on_pre_step(ev)
        mujoco.mj_step(model, data)
        if step % 16 == 0:  # ~31.25 fps -> 30 fps playback
            renderer_fl.update_scene(data, camera=cam_fl)
            fl_frames.append(renderer_fl.render().copy())
        if not hover_saved and data.time >= 2.0:
            r_hd = mujoco.Renderer(model, height=720, width=1280)
            cam_hd = mujoco.MjvCamera()
            cam_hd.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            cam_hd.trackbodyid = model.body("drone_base").id
            cam_hd.distance = 0.28
            cam_hd.azimuth = 135
            cam_hd.elevation = -20
            r_hd.update_scene(data, camera=cam_hd)
            Image.fromarray(r_hd.render()).save(MEDIA_DIR / "mujoco_hover.png")
            print("Saved mujoco_hover.png")
            hover_saved = True

    write_mp4(fl_frames, MEDIA_DIR / "mujoco_flight.mp4", fps=30)


if __name__ == "__main__":
    main()

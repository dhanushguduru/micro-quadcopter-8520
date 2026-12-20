"""Render MP4 videos and animated GIFs for all MuJoCo drone scenarios."""

from __future__ import annotations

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


def write_mp4_and_gif(frames: list[np.ndarray], stem: str, fps: int = 30) -> None:
    mp4_path = MEDIA_DIR / f"{stem}.mp4"
    h, w, _ = frames[0].shape
    container = av.open(str(mp4_path), mode="w")
    stream = container.add_stream("libx264", rate=fps)
    stream.cctx.width = w
    stream.cctx.height = h
    stream.cctx.pix_fmt = "yuv420p"
    stream.cctx.options = {"crf": "22", "preset": "fast"}
    for rgb in frames:
        frame = av.VideoFrame.from_ndarray(rgb, format="rgb24")
        for pkt in stream.encode(frame):
            container.mux(pkt)
    for pkt in stream.encode():
        container.mux(pkt)
    container.close()

    gif_path = MEDIA_DIR / f"{stem}.gif"
    gif_imgs = [
        Image.fromarray(f).resize((480, 360), Image.Resampling.LANCZOS).convert("P", palette=Image.Palette.ADAPTIVE, colors=128)
        for f in frames[::2]
    ]
    gif_imgs[0].save(gif_path, save_all=True, append_images=gif_imgs[1:], duration=67, loop=0, optimize=True)
    print(f"Saved {stem}: MP4={mp4_path.stat().st_size} B, GIF={gif_path.stat().st_size} B ({len(gif_imgs)} gif frames)")


def render_scenario(mode: str, duration: float, start_pos: list[float], cam_dist: float, cam_az: float, cam_el: float, stem: str) -> None:
    sp = sim_plugin.SimPlugin()
    sp.mode = mode
    model = sp.build_spec(start_pos=start_pos).compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    ev = types.SimpleNamespace(model=model, data=data)
    renderer = mujoco.Renderer(model, height=480, width=640)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = model.body("drone_base").id
    cam.distance = cam_dist
    cam.azimuth = cam_az
    cam.elevation = cam_el

    steps = int(duration / model.opt.timestep)
    frames: list[np.ndarray] = []
    for step in range(steps):
        sp.on_pre_step(ev)
        mujoco.mj_step(model, data)
        if step % 16 == 0:
            renderer.update_scene(data, camera=cam)
            frames.append(renderer.render().copy())

    write_mp4_and_gif(frames, stem, fps=30)


def main() -> None:
    render_scenario("figure8", 9.0, [0.0, 0.0, 0.001], 0.65, 135, -28, "mujoco_figure8")
    render_scenario("square", 10.0, [0.0, 0.0, 0.001], 0.70, 135, -30, "mujoco_square")
    render_scenario("wind_gust", 7.0, [0.0, 0.0, 0.001], 0.48, 120, -20, "mujoco_wind_gust")
    render_scenario("drop_recovery", 4.5, [0.0, 0.0, 1.50], 0.55, 135, -18, "mujoco_drop_recovery")


if __name__ == "__main__":
    main()

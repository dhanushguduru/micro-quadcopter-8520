"""Run and verify all MuJoCo drone flight scenarios and regenerate drone_model.xml."""

from __future__ import annotations

import argparse
from pathlib import Path
import types
import mujoco
import numpy as np

import sim_plugin


SIM_DIR = Path(__file__).resolve().parent
XML_PATH = SIM_DIR / "drone_model.xml"

SCENARIOS = {
    "hover": {"duration": 6.0, "start_pos": [0.0, 0.0, 0.001]},
    "mission": {"duration": 7.5, "start_pos": [0.0, 0.0, 0.001]},
    "figure8": {"duration": 9.0, "start_pos": [0.0, 0.0, 0.001]},
    "square": {"duration": 10.0, "start_pos": [0.0, 0.0, 0.001]},
    "wind_gust": {"duration": 7.0, "start_pos": [0.0, 0.0, 0.001]},
    "drop_recovery": {"duration": 4.5, "start_pos": [0.0, 0.0, 1.50]},
}


def run_scenario(name: str) -> dict[str, float]:
    cfg = SCENARIOS[name]
    sp = sim_plugin.SimPlugin()
    sp.mode = name
    spec = sp.build_spec(start_pos=cfg["start_pos"])
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    dt = model.opt.timestep
    steps = int(cfg["duration"] / dt)
    ev = types.SimpleNamespace(model=model, data=data)

    max_speed = 0.0
    max_drag_mn = 0.0
    min_z = float(data.body("drone_base").xpos[2])
    max_z = min_z

    for _ in range(steps):
        sp.on_pre_step(ev)
        mujoco.mj_step(model, data)
        pos = data.body("drone_base").xpos
        speed = float(np.linalg.norm(data.qvel[0:3]))
        max_speed = max(max_speed, speed)
        max_drag_mn = max(max_drag_mn, sp.last_drag_mn)
        min_z = min(min_z, float(pos[2]))
        max_z = max(max_z, float(pos[2]))

    final_pos = data.body("drone_base").xpos.copy()
    r, p, y = sim_plugin._quat_to_euler(data.body("drone_base").xquat)
    print(
        f"[{name:13s}] dur={cfg['duration']:4.1f}s | final_pos=({final_pos[0]:+.3f}, {final_pos[1]:+.3f}, {final_pos[2]:+.3f})m "
        f"| rpy=({np.degrees(r):+4.1f}, {np.degrees(p):+4.1f}, {np.degrees(y):+4.1f})deg "
        f"| max_v={max_speed:.2f}m/s | peak_drag={max_drag_mn:.2f}mN"
    )
    return {"max_speed": max_speed, "max_drag_mn": max_drag_mn, "min_z": min_z, "max_z": max_z}


def main() -> None:
    parser = argparse.ArgumentParser(description="Run 8520 Micro Quadcopter MuJoCo scenarios")
    parser.add_argument("--scenario", choices=["all", *SCENARIOS.keys()], default="all")
    args = parser.parse_args()

    # Regenerate drone_model.xml with relative meshdir="meshes" for cross-platform CI
    sp = sim_plugin.SimPlugin()
    xml_spec = sp.build_spec()
    model_chk = xml_spec.compile()
    xml_str = xml_spec.to_xml().replace(str(sim_plugin.MESH_DIR), "meshes")
    XML_PATH.write_text(xml_str, encoding="utf-8")
    print(f"Updated {XML_PATH.name} (mass={sum(model_chk.body_mass)*1000:.2f} g)")

    targets = list(SCENARIOS.keys()) if args.scenario == "all" else [args.scenario]
    for name in targets:
        run_scenario(name)


if __name__ == "__main__":
    main()

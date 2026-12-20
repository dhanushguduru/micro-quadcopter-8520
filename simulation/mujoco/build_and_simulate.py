"""MuJoCo flight simulation for the 8520 Micro Quadcopter (DroneFrame_Optimized).

Combines:
- CAD geometry & parameters from Fusion 360 (motorSpacing=65.1 mm, batt 19.6x16x7.5 mm)
  and FreeCAD (DroneFrame_Optimized.stl, motors.stl, electronics.stl, 4x Prop_55mm_2Blade).
- Mass budget (74.93 g AUW): 21.69 g frame + 20.8 g motors + 14.0 g electronics
  + 14.0 g 1S LiPo + 2.44 g wiring + 2.0 g props.
- OpenFOAM CFD parameters:
  - Hover downwash frame blockage: 4.3% thrust download loss (CFD_Hover_Downwash).
  - Quadratic aerodynamic drag: CdA = 0.00289 m^2 at 0 deg (CFD_Flight_0deg: 0.1113 N @ 8 m/s).
"""

from __future__ import annotations

import math
import struct
import zlib
from pathlib import Path
import mujoco
import numpy as np


def save_png_rgb(rgb: np.ndarray, path: Path) -> None:
    """Save an (H, W, 3) uint8 RGB numpy array as a PNG using only stdlib."""
    h, w, _ = rgb.shape
    raw = b"".join(b"\x00" + rgb[y].tobytes() for y in range(h))

    def chunk(tag: bytes, data: bytes) -> bytes:
        return struct.pack("!I", len(data)) + tag + data + struct.pack("!I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    ihdr = struct.pack("!IIBBBBB", w, h, 8, 2, 0, 0, 0)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", zlib.compress(raw, 6)) + chunk(b"IEND", b"")
    path.write_bytes(png)


WORKSPACE_DIR = Path(__file__).resolve().parent
MESH_DIR = WORKSPACE_DIR / "meshes"
XML_PATH = WORKSPACE_DIR / "drone_model.xml"
RENDER_PATH = WORKSPACE_DIR / "flight_keyframes.png"

# Physical & CFD constants
AIR_DENSITY = 1.204  # kg/m^3 (20 C, matching OpenFOAM)
CDA_DRAG = 0.00289  # m^2 from CFD_Flight_0deg (0.1113 N at 8 m/s)
DOWNWASH_EFFICIENCY = 0.957  # 4.3% hover download loss from CFD_Hover_Downwash
MAX_THRUST_PER_MOTOR = 0.45  # N (~46 g max thrust for 8520 + 55mm prop)
TORQUE_PER_THRUST = 0.006  # N*m per N of thrust (yaw reaction torque)

# Motor positions (m) from Fusion 360 motorSpacing = 65.1 mm
# X forward (+), Y left (+), Z up (+)
# Front-Right (BR in +X,-Y), Front-Left (TR in +X,+Y), Rear-Left (TL in -X,+Y), Rear-Right (BL in -X,-Y)
MOTORS = [
    {"name": "fr", "pos": [0.03255, -0.03255, 0.02459], "mesh": "prop_cw_br.stl", "dir": -1},   # CW
    {"name": "fl", "pos": [0.03255, 0.03255, 0.02459], "mesh": "prop_ccw_tr.stl", "dir": +1},   # CCW
    {"name": "rl", "pos": [-0.03255, 0.03255, 0.02459], "mesh": "prop_cw_tl.stl", "dir": -1},   # CW
    {"name": "rr", "pos": [-0.03255, -0.03255, 0.02459], "mesh": "prop_ccw_bl.stl", "dir": +1},  # CCW
]


def build_drone_spec() -> mujoco.MjSpec:
    """Construct the drone MjSpec from FreeCAD STLs and Fusion 360 parameters."""
    spec = mujoco.MjSpec()
    spec.modelname = "micro_quadcopter_8520"
    spec.compiler.degree = False
    spec.compiler.meshdir = str(MESH_DIR)

    # Simulation timing & physics options
    spec.option.timestep = 0.002
    spec.option.gravity = [0.0, 0.0, -9.81]
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_RK4

    # Visual assets
    spec.add_texture(
        name="grid_tex",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        rgb1=[0.18, 0.20, 0.24],
        rgb2=[0.24, 0.27, 0.32],
        width=512,
        height=512,
    )
    spec.add_material(name="floor_mat", textures=["", "grid_tex"], texrepeat=[10, 10], reflectance=0.15)

    # Register STL meshes (all exported in mm -> scale 0.001)
    for fname in [
        "drone_frame_opt.stl",
        "motors.stl",
        "electronics.stl",
        "prop_ccw_tr.stl",
        "prop_cw_tl.stl",
        "prop_ccw_bl.stl",
        "prop_cw_br.stl",
    ]:
        spec.add_mesh(name=fname[:-4], file=fname, scale=[0.001, 0.001, 0.001])

    # Lights & Ground
    spec.worldbody.add_light(pos=[1.5, -1.5, 3.0], dir=[-0.4, 0.4, -1.0], diffuse=[0.85, 0.85, 0.85])
    spec.worldbody.add_light(pos=[-1.5, 1.5, 2.5], dir=[0.4, -0.4, -1.0], diffuse=[0.45, 0.45, 0.50])
    spec.worldbody.add_geom(
        name="ground",
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        size=[5.0, 5.0, 0.1],
        material="floor_mat",
        condim=3,
        friction=[0.8, 0.01, 0.001],
    )
    # Landing pad target marker at (0, 0) and cruise target at (1.5, 0)
    spec.worldbody.add_site(name="home_pad", pos=[0.0, 0.0, 0.001], size=[0.08, 0.08, 0.001], type=mujoco.mjtGeom.mjGEOM_CYLINDER, rgba=[0.2, 0.8, 0.3, 0.45])
    spec.worldbody.add_site(name="cruise_pad", pos=[1.5, 0.0, 0.001], size=[0.08, 0.08, 0.001], type=mujoco.mjtGeom.mjGEOM_CYLINDER, rgba=[0.2, 0.5, 0.95, 0.45])

    # Drone root body (origin at bottom of landing feet z=0)
    drone = spec.worldbody.add_body(name="drone_base", pos=[0.0, 0.0, 0.001])
    drone.add_freejoint(name="root_free")

    # Visual meshes
    drone.add_geom(name="frame_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="drone_frame_opt", rgba=[0.16, 0.18, 0.22, 1.0], contype=0, conaffinity=0, mass=0.02169)
    drone.add_geom(name="motors_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="motors", rgba=[0.75, 0.77, 0.80, 1.0], contype=0, conaffinity=0, mass=0.02080)
    drone.add_geom(name="electronics_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="electronics", rgba=[0.12, 0.48, 0.25, 1.0], contype=0, conaffinity=0, mass=0.01644)

    # 1S LiPo Battery box (19.6 x 16.0 x 7.5 mm from Fusion 360, sitting on Face41 z=10.5 mm)
    drone.add_geom(
        name="lipo_battery",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[0.0, 0.0, 0.01425],
        size=[0.0080, 0.0098, 0.00375],
        rgba=[0.15, 0.35, 0.80, 1.0],
        mass=0.01400,
        contype=1,
        conaffinity=1,
    )

    # Clean primitive collision proxies for the 4 landing feet/motor pods + center deck
    for m in MOTORS:
        drone.add_geom(
            name=f"col_pod_{m['name']}",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            pos=[m["pos"][0], m["pos"][1], 0.009],
            size=[0.00625, 0.009, 0.0],
            rgba=[0.5, 0.5, 0.5, 0.0],
            mass=0.0,
            contype=1,
            conaffinity=1,
            friction=[0.8, 0.01, 0.001],
        )

    # IMU site at MPU6050 location
    drone.add_site(name="imu_site", pos=[0.007, -0.001, 0.024], size=[0.003, 0.003, 0.003], rgba=[1, 0, 0, 0.8])
    drone.add_camera(name="chase_cam", pos=[-0.38, -0.28, 0.22], xyaxes=[0.6, -0.8, 0.0, 0.3, 0.22, 0.92])

    # 4 Propellers + Thrust Actuators
    for m in MOTORS:
        px, py, pz = m["pos"]
        prop_body = drone.add_body(name=f"prop_{m['name']}", pos=[px, py, pz])
        prop_body.add_joint(name=f"spin_{m['name']}", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1], damping=1e-6)
        prop_body.add_geom(
            name=f"prop_vis_{m['name']}",
            type=mujoco.mjtGeom.mjGEOM_MESH,
            meshname=m["mesh"][:-4],
            rgba=[0.95, 0.42, 0.10, 1.0],
            mass=0.00050,
            contype=0,
            conaffinity=0,
        )
        # Thrust site & upward thrust actuator (with reaction yaw torque)
        thrust_site = drone.add_site(name=f"thrust_{m['name']}", pos=[px, py, pz], size=[0.004, 0.004, 0.004], rgba=[0, 1, 1, 0.5])
        act = spec.add_actuator(
            name=f"motor_{m['name']}",
            target=f"thrust_{m['name']}",
            trntype=mujoco.mjtTrn.mjTRN_SITE,
            gear=[0.0, 0.0, DOWNWASH_EFFICIENCY, 0.0, 0.0, m["dir"] * TORQUE_PER_THRUST],
            ctrllimited=True,
            ctrlrange=[0.0, MAX_THRUST_PER_MOTOR],
        )
        # Spin visual propeller velocity actuator
        spec.add_actuator(
            name=f"prop_spin_{m['name']}",
            target=f"spin_{m['name']}",
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
            gainprm=[0.0005, 0, 0, 0, 0, 0, 0, 0, 0, 0],
            ctrllimited=True,
            ctrlrange=[-1.0, 1.0],
        )

    # Sensors (matching MPU6050)
    spec.add_sensor(name="imu_acc", type=mujoco.mjtSensor.mjSENS_ACCELEROMETER, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu_site")
    spec.add_sensor(name="imu_gyro", type=mujoco.mjtSensor.mjSENS_GYRO, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu_site")
    spec.add_sensor(name="drone_pos", type=mujoco.mjtSensor.mjSENS_FRAMEPOS, objtype=mujoco.mjtObj.mjOBJ_BODY, objname="drone_base")
    spec.add_sensor(name="drone_quat", type=mujoco.mjtSensor.mjSENS_FRAMEQUAT, objtype=mujoco.mjtObj.mjOBJ_BODY, objname="drone_base")

    return spec


def quat_to_euler(q: np.ndarray) -> tuple[float, float, float]:
    """Convert [w, x, y, z] quaternion to (roll, pitch, yaw) in radians."""
    w, x, y, z = q
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def run_simulation() -> None:
    spec = build_drone_spec()
    XML_PATH.write_text(spec.to_xml(), encoding="utf-8")
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    total_mass = float(np.sum(model.body_mass))
    hover_thrust_total = total_mass * 9.81 / DOWNWASH_EFFICIENCY
    print(f"Compiled MuJoCo model: bodies={model.nbody}, geoms={model.ngeom}, total_mass={total_mass*1000:.2f} g")
    print(f"Hover thrust required (with 4.3% CFD downwash loss): {hover_thrust_total:.4f} N ({hover_thrust_total/4:.4f} N/motor)")

    dt = model.opt.timestep
    sim_duration = 7.5
    steps = int(sim_duration / dt)

    renderer = mujoco.Renderer(model, height=360, width=480)
    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
    cam.trackbodyid = model.body("drone_base").id
    cam.distance = 0.45
    cam.azimuth = 135
    cam.elevation = -22

    capture_times = [0.2, 1.8, 3.8, 5.5, 7.2]
    captured_frames: list[np.ndarray] = []

    z_int = 0.0
    max_z = 0.0
    max_speed = 0.0
    max_drag = 0.0
    hover_errors = []
    cruise_x_final = 0.0

    for step in range(steps):
        t = step * dt

        # Mission waypoints:
        # 0.0 - 2.5s: Takeoff & hover at (0, 0, 1.0 m)
        # 2.5 - 5.5s: Forward cruise to (1.5, 0, 1.0 m)
        # 5.5 - 7.5s: Smooth descent to land at (1.5, 0, 0.0 m)
        if t < 2.5:
            target_pos = np.array([0.0, 0.0, 1.0])
        elif t < 5.5:
            alpha = min(1.0, (t - 2.5) / 2.2)
            target_pos = np.array([1.5 * alpha, 0.0, 1.0])
        else:
            alpha = min(1.0, (t - 5.5) / 1.6)
            target_pos = np.array([1.5, 0.0, max(0.0, 1.0 * (1.0 - alpha))])

        pos = data.body("drone_base").xpos.copy()
        vel = data.qvel[0:3].copy()  # freejoint world linear velocity
        quat = data.body("drone_base").xquat.copy()
        roll, pitch, yaw = quat_to_euler(quat)
        gyro = data.sensor("imu_gyro").data.copy()

        # Apply OpenFOAM-calibrated quadratic aerodynamic drag to drone_base
        speed = float(np.linalg.norm(vel))
        drag_force = -0.5 * AIR_DENSITY * CDA_DRAG * speed * vel
        data.xfrc_applied[model.body("drone_base").id, :3] = drag_force

        # Cascaded Position -> Attitude -> Motor Mixing Controller
        pos_err = target_pos - pos
        z_int = np.clip(z_int + pos_err[2] * dt, -0.3, 0.3)

        # Altitude thrust command (compensated for tilt)
        tilt_cos = max(0.5, math.cos(roll) * math.cos(pitch))
        fz_cmd = total_mass * (9.81 + 12.0 * pos_err[2] + 3.0 * z_int - 5.5 * vel[2]) / tilt_cos
        fz_cmd = float(np.clip(fz_cmd, 0.0, 4 * MAX_THRUST_PER_MOTOR * DOWNWASH_EFFICIENCY))
        thrust_base = (fz_cmd / DOWNWASH_EFFICIENCY) / 4.0

        # Desired pitch (forward +X) and roll (left +Y -> negative roll)
        pitch_des = float(np.clip(0.28 * pos_err[0] - 0.22 * vel[0], -0.25, 0.25))
        roll_des = float(np.clip(-(0.28 * pos_err[1] - 0.22 * vel[1]), -0.25, 0.25))
        yaw_des = 0.0

        # Attitude PD tuned for 75 g micro-quad inertia
        tau_roll = 0.018 * (roll_des - roll) - 0.0028 * gyro[0]
        tau_pitch = 0.018 * (pitch_des - pitch) - 0.0028 * gyro[1]
        tau_yaw = 0.010 * (yaw_des - yaw) - 0.0020 * gyro[2]

        # X-quad mixer: fr (+x,-y), fl (+x,+y), rl (-x,+y), rr (-x,-y)
        u_fr = thrust_base - tau_roll - tau_pitch + tau_yaw
        u_fl = thrust_base + tau_roll - tau_pitch - tau_yaw
        u_rl = thrust_base + tau_roll + tau_pitch + tau_yaw
        u_rr = thrust_base - tau_roll + tau_pitch - tau_yaw

        thrusts = [float(np.clip(u, 0.0, MAX_THRUST_PER_MOTOR)) for u in (u_fr, u_fl, u_rl, u_rr)]

        for m, thr in zip(MOTORS, thrusts):
            data.actuator(f"motor_{m['name']}").ctrl[0] = thr
            data.actuator(f"prop_spin_{m['name']}").ctrl[0] = m["dir"] * (0.2 + 1.5 * thr)

        mujoco.mj_step(model, data)

        max_z = max(max_z, float(pos[2]))
        max_speed = max(max_speed, speed)
        max_drag = max(max_drag, float(np.linalg.norm(drag_force)))
        if 1.8 <= t <= 2.4:
            hover_errors.append(abs(1.0 - float(pos[2])))
        if t >= 5.0:
            cruise_x_final = float(pos[0])

        if capture_times and t >= capture_times[0]:
            capture_times.pop(0)
            renderer.update_scene(data, camera=cam)
            captured_frames.append(renderer.render().copy())

    # Build horizontal keyframe contact sheet
    if captured_frames:
        sheet = np.concatenate(captured_frames, axis=1)
        save_png_rgb(sheet, RENDER_PATH)
        print(f"Saved keyframe sheet: {RENDER_PATH}")

    final_pos = data.body("drone_base").xpos
    mean_hover_err = float(np.mean(hover_errors)) if hover_errors else 0.0
    print(f"Simulation complete (7.50 s):")
    print(f"  Max altitude: {max_z:.3f} m (hover steady-state error: {mean_hover_err*1000:.1f} mm)")
    print(f"  Max cruise speed: {max_speed:.3f} m/s, Peak CFD drag: {max_drag*1000:.2f} mN")
    print(f"  Final landed pos: ({final_pos[0]:.3f}, {final_pos[1]:.3f}, {final_pos[2]:.4f}) m")


if __name__ == "__main__":
    run_simulation()

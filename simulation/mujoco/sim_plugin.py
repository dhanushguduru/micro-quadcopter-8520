"""Simulation-side MuJoCo Studio plugin for the 8520 Micro Quadcopter.

Uses:
- Fusion 360 optimized assembly (`droneframe_optimized_assy`):
  fusion_drone_frame_opt.stl (17.35 cm^3 = 21.51 g PLA), fusion_battery.stl, fusion_wiring.stl
- FreeCAD component meshes: motors.stl, electronics.stl, 4x prop_*.stl
- OpenFOAM CFD parameters: CdA = 0.00289 m^2, 4.3% hover downwash loss
"""

from __future__ import annotations

import math
from pathlib import Path
import messages as user_messages
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
import numpy as np

WORKSPACE_DIR = Path(__file__).resolve().parent
MESH_DIR = WORKSPACE_DIR / "meshes"

AIR_DENSITY = 1.204
CDA_DRAG = 0.00289
DOWNWASH_EFFICIENCY = 0.957
MAX_THRUST_PER_MOTOR = 0.45
TORQUE_PER_THRUST = 0.006

MOTORS = [
    {"name": "fr", "pos": [0.03255, -0.03255, 0.02459], "mesh": "prop_cw_br", "dir": -1},
    {"name": "fl", "pos": [0.03255, 0.03255, 0.02459], "mesh": "prop_ccw_tr", "dir": +1},
    {"name": "rl", "pos": [-0.03255, 0.03255, 0.02459], "mesh": "prop_cw_tl", "dir": -1},
    {"name": "rr", "pos": [-0.03255, -0.03255, 0.02459], "mesh": "prop_ccw_bl", "dir": +1},
]


def _quat_to_euler(q: np.ndarray) -> tuple[float, float, float]:
    w, x, y, z = q
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


class SimPlugin(plugin.SimPlugin):
    """Builds the Fusion+FreeCAD drone scene and runs the cascaded PID controller."""

    mode: str = "hover"
    target_x: float = 0.0
    target_y: float = 0.0
    target_z: float = 1.0
    enable_cfd_drag: bool = True
    enable_downwash_loss: bool = True

    z_int: float = 0.0
    x_int: float = 0.0
    y_int: float = 0.0
    last_drag_mn: float = 0.0
    last_thrusts: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    spec: mujoco.MjSpec | None = None

    def build_spec(self) -> mujoco.MjSpec:
        spec = mujoco.MjSpec()
        spec.modelname = "micro_quadcopter_8520"
        spec.compiler.degree = False
        spec.compiler.meshdir = str(MESH_DIR)

        spec.option.timestep = 0.002
        spec.option.gravity = [0.0, 0.0, -9.81]
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST

        spec.visual.headlight.diffuse = [0.7, 0.7, 0.7]
        spec.visual.headlight.ambient = [0.35, 0.35, 0.35]
        spec.visual.global_.azimuth = 135
        spec.visual.global_.elevation = -22

        spec.add_texture(
            type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
            builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
            rgb1=[0.18, 0.25, 0.35],
            rgb2=[0.04, 0.06, 0.09],
            width=512,
            height=512,
        )
        spec.add_texture(
            name="grid_tex",
            type=mujoco.mjtTexture.mjTEXTURE_2D,
            builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
            mark=mujoco.mjtMark.mjMARK_EDGE,
            rgb1=[0.18, 0.22, 0.28],
            rgb2=[0.12, 0.15, 0.20],
            markrgb=[0.4, 0.45, 0.5],
            width=512,
            height=512,
        )
        floor_mat = spec.add_material(name="floor_mat", texrepeat=[10, 10], texuniform=True, reflectance=0.15)
        floor_mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "grid_tex"

        for fname in [
            "fusion_drone_frame_opt.stl",
            "fusion_battery.stl",
            "fusion_wiring.stl",
            "motors.stl",
            "electronics.stl",
            "prop_ccw_tr.stl",
            "prop_cw_tl.stl",
            "prop_ccw_bl.stl",
            "prop_cw_br.stl",
        ]:
            spec.add_mesh(name=fname[:-4], file=fname, scale=[0.001, 0.001, 0.001])

        spec.worldbody.add_light(pos=[1.5, -1.5, 3.0], dir=[-0.4, 0.4, -1.0], diffuse=[0.85, 0.85, 0.85])
        spec.worldbody.add_geom(
            name="ground",
            type=mujoco.mjtGeom.mjGEOM_PLANE,
            size=[10.0, 10.0, 0.1],
            material="floor_mat",
            condim=3,
            friction=[0.8, 0.01, 0.001],
        )
        spec.worldbody.add_site(
            name="home_pad",
            pos=[0.0, 0.0, 0.001],
            size=[0.08, 0.08, 0.001],
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            rgba=[0.2, 0.8, 0.3, 0.4],
        )
        spec.worldbody.add_site(
            name="cruise_pad",
            pos=[1.5, 0.0, 0.001],
            size=[0.08, 0.08, 0.001],
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            rgba=[0.2, 0.5, 0.95, 0.4],
        )

        drone = spec.worldbody.add_body(name="drone_base", pos=[0.0, 0.0, 0.001])
        drone.add_freejoint(name="root_free")

        # Visual meshes (Fusion 360 PLA DroneFrame_Optimized + battery + wiring + FreeCAD motors & electronics)
        drone.add_geom(name="frame_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="fusion_drone_frame_opt", rgba=[0.18, 0.20, 0.25, 1.0], contype=0, conaffinity=0, mass=0.02169)
        drone.add_geom(name="battery_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="fusion_battery", rgba=[0.15, 0.38, 0.85, 1.0], contype=0, conaffinity=0, mass=0.01400)
        drone.add_geom(name="wiring_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="fusion_wiring", rgba=[0.85, 0.20, 0.20, 1.0], contype=0, conaffinity=0, mass=0.00244)
        drone.add_geom(name="motors_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="motors", rgba=[0.78, 0.80, 0.84, 1.0], contype=0, conaffinity=0, mass=0.02080)
        drone.add_geom(name="electronics_vis", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="electronics", rgba=[0.12, 0.50, 0.26, 1.0], contype=0, conaffinity=0, mass=0.01400)

        # Clean primitive collision proxies for the 4 landing pods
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

        drone.add_site(name="imu_site", pos=[0.007, -0.001, 0.024], size=[0.003, 0.003, 0.003], rgba=[1, 0, 0, 0.8])

        for m in MOTORS:
            px, py, pz = m["pos"]
            prop_body = drone.add_body(name=f"prop_{m['name']}", pos=[px, py, pz])
            prop_body.add_joint(name=f"spin_{m['name']}", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1], damping=1e-5)
            prop_body.add_geom(
                name=f"prop_vis_{m['name']}",
                type=mujoco.mjtGeom.mjGEOM_MESH,
                meshname=m["mesh"],
                rgba=[0.96, 0.44, 0.10, 1.0],
                mass=0.00050,
                contype=0,
                conaffinity=0,
            )
            drone.add_site(name=f"thrust_{m['name']}", pos=[px, py, pz], size=[0.004, 0.004, 0.004], rgba=[0, 1, 1, 0.4])
            spec.add_actuator(
                name=f"motor_{m['name']}",
                target=f"thrust_{m['name']}",
                trntype=mujoco.mjtTrn.mjTRN_SITE,
                gear=[0.0, 0.0, 1.0, 0.0, 0.0, m["dir"] * TORQUE_PER_THRUST],
                ctrllimited=True,
                ctrlrange=[0.0, MAX_THRUST_PER_MOTOR],
            )
            # Velocity-regulated visual spin actuator (kv=1e-4 -> tracks target rad/s smoothly)
            spec.add_actuator(
                name=f"prop_spin_{m['name']}",
                target=f"spin_{m['name']}",
                trntype=mujoco.mjtTrn.mjTRN_JOINT,
                dyntype=mujoco.mjtDyn.mjDYN_NONE,
                gaintype=mujoco.mjtGain.mjGAIN_FIXED,
                biastype=mujoco.mjtBias.mjBIAS_AFFINE,
                gainprm=[1e-4, 0, 0, 0, 0, 0, 0, 0, 0, 0],
                biasprm=[0, 0, -1e-4, 0, 0, 0, 0, 0, 0, 0],
                ctrllimited=True,
                ctrlrange=[-40.0, 40.0],
            )

        spec.add_sensor(name="imu_acc", type=mujoco.mjtSensor.mjSENS_ACCELEROMETER, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu_site")
        spec.add_sensor(name="imu_gyro", type=mujoco.mjtSensor.mjSENS_GYRO, objtype=mujoco.mjtObj.mjOBJ_SITE, objname="imu_site")
        return spec

    @messages.handler
    def on_load_model(self, event: messages.LoadModelEvent) -> bool:
        if event.path:
            return False
        self.spec = self.build_spec()
        self.handle.set_model(self.spec)
        return True

    @messages.handler
    def on_reset(self, event: messages.ResetEvent) -> None:
        del event
        self.z_int = 0.0
        self.x_int = 0.0
        self.y_int = 0.0
        self.last_drag_mn = 0.0
        self.last_thrusts = (0.0, 0.0, 0.0, 0.0)

    @messages.handler
    def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
        if self in event.plugins:
            self.handle.reload()

    @messages.handler
    def on_flight_command(self, snapshot: user_messages.FlightCommand) -> None:
        self.mode = snapshot.mode
        self.target_x = snapshot.target_x
        self.target_y = snapshot.target_y
        self.target_z = snapshot.target_z
        self.enable_cfd_drag = snapshot.enable_cfd_drag
        self.enable_downwash_loss = snapshot.enable_downwash_loss

    @messages.handler
    def on_pre_step(self, event: messages.PreStepEvent) -> None:
        model, data = event.model, event.data
        dt = model.opt.timestep
        t = float(data.time)
        total_mass = float(np.sum(model.body_mass))
        dw_eff = DOWNWASH_EFFICIENCY if self.enable_downwash_loss else 1.0

        pos = data.body("drone_base").xpos.copy()
        vel = data.qvel[0:3].copy()
        quat = data.body("drone_base").xquat.copy()
        roll, pitch, yaw = _quat_to_euler(quat)
        gyro = data.sensor("imu_gyro").data.copy()

        # OpenFOAM CFD quadratic drag
        speed = float(np.linalg.norm(vel))
        if self.enable_cfd_drag:
            drag_force = -0.5 * AIR_DENSITY * CDA_DRAG * speed * vel
        else:
            drag_force = np.zeros(3)
        data.xfrc_applied[model.body("drone_base").id, :3] = drag_force
        self.last_drag_mn = float(np.linalg.norm(drag_force)) * 1000.0

        if self.mode == "idle":
            for m in MOTORS:
                data.actuator(f"motor_{m['name']}").ctrl[0] = 0.0
                data.actuator(f"prop_spin_{m['name']}").ctrl[0] = 0.0
            self.last_thrusts = (0.0, 0.0, 0.0, 0.0)
            return

        # Compute target setpoint by mode
        if self.mode == "cruise":
            target = np.array([1.5, 0.0, self.target_z])
        elif self.mode == "orbit":
            ang = 0.8 * t
            target = np.array([0.75 * math.cos(ang), 0.75 * math.sin(ang), self.target_z])
        elif self.mode == "land":
            target = np.array([pos[0], pos[1], 0.0])
        elif self.mode == "mission":
            cyc = t % 8.0
            if cyc < 2.5:
                target = np.array([0.0, 0.0, 1.0])
            elif cyc < 5.5:
                alpha = min(1.0, (cyc - 2.5) / 2.2)
                target = np.array([1.5 * alpha, 0.0, 1.0])
            else:
                alpha = min(1.0, (cyc - 5.5) / 1.8)
                target = np.array([1.5, 0.0, max(0.0, 1.0 * (1.0 - alpha))])
        else:  # "hover"
            target = np.array([self.target_x, self.target_y, self.target_z])

        pos_err = target - pos
        self.x_int = float(np.clip(self.x_int + pos_err[0] * dt, -1.0, 1.0))
        self.y_int = float(np.clip(self.y_int + pos_err[1] * dt, -1.0, 1.0))
        self.z_int = float(np.clip(self.z_int + pos_err[2] * dt, -0.3, 0.3))

        tilt_cos = max(0.5, math.cos(roll) * math.cos(pitch))
        fz_cmd = total_mass * (9.81 + 12.0 * pos_err[2] + 3.0 * self.z_int - 5.5 * vel[2]) / tilt_cos
        fz_cmd = float(np.clip(fz_cmd, 0.0, 4 * MAX_THRUST_PER_MOTOR * dw_eff))
        thrust_base = (fz_cmd / dw_eff) / 4.0

        # World-frame desired acceleration -> body-frame tilt (pitch_des, roll_des)
        ax_des = 0.45 * pos_err[0] + 0.12 * self.x_int - 0.35 * vel[0]
        ay_des = 0.45 * pos_err[1] + 0.12 * self.y_int - 0.35 * vel[1]
        cy, sy = math.cos(yaw), math.sin(yaw)
        ax_body = cy * ax_des + sy * ay_des
        ay_body = -sy * ax_des + cy * ay_des

        pitch_des = float(np.clip(ax_body, -0.22, 0.22))
        roll_des = float(np.clip(-ay_body, -0.22, 0.22))

        tau_roll = 0.015 * (roll_des - roll) - 0.0030 * gyro[0]
        tau_pitch = 0.015 * (pitch_des - pitch) - 0.0030 * gyro[1]
        tau_yaw = 0.012 * (0.0 - yaw) - 0.0025 * gyro[2]

        # fr/rl have dir=-1 (-Z torque), fl/rr have dir=+1 (+Z torque)
        u_fr = thrust_base - tau_roll - tau_pitch - tau_yaw
        u_fl = thrust_base + tau_roll - tau_pitch + tau_yaw
        u_rl = thrust_base + tau_roll + tau_pitch - tau_yaw
        u_rr = thrust_base - tau_roll + tau_pitch + tau_yaw

        thrusts = [float(np.clip(u, 0.0, MAX_THRUST_PER_MOTOR)) for u in (u_fr, u_fl, u_rl, u_rr)]
        for m, thr in zip(MOTORS, thrusts):
            # Apply effective thrust (accounting for CFD downwash loss)
            data.actuator(f"motor_{m['name']}").ctrl[0] = thr * dw_eff
            data.actuator(f"prop_spin_{m['name']}").ctrl[0] = m["dir"] * (10.0 + 50.0 * thr)
        self.last_thrusts = tuple(thrusts)  # type: ignore[assignment]

    @messages.handler
    def on_post_step(self, event: messages.PostStepEvent) -> None:
        data = event.data
        pos = data.body("drone_base").xpos
        vel = data.qvel[0:3]
        roll, pitch, yaw = _quat_to_euler(data.body("drone_base").xquat)
        self.handle.send_to_viewer(
            user_messages.DroneTelemetry(
                sim_time=float(data.time),
                mode=self.mode,
                pos_x=float(pos[0]),
                pos_y=float(pos[1]),
                pos_z=float(pos[2]),
                speed=float(np.linalg.norm(vel)),
                roll_deg=math.degrees(roll),
                pitch_deg=math.degrees(pitch),
                yaw_deg=math.degrees(yaw),
                drag_mn=self.last_drag_mn,
                thrust_fr=self.last_thrusts[0],
                thrust_fl=self.last_thrusts[1],
                thrust_rl=self.last_thrusts[2],
                thrust_rr=self.last_thrusts[3],
            )
        )

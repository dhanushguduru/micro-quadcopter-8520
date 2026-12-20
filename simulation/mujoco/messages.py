"""Shared message definitions between sim_plugin.py and viewer_plugin.py."""

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class FlightCommand(messages.Snapshot):
    """UI -> sim: flight mode, target setpoint, and CFD physics options."""

    mode: str = "hover"  # "idle", "hover", "cruise", "orbit", "land", "mission"
    target_x: float = 0.0
    target_y: float = 0.0
    target_z: float = 1.0
    enable_cfd_drag: bool = True
    enable_downwash_loss: bool = True


@dataclasses.dataclass(frozen=True)
class DroneTelemetry(messages.Snapshot):
    """sim -> UI: live flight telemetry."""

    sim_time: float = 0.0
    mode: str = "hover"
    pos_x: float = 0.0
    pos_y: float = 0.0
    pos_z: float = 0.0
    speed: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    drag_mn: float = 0.0
    thrust_fr: float = 0.0
    thrust_fl: float = 0.0
    thrust_rl: float = 0.0
    thrust_rr: float = 0.0

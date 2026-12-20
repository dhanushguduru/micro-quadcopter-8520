"""Viewer-side Dear ImGui Studio plugin for the 8520 Micro Quadcopter."""

import messages as user_messages
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins

imgui = app_plugins.imgui


class ViewerPlugin(plugin.ViewerPlugin):
    """Interactive Flight Control & Telemetry panel."""

    mode: str = "hover"
    target_x: float = 0.0
    target_y: float = 0.0
    target_z: float = 1.0
    enable_cfd_drag: bool = True
    enable_downwash_loss: bool = True
    wind_speed_y: float = 0.0
    telemetry: user_messages.DroneTelemetry = user_messages.DroneTelemetry()
    window_open: bool = True

    @messages.handler
    def on_telemetry(self, snapshot: user_messages.DroneTelemetry) -> None:
        self.telemetry = snapshot

    def _send(self) -> None:
        self.viewer.send_to_sim(
            user_messages.FlightCommand(
                mode=self.mode,
                target_x=self.target_x,
                target_y=self.target_y,
                target_z=self.target_z,
                enable_cfd_drag=self.enable_cfd_drag,
                enable_downwash_loss=self.enable_downwash_loss,
                wind_speed_y=self.wind_speed_y,
            )
        )

    @messages.handler
    def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
        del event
        if not self.window_open:
            return
        expanded, self.window_open = imgui.Begin(
            "8520 Drone Flight Control###DroneFlightWindow", self.window_open
        )
        try:
            if not expanded:
                return

            imgui.TextUnformatted("Flight Mode / Mission:")
            buttons = [
                ("Hover", "hover", True),
                ("Cruise (+1.5m)", "cruise", True),
                ("Orbit", "orbit", False),
                ("Figure-8", "figure8", True),
                ("Square Patrol", "square", True),
                ("Wind Gust", "wind_gust", False),
                ("Auto Mission", "mission", True),
                ("Land", "land", True),
                ("Motors Off", "idle", False),
            ]
            for label, mode_key, sameline in buttons:
                if imgui.Button(label):
                    self.mode = mode_key
                    self._send()
                if sameline:
                    imgui.SameLine()

            if imgui.Button("Reset Drone"):
                self.viewer.send_to_sim(messages.ResetEvent())

            imgui.Separator()
            c1, self.target_z = imgui.SliderFloat("Target Altitude (m)", self.target_z, 0.2, 2.5)
            c2, self.target_x = imgui.SliderFloat("Target X (m)", self.target_x, -2.0, 2.0)
            c3, self.target_y = imgui.SliderFloat("Target Y (m)", self.target_y, -2.0, 2.0)
            c4, self.wind_speed_y = imgui.SliderFloat("Crosswind Y (m/s)", self.wind_speed_y, -8.0, 8.0)
            c5, self.enable_cfd_drag = imgui.Checkbox("CFD Aerodynamic Drag (CdA=0.00289)", self.enable_cfd_drag)
            c6, self.enable_downwash_loss = imgui.Checkbox("CFD Hover Downwash Loss (4.3%)", self.enable_downwash_loss)
            if c1 or c2 or c3 or c4 or c5 or c6:
                self._send()

            imgui.Separator()
            t = self.telemetry
            imgui.TextUnformatted(f"Mode: {t.mode.upper()}   t = {t.sim_time:.2f} s")
            imgui.TextUnformatted(f"Pos: ({t.pos_x:+.2f}, {t.pos_y:+.2f}, {t.pos_z:+.2f}) m   Speed: {t.speed:.2f} m/s")
            imgui.TextUnformatted(f"Attitude R/P/Y: ({t.roll_deg:+.1f}, {t.pitch_deg:+.1f}, {t.yaw_deg:+.1f}) deg")
            imgui.TextUnformatted(f"CFD Drag: {t.drag_mn:.2f} mN")
            imgui.TextUnformatted(
                f"Motors (N): FR={t.thrust_fr:.3f}  FL={t.thrust_fl:.3f}  RL={t.thrust_rl:.3f}  RR={t.thrust_rr:.3f}"
            )
        finally:
            imgui.End()

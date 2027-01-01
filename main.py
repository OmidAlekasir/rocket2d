"""Interactive Falcon 9-style booster flight sandbox. Run with: python main.py"""

from __future__ import annotations

import math
import time
import tkinter as tk

from simulation import RocketSimulation


BACKGROUND = "#08111f"
PANEL = "#101d2d"
TEXT = "#e7f0fa"
MUTED = "#91a4ba"
ACCENT = "#62d6a5"


class RocketApp:
    def __init__(self, root: tk.Tk) -> None:
        self.root = root
        self.simulation = RocketSimulation()
        self.running = True
        self.last_frame = time.perf_counter()
        self.sim_rate = tk.DoubleVar(value=1.0)
        self.ascent_target_km = tk.DoubleVar(value=10.0)
        self.skip_ascent = tk.BooleanVar(value=True)
        self.skip_ascent_label = tk.StringVar()
        self.ascent_altitude_label = tk.StringVar()
        self.site_mode: str | None = None

        root.title("RETURN | Automatic Booster Flight Sandbox")
        root.geometry("1180x820")
        root.minsize(900, 680)
        root.configure(bg=BACKGROUND)

        header = tk.Frame(root, bg=BACKGROUND, padx=20, pady=11)
        header.pack(fill="x")
        tk.Label(
            header, text="RETURN", bg=BACKGROUND, fg=ACCENT,
            font=("Segoe UI", 20, "bold"),
        ).pack(side="left")
        tk.Label(
            header, text="  FALCON 9-STYLE BOOSTER / AUTOMATIC PID LANDING",
            bg=BACKGROUND, fg=TEXT, font=("Segoe UI", 10, "bold"),
        ).pack(side="left", pady=(5, 0))
        tk.Label(
            header, text="OPTIONAL ASCENT  /  AUTO LZ RECOVERY",
            bg=BACKGROUND, fg=MUTED, font=("Segoe UI", 9),
        ).pack(side="right", pady=(7, 0))

        site_bar = tk.Frame(root, bg=BACKGROUND, padx=16, pady=5)
        site_bar.pack(fill="x")
        self.launch_site_button = self._button(
            site_bar, "LAUNCH PAD", lambda: self._choose_site_mode("launch")
        )
        self.launch_site_button.pack(side="left", padx=(0, 7))
        self.landing_site_button = self._button(
            site_bar, "LANDING PAD", lambda: self._choose_site_mode("landing")
        )
        self.landing_site_button.pack(side="left", padx=(0, 12))
        tk.Label(
            site_bar, text="Select a pad, then click the view.",
            bg=BACKGROUND, fg=MUTED, font=("Segoe UI", 9),
        ).pack(side="left")
        tk.Label(
            site_bar, text="ASCENT TARGET", bg=BACKGROUND, fg=ACCENT,
            font=("Segoe UI", 8, "bold"),
        ).pack(side="left", padx=(18, 5))
        self.ascent_target_input = tk.Spinbox(
            site_bar, from_=1, to=100, increment=1,
            textvariable=self.ascent_target_km, width=5, justify="right",
            bg=PANEL, fg=TEXT, buttonbackground=PANEL,
            relief="flat", font=("Consolas", 10),
        )
        self.ascent_target_input.pack(side="left")
        tk.Label(
            site_bar, text="km", bg=BACKGROUND, fg=MUTED,
            font=("Segoe UI", 9),
        ).pack(side="left", padx=(4, 0))
        tk.Label(
            site_bar, textvariable=self.ascent_altitude_label,
            bg=BACKGROUND, fg=ACCENT, font=("Segoe UI", 8, "bold"),
        ).pack(side="left", padx=(10, 5))
        self.skip_ascent_toggle = tk.Checkbutton(
            site_bar,
            textvariable=self.skip_ascent_label,
            variable=self.skip_ascent,
            command=self._update_skip_ascent_labels,
            indicatoron=False,
            bg="#163b32",
            fg=ACCENT,
            activebackground="#245845",
            activeforeground=TEXT,
            selectcolor="#163b32",
            relief="flat",
            bd=0,
            padx=10,
            pady=6,
            font=("Segoe UI", 8, "bold"),
            cursor="hand2",
        )
        self.skip_ascent_toggle.pack(side="right")
        self._update_skip_ascent_labels()

        self.canvas = tk.Canvas(
            root, bg="#0b1727", highlightthickness=0, height=540,
        )
        self.canvas.pack(fill="both", expand=True, padx=16)
        self.canvas.bind("<Button-1>", self._map_click)

        controls = tk.Frame(root, bg=BACKGROUND, padx=16, pady=8)
        controls.pack(fill="x")
        action_row = tk.Frame(controls, bg=BACKGROUND)
        action_row.pack(fill="x")
        self.launch_button = self._button(action_row, "LAUNCH", self._launch, ACCENT)
        self.launch_button.pack(side="left", padx=(0, 7))
        self.pause_button = self._button(action_row, "PAUSE", self._toggle_pause)
        self.pause_button.pack(side="left", padx=(0, 7))
        self.reset_button = self._button(action_row, "RESET", self._reset)
        self.reset_button.pack(side="left", padx=(0, 15))
        tk.Label(
            action_row, text="SIM RATE", bg=BACKGROUND, fg=MUTED,
            font=("Segoe UI", 8, "bold"),
        ).pack(side="left", padx=(0, 3))
        self.sim_rate_scale = tk.Scale(
            action_row, from_=0.25, to=10.0, resolution=0.25,
            orient="horizontal", variable=self.sim_rate, length=130,
            bg=BACKGROUND, fg=TEXT, troughcolor=PANEL, highlightthickness=0,
            bd=0, activebackground=ACCENT, showvalue=True,
        )
        self.sim_rate_scale.pack(side="left")
        tk.Label(
            action_row, text="SPACE launch / pause    R reset",
            bg=BACKGROUND, fg=MUTED, font=("Segoe UI", 9),
        ).pack(side="right", padx=5)

        self.status_var = tk.StringVar(value=self.simulation.message)
        tk.Label(
            root, textvariable=self.status_var, bg=PANEL, fg=TEXT,
            anchor="w", padx=20, pady=9, font=("Segoe UI", 9),
        ).pack(fill="x")

        root.bind("<space>", self._space_key)
        root.bind("<Key-r>", lambda _event: self._reset())
        root.bind("<Key-R>", lambda _event: self._reset())
        root.protocol("WM_DELETE_WINDOW", self._close)
        self._tick()

    @staticmethod
    def _button(
        parent: tk.Widget, label: str, command, color: str = TEXT
    ) -> tk.Button:
        return tk.Button(
            parent, text=label, command=command, bg=PANEL, fg=color,
            activebackground="#20334a", activeforeground=color,
            relief="flat", bd=0, padx=12, pady=8,
            font=("Segoe UI", 8, "bold"), cursor="hand2",
        )

    def _update_skip_ascent_labels(self) -> None:
        skipping = self.skip_ascent.get()
        self.skip_ascent_label.set(
            "SKIP ASCENT: ON" if skipping else "SKIP ASCENT: OFF"
        )
        self.ascent_altitude_label.set(
            "LANDING START" if skipping else "ASCENT TARGET"
        )
        if hasattr(self, "skip_ascent_toggle"):
            color = "#163b32" if skipping else PANEL
            foreground = ACCENT if skipping else TEXT
            self.skip_ascent_toggle.configure(
                bg=color, selectcolor=color, fg=foreground,
            )

    def _choose_site_mode(self, mode: str) -> None:
        if self.simulation.phase not in ("READY", "LANDED", "CRASHED"):
            return
        self.site_mode = mode
        self.canvas.configure(cursor="crosshair")
        self._update_site_buttons()
        self.status_var.set(
            f"Click the flight view to place the {mode} pad."
        )

    def _update_site_buttons(self) -> None:
        launch_color = ACCENT if self.site_mode == "launch" else TEXT
        landing_color = ACCENT if self.site_mode == "landing" else TEXT
        self.launch_site_button.configure(fg=launch_color)
        self.landing_site_button.configure(fg=landing_color)

    def _map_click(self, event: tk.Event) -> None:
        if self.site_mode is None:
            return
        width = max(self.canvas.winfo_width(), 1)
        height = max(self.canvas.winfo_height(), 1)
        scale, camera_x, _ground_y = self._camera(width, height)
        clicked_world_x = (event.x - width / 2.0) / scale + camera_x
        sim = self.simulation
        reference_x = clicked_world_x - sim.GROUND_ROTATION_SPEED * sim.elapsed
        if self.site_mode == "launch":
            sim.set_sites(reference_x, sim.landing_x)
        else:
            sim.set_sites(sim.launch_x, reference_x)
        label = "Launch pad" if self.site_mode == "launch" else "Landing pad"
        self.status_var.set(f"{label} placed at {reference_x:+,.0f} m.")
        self.site_mode = None
        self.canvas.configure(cursor="")
        self._update_site_buttons()

    def _launch(self) -> None:
        try:
            target_altitude = float(self.ascent_target_km.get()) * 1_000.0
            self.simulation.set_ascent_target_altitude(target_altitude)
        except (ValueError, tk.TclError):
            self.status_var.set("Enter an ascent target from 1 to 100 km.")
            return
        if self.simulation.launch(skip_ascent=self.skip_ascent.get()):
            self.running = True
            self.site_mode = None
            self.canvas.configure(cursor="")
            self._update_site_buttons()
            self.pause_button.configure(text="PAUSE")
            self.last_frame = time.perf_counter()

    def _toggle_pause(self) -> None:
        if self.simulation.phase not in RocketSimulation.ACTIVE_PHASES:
            return
        self.running = not self.running
        self.pause_button.configure(text="RESUME" if not self.running else "PAUSE")
        self.last_frame = time.perf_counter()

    def _reset(self) -> None:
        self.simulation.reset()
        self.running = True
        self.site_mode = None
        self.canvas.configure(cursor="")
        self._update_site_buttons()
        self.pause_button.configure(text="PAUSE")
        self.last_frame = time.perf_counter()

    def _space_key(self, _event) -> None:
        if self.simulation.phase in ("READY", "LANDED", "CRASHED"):
            self._launch()
        else:
            self._toggle_pause()

    def _close(self) -> None:
        self.root.destroy()

    def _tick(self) -> None:
        now = time.perf_counter()
        dt = min(now - self.last_frame, 0.1)
        self.last_frame = now
        if self.running:
            self.simulation.step(dt * self.sim_rate.get())
        self._draw()
        self.root.after(25, self._tick)

    def _camera(self, width: int, height: int) -> tuple[float, float, float]:
        sim = self.simulation
        rocket = sim.rocket
        points = [sim.launch_pad_x, sim.landing_pad_x]
        if sim.phase in (*RocketSimulation.ACTIVE_PHASES, "LANDED", "CRASHED"):
            points.append(rocket.x)
        min_x, max_x = min(points), max(points)
        center_x = (min_x + max_x) / 2.0
        horizontal_span = max(max_x - min_x, 10_000.0) * 1.15
        vertical_span = max(
            12_000.0, sim.max_altitude * 1.12, sim.altitude * 1.15,
            sim.ascent_target_altitude * 1.1,
        )
        horizontal_scale = (width - 100.0) / horizontal_span
        vertical_scale = (height - 145.0) / vertical_span
        scale = max(0.0001, min(horizontal_scale, vertical_scale))
        return scale, center_x, height - 52.0

    def _draw(self) -> None:
        canvas = self.canvas
        canvas.delete("all")
        width = max(canvas.winfo_width(), 1)
        height = max(canvas.winfo_height(), 1)
        sim = self.simulation
        rocket = sim.rocket
        scale, camera_x, ground_y = self._camera(width, height)
        screen_x = lambda world_x: width / 2.0 + (world_x - camera_x) * scale
        screen_y = lambda altitude: ground_y - altitude * scale

        for i in range(12):
            y0 = int(height * i / 12)
            y1 = int(height * (i + 1) / 12) + 1
            shade = self._sky_color(i)
            canvas.create_rectangle(0, y0, width, y1, fill=shade, outline=shade)
        for i in range(38):
            sx = (i * 193 + 41) % width
            sy = (i * 107 + 31) % max(int(height * 0.68), 1)
            canvas.create_oval(sx, sy, sx + 2, sy + 2, fill="#64758a", outline="")

        visible_altitude = max(0.0, (ground_y - 32.0) / scale)
        interval = 2_000 if visible_altitude < 30_000 else 10_000
        for altitude in range(0, int(visible_altitude) + interval, interval):
            gy = screen_y(altitude)
            if gy < 14:
                continue
            canvas.create_line(0, gy, width, gy, fill="#1a2c40", dash=(2, 6))
            canvas.create_text(
                14, gy - 9, text=f"{altitude:,} m", fill="#73869b",
                anchor="w", font=("Segoe UI", 8),
            )

        canvas.create_rectangle(
            0, ground_y, width, height, fill="#14251f", outline=""
        )
        canvas.create_line(0, ground_y, width, ground_y, fill="#52715b", width=2)
        self._draw_pad(
            canvas, screen_x(sim.launch_pad_x), ground_y, "LAUNCH", scale
        )
        self._draw_pad(
            canvas, screen_x(sim.landing_pad_x), ground_y, "TARGET", scale
        )
        target_line_y = screen_y(sim.ascent_target_altitude)
        if target_line_y > 20.0:
            canvas.create_line(
                0, target_line_y, width, target_line_y,
                fill="#d2a85d", dash=(5, 5),
            )
            canvas.create_text(
                width - 12, target_line_y - 9,
                text=f"APOGEE TARGET  {sim.ascent_target_altitude / 1_000:.1f} km",
                fill="#e0bd79", anchor="e", font=("Segoe UI", 8, "bold"),
            )

        if len(sim.trail) > 1:
            trail_points: list[float] = []
            for tx, ty in sim.trail:
                trail_points.extend(
                    (screen_x(tx), screen_y(ty) - self._sprite_length(scale) / 2.0)
                )
            canvas.create_line(
                *trail_points, fill="#ee9c5e", width=2, smooth=True,
            )

        if sim.phase in (*RocketSimulation.ACTIVE_PHASES, "LANDED", "CRASHED"):
            sprite_length = self._sprite_length(scale)
            sprite_width = max(11.0, min(30.0, 3.7 * scale))
            sprite_half_height = (
                sprite_length / 2.0 * abs(math.cos(rocket.angle))
                + sprite_width / 2.0 * abs(math.sin(rocket.angle))
            )
            bottom_y = screen_y(sim.altitude)
            if (
                sim.phase in ("LANDED", "CRASHED")
                and sim.touchdown_surface_height
            ):
                bottom_y = ground_y - max(
                    4.0, sim.touchdown_surface_height * scale
                )
            sprite_y = bottom_y - sprite_half_height
            self._draw_rocket(
                canvas, screen_x(rocket.x), sprite_y, rocket.angle,
                rocket.nozzle_angle, sim.engine_on, sprite_length,
                sprite_width,
                sim.altitude,
            )
        elif sim.phase == "READY":
            length = self._sprite_length(scale)
            self._draw_rocket(
                canvas, screen_x(sim.launch_pad_x), ground_y - length / 2.0,
                0.0, 0.0, False, length,
                max(11.0, min(30.0, 3.7 * scale)), 0.0,
            )

        self._draw_hud(canvas, width, height)
        active = sim.phase in RocketSimulation.ACTIVE_PHASES
        site_ready = sim.phase in ("READY", "LANDED", "CRASHED")
        self.launch_button.configure(
            state="normal" if site_ready else "disabled"
        )
        self.pause_button.configure(state="normal" if active else "disabled")
        for button in (self.launch_site_button, self.landing_site_button):
            button.configure(state="normal" if site_ready else "disabled")
        self.ascent_target_input.configure(state="normal" if site_ready else "disabled")
        self.skip_ascent_toggle.configure(state="normal" if site_ready else "disabled")
        if self.site_mode is not None:
            self.status_var.set(
                f"Click the flight view to place the {self.site_mode} pad."
            )
        elif active or site_ready:
            self.status_var.set(
                f"{sim.message}    |    PID automatic control"
                f"    |    t = {sim.elapsed:,.1f} s    |    recoveries = {sim.landings}"
            )

    @staticmethod
    def _sprite_length(scale: float) -> float:
        return max(58.0, min(165.0, RocketSimulation.BOOSTER_LENGTH * scale))

    @staticmethod
    def _draw_pad(
        canvas: tk.Canvas, x: float, y: float, label: str, scale: float
    ) -> None:
        deck_y = y - max(
            4.0, RocketSimulation.PAD_DECK_HEIGHT * scale
        )
        canvas.create_line(
            x - 24, deck_y, x + 24, deck_y, fill="#a9bac5", width=4
        )
        canvas.create_line(x - 16, deck_y, x - 16, y, fill="#8195a3", width=2)
        canvas.create_line(x + 16, deck_y, x + 16, y, fill="#8195a3", width=2)
        color = ACCENT if label == "TARGET" else "#c6d2d9"
        canvas.create_text(
            x, y + 14, text=label, fill=color, font=("Segoe UI", 8, "bold"),
        )

    @staticmethod
    def _draw_rocket(
        canvas: tk.Canvas,
        x: float,
        y: float,
        angle: float,
        nozzle_angle: float,
        engine_on: bool,
        length: float,
        width: float,
        altitude: float,
    ) -> None:
        up = (math.sin(angle), -math.cos(angle))
        right = (math.cos(angle), math.sin(angle))
        half_length = length / 2.0
        half_width = width / 2.0

        def point(along: float, across: float = 0.0) -> tuple[float, float]:
            return (
                x + up[0] * along + right[0] * across,
                y + up[1] * along + right[1] * across,
            )

        tip = point(half_length)
        shoulder_left = point(half_length * 0.82, half_width * 0.58)
        shoulder_right = point(half_length * 0.82, -half_width * 0.58)
        top_left = point(half_length * 0.72, half_width)
        top_right = point(half_length * 0.72, -half_width)
        bottom_left = point(-half_length * 0.82, half_width)
        bottom_right = point(-half_length * 0.82, -half_width)
        skirt_left = point(-half_length, half_width * 0.8)
        skirt_right = point(-half_length, -half_width * 0.8)

        canvas.create_polygon(
            *tip, *shoulder_left, *top_left, *bottom_left,
            *skirt_left, *skirt_right, *bottom_right, *top_right,
            *shoulder_right, fill="#e4e9e9", outline="#ffffff", width=1,
        )

        def band(position: float, band_length: float, fill: str) -> None:
            first = point(position + band_length / 2, half_width)
            second = point(position + band_length / 2, -half_width)
            third = point(position - band_length / 2, -half_width)
            fourth = point(position - band_length / 2, half_width)
            canvas.create_polygon(*first, *second, *third, *fourth, fill=fill, outline="")

        band(half_length * 0.67, max(3.0, length * 0.075), "#20272d")
        band(-half_length * 0.56, max(2.0, length * 0.025), "#262d33")
        band(-half_length * 0.82, max(4.0, length * 0.075), "#252c32")

        fin_center = point(half_length * 0.28)
        fin_width = max(5.0, width * 0.65)
        for sign in (-1.0, 1.0):
            fin_outer = (
                fin_center[0] + right[0] * sign * (half_width + fin_width),
                fin_center[1] + right[1] * sign * (half_width + fin_width),
            )
            fin_inner = (
                fin_center[0] + right[0] * sign * half_width,
                fin_center[1] + right[1] * sign * half_width,
            )
            fin_a = (
                fin_inner[0] + up[0] * length * 0.055,
                fin_inner[1] + up[1] * length * 0.055,
            )
            fin_b = (
                fin_outer[0] - up[0] * length * 0.035,
                fin_outer[1] - up[1] * length * 0.035,
            )
            fin_c = (
                fin_outer[0] + up[0] * length * 0.035,
                fin_outer[1] + up[1] * length * 0.035,
            )
            canvas.create_polygon(
                *fin_a, *fin_inner, *fin_outer, *fin_b, *fin_c,
                fill="#343d43", outline="#606a70",
            )

        if altitude < 160.0:
            for sign in (-1.0, 1.0):
                leg_attach = (
                    point(-half_length * 0.62, sign * half_width * 0.45)
                )
                leg_tip = point(-half_length, sign * width * 1.2)
                canvas.create_line(
                    *leg_attach, *leg_tip, fill="#c6ced0", width=2,
                )

        tail = point(-half_length)
        if engine_on:
            nozzle_axis = (
                math.sin(angle + nozzle_angle),
                -math.cos(angle + nozzle_angle),
            )
            flame_length = max(18.0, length * 0.38)
            for index in range(5):
                offset = (index - 2) * width * 0.12
                nozzle = (
                    tail[0] + right[0] * offset,
                    tail[1] + right[1] * offset,
                )
                flame_tip = (
                    nozzle[0] - nozzle_axis[0] * flame_length,
                    nozzle[1] - nozzle_axis[1] * flame_length,
                )
                flame_half = max(1.0, width * 0.075)
                canvas.create_line(
                    nozzle[0], nozzle[1], flame_tip[0], flame_tip[1],
                    fill="#ff9d42" if index % 2 else "#ffe19c",
                    width=flame_half,
                )

        nozzle_pivot = point(-half_length * 0.68)
        nozzle_tip = (
            nozzle_pivot[0] - math.sin(angle + nozzle_angle) * width * 0.7,
            nozzle_pivot[1] + math.cos(angle + nozzle_angle) * width * 0.7,
        )
        canvas.create_line(*nozzle_pivot, *nozzle_tip, fill=ACCENT, width=2)

    def _draw_hud(self, canvas: tk.Canvas, width: int, height: int) -> None:
        sim = self.simulation
        rocket = sim.rocket
        box_x, box_y = 15, 15
        rows = [
            ("PHASE", sim.phase),
            ("ALTITUDE", f"{sim.altitude:,.0f} m"),
            (
                "LANDING START" if self.skip_ascent.get() else "APOGEE TARGET",
                f"{sim.ascent_target_altitude / 1_000:.1f} km",
            ),
            ("VERTICAL SPEED", f"{rocket.vy:+,.1f} m/s"),
            ("HORIZONTAL SPEED", f"{sim.relative_vx:+,.1f} m/s"),
            ("ATTITUDE", f"{math.degrees(rocket.angle):+.2f} deg"),
            ("FUEL", f"{rocket.fuel / sim.FUEL_CAPACITY * 100:,.1f}%"),
            (
                "THROTTLE",
                f"{sim.ENGINE_COUNT} engines / {sim.throttle_percent:.0f}%"
                if sim.engine_on else "OFF",
            ),
            ("NOZZLE CMD / ACT", f"{sim.nozzle_command_deg:+.1f} / {sim.nozzle_angle_deg:+.1f} deg"),
            ("THRUST", f"{rocket.thrust / 1_000_000:,.2f} MN"),
        ]
        box_width, box_height = 275, 15 + len(rows) * 20 + 10
        canvas.create_rectangle(
            box_x, box_y, box_x + box_width, box_y + box_height,
            fill="#0b1727", outline="#34475a", width=1,
        )
        for index, (label, value) in enumerate(rows):
            yy = box_y + 17 + index * 20
            canvas.create_text(
                box_x + 10, yy, text=label, fill=MUTED, anchor="w",
                font=("Segoe UI", 8, "bold"),
            )
            canvas.create_text(
                box_x + box_width - 10, yy, text=value,
                fill=ACCENT if index == 0 else TEXT,
                anchor="e", font=("Consolas", 8),
            )
        canvas.create_text(
            width - 15, 19,
            text=(
                "EARTH ROTATION: PADS "
                f"+{sim.GROUND_ROTATION_SPEED * sim.elapsed / 1_000:,.1f} km EAST"
            ),
            fill=ACCENT, anchor="ne", font=("Consolas", 9, "bold"),
        )
        canvas.create_text(
            width - 15, 36,
            text=f"LAUNCH {sim.launch_pad_x:+,.0f} m     TARGET {sim.landing_pad_x:+,.0f} m",
            fill=TEXT, anchor="ne", font=("Consolas", 9),
        )
        self._draw_instrument_sidebar(canvas, width, height)

    def _draw_instrument_sidebar(
        self, canvas: tk.Canvas, width: int, height: int
    ) -> None:
        sim = self.simulation
        panel_x = width - 188
        panel_y = 52
        panel_width = 172
        panel_height = min(390, max(345, height - 90))
        panel_bottom = min(height - 16, panel_y + panel_height)
        canvas.create_rectangle(
            panel_x, panel_y, panel_x + panel_width, panel_bottom,
            fill="#0b1727", outline="#34475a", width=1,
        )
        canvas.create_text(
            panel_x + 14, panel_y + 18, text="FLIGHT SYSTEMS",
            fill=TEXT, anchor="w", font=("Segoe UI", 8, "bold"),
        )
        canvas.create_line(
            panel_x + 12, panel_y + 34, panel_x + panel_width - 12,
            panel_y + 34, fill="#34475a",
        )

        gauge_top = panel_y + 57
        gauge_bottom = panel_y + 193
        thrust_fraction = (
            0.0 if sim.available_thrust <= 0.0
            else min(1.0, max(0.0, sim.rocket.thrust / sim.available_thrust))
        )
        gauges = (
            (
                "THRUST", thrust_fraction, f"{thrust_fraction * 100:.0f}%",
                "#ffad5c",
            ),
            (
                "FUEL", sim.rocket.fuel / sim.FUEL_CAPACITY,
                f"{sim.rocket.fuel / sim.FUEL_CAPACITY * 100:.0f}%",
                ACCENT,
            ),
        )
        for index, (label, fraction, value, color) in enumerate(gauges):
            center_x = panel_x + 49 + index * 75
            bar_top = gauge_top + 20
            bar_bottom = gauge_bottom - 17
            bar_width = 27
            fraction = min(1.0, max(0.0, fraction))
            fill_top = bar_bottom - (bar_bottom - bar_top) * fraction
            canvas.create_text(
                center_x, gauge_top, text=label, fill=MUTED,
                font=("Segoe UI", 7, "bold"),
            )
            canvas.create_rectangle(
                center_x - bar_width / 2, bar_top,
                center_x + bar_width / 2, bar_bottom,
                fill="#14253a", outline="#3d5267",
            )
            if fraction > 0.0:
                canvas.create_rectangle(
                    center_x - bar_width / 2 + 2, fill_top,
                    center_x + bar_width / 2 - 2, bar_bottom - 2,
                    fill=color, outline="",
                )
            canvas.create_text(
                center_x, gauge_bottom, text=value, fill=TEXT,
                font=("Consolas", 8, "bold"),
            )

        attitude_center_x = panel_x + panel_width / 2
        attitude_center_y = panel_y + 285
        radius = 52
        canvas.create_text(
            attitude_center_x, panel_y + 220, text="BODY ATTITUDE",
            fill=MUTED, font=("Segoe UI", 7, "bold"),
        )
        canvas.create_oval(
            attitude_center_x - radius, attitude_center_y - radius,
            attitude_center_x + radius, attitude_center_y + radius,
            fill="#101f31", outline="#52718a", width=2,
        )
        canvas.create_line(
            attitude_center_x, attitude_center_y - radius + 8,
            attitude_center_x, attitude_center_y + radius - 8,
            fill="#3b5267", dash=(3, 4),
        )
        body_line_length = radius * 0.78
        canvas.create_line(
            attitude_center_x, attitude_center_y,
            attitude_center_x + math.sin(sim.rocket.angle) * body_line_length,
            attitude_center_y - math.cos(sim.rocket.angle) * body_line_length,
            fill=ACCENT, width=4, capstyle=tk.ROUND,
        )
        nozzle_axis_angle = sim.rocket.angle + sim.rocket.nozzle_angle
        nozzle_line_length = radius * 0.62
        canvas.create_line(
            attitude_center_x, attitude_center_y,
            attitude_center_x - math.sin(nozzle_axis_angle) * nozzle_line_length,
            attitude_center_y + math.cos(nozzle_axis_angle) * nozzle_line_length,
            fill="#ffad5c", width=2, capstyle=tk.ROUND,
        )
        canvas.create_oval(
            attitude_center_x - 3, attitude_center_y - 3,
            attitude_center_x + 3, attitude_center_y + 3,
            fill=TEXT, outline="",
        )
        canvas.create_text(
            attitude_center_x, attitude_center_y + radius + 10,
            text=f"BODY {math.degrees(sim.rocket.angle):+.1f} deg",
            fill=TEXT, font=("Consolas", 8, "bold"),
        )
        canvas.create_text(
            attitude_center_x, attitude_center_y + radius + 25,
            text=f"NOZZLE {math.degrees(sim.rocket.nozzle_angle):+.1f} deg",
            fill=TEXT, font=("Consolas", 8, "bold"),
        )

    @staticmethod
    def _sky_color(band: int) -> str:
        start = (8, 17, 31)
        end = (22, 42, 63)
        fraction = band / 11
        rgb = tuple(round(a + (b - a) * fraction) for a, b in zip(start, end))
        return "#" + "".join(f"{channel:02x}" for channel in rgb)


def main() -> None:
    root = tk.Tk()
    RocketApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()

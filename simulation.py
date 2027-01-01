"""Automatic two-dimensional rigid-body model of a Falcon 9-style first stage."""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Rocket:
    x: float = 0.0
    y: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    angle: float = 0.0
    angular_rate: float = 0.0
    fuel: float = 0.0
    nozzle_angle: float = 0.0
    nozzle_command: float = 0.0
    throttle: float = 0.0
    thrust: float = 0.0


class PIDController:
    """PID with derivative-on-measurement, bounded output, and integral state."""

    def __init__(
        self,
        kp: float,
        ki: float,
        kd: float,
        output_min: float,
        output_max: float,
        integral_limit: float = 0.0,
    ) -> None:
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.output_min = output_min
        self.output_max = output_max
        self.integral_limit = integral_limit
        self.integral = 0.0
        self.previous_measurement: float | None = None

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_measurement = None

    def update(
        self,
        setpoint: float,
        measurement: float,
        dt: float,
        measurement_rate: float | None = None,
        angular_error: bool = False,
    ) -> float:
        error = setpoint - measurement
        if angular_error:
            error = (error + math.pi) % (2.0 * math.pi) - math.pi
        if dt <= 0.0:
            return 0.0
        if measurement_rate is None:
            measurement_rate = (
                0.0 if self.previous_measurement is None
                else (measurement - self.previous_measurement) / dt
            )
        self.previous_measurement = measurement
        self.integral = max(
            -self.integral_limit,
            min(self.integral_limit, self.integral + error * dt),
        )
        output = (
            self.kp * error + self.ki * self.integral
            - self.kd * measurement_rate
        )
        return max(self.output_min, min(self.output_max, output))


class RocketSimulation:
    """Altitude ascent followed by an automatic PID-controlled landing."""

    GRAVITY = 9.80665
    SEA_LEVEL_DENSITY = 1.225
    SEA_LEVEL_PRESSURE = 101_325.0
    SCALE_HEIGHT = 8_500.0
    EARTH_RADIUS = 6_371_000.0
    EARTH_ROTATION_RATE = 7.2921159e-5
    SITE_LATITUDE = math.radians(28.5)
    GROUND_ROTATION_SPEED = (
        EARTH_ROTATION_RATE * EARTH_RADIUS * math.cos(SITE_LATITUDE)
    )

    BOOSTER_LENGTH = 70.0
    BOOSTER_DIAMETER = 3.7
    DRY_MASS = 22_200.0
    FUEL_CAPACITY = 411_000.0
    ENGINE_COUNT = 9
    SEA_LEVEL_THRUST = 7_607_000.0
    VACUUM_THRUST = 8_227_000.0
    SEA_LEVEL_ISP = 282.0
    VACUUM_ISP = 311.0
    GIMBAL_LIMIT = math.radians(5.0)
    GIMBAL_RATE = math.radians(20.0)
    ENGINE_LEVER_ARM = 28.0

    AXIAL_DRAG_COEFFICIENT = 0.45
    SIDE_DRAG_COEFFICIENT = 0.8
    FRONT_AREA = math.pi * (BOOSTER_DIAMETER / 2.0) ** 2
    SIDE_AREA = BOOSTER_LENGTH * BOOSTER_DIAMETER * 0.75
    CENTER_OF_PRESSURE_OFFSET = 8.0
    PITCH_DAMPING_COEFFICIENT = 5.0

    PAD_RADIUS = 40.0
    PAD_DECK_HEIGHT = 2.0
    SAFE_TOUCHDOWN_SPEED = 8.0
    SAFE_TOUCHDOWN_HORIZONTAL_SPEED = 5.0
    SAFE_TOUCHDOWN_ANGLE = math.radians(8.0)
    SAFE_TOUCHDOWN_ANGULAR_RATE = math.radians(5.0)
    MAX_LANDING_DESCENT_SPEED = 80.0
    LANDING_DECELERATION = 3.0
    ASCENT_ALTITUDE_TOLERANCE = 50.0
    ASCENT_APOGEE_MARGIN = 0.0
    MAX_LANDING_TILT = math.radians(45.0)
    MAX_STEP = 0.01
    MAX_FRAME_STEP = 0.25
    MIN_ASCENT_ALTITUDE = 1_000.0
    MAX_ASCENT_ALTITUDE = 100_000.0
    ACTIVE_PHASES = ("AUTO ASCENT", "AUTO LANDING")

    def __init__(self) -> None:
        self.rocket = Rocket(fuel=self.FUEL_CAPACITY)
        self.phase = "READY"
        self.elapsed = 0.0
        self.max_altitude = 0.0
        self.landings = 0
        self.launch_x = 0.0
        self.landing_x = 1_000.0
        self.ascent_target_altitude = 10_000.0
        self.message = "Choose sites and an ascent target, then launch."
        self.recovery_success: bool | None = None
        self.touchdown_x: float | None = None
        self.touchdown_vx: float | None = None
        self.touchdown_vy: float | None = None
        self.touchdown_angle: float | None = None
        self.touchdown_angular_rate: float | None = None
        self.touchdown_surface_height: float | None = None
        self.trail: list[tuple[float, float]] = []
        self._trail_time = 0.0
        self._reset_controllers()

    def _reset_controllers(self) -> None:
        self.horizontal_pid = PIDController(
            kp=0.0035, ki=0.000005, kd=0.15,
            output_min=-12.0, output_max=12.0, integral_limit=20_000.0,
        )
        self.vertical_pid = PIDController(
            kp=1.4, ki=0.02, kd=0.05,
            output_min=-9.5, output_max=25.0, integral_limit=300.0,
        )
        self.attitude_pid = PIDController(
            kp=2.5, ki=0.0, kd=3.5,
            output_min=-0.8, output_max=0.8,
        )

    @property
    def mass(self) -> float:
        return self.DRY_MASS + self.rocket.fuel

    @property
    def speed(self) -> float:
        return math.hypot(self.air_relative_vx, self.rocket.vy)

    @property
    def available_thrust(self) -> float:
        _density, pressure = self.atmosphere(self.altitude)
        pressure_fraction = pressure / self.SEA_LEVEL_PRESSURE
        return self.VACUUM_THRUST - (
            self.VACUUM_THRUST - self.SEA_LEVEL_THRUST
        ) * pressure_fraction

    @property
    def relative_vx(self) -> float:
        return self.rocket.vx - self.GROUND_ROTATION_SPEED

    @property
    def air_relative_vx(self) -> float:
        altitude = max(self.altitude, 0.0)
        air_rotation_speed = (
            self.EARTH_ROTATION_RATE
            * (self.EARTH_RADIUS + altitude)
            * math.cos(self.SITE_LATITUDE)
        )
        return self.rocket.vx - air_rotation_speed

    @property
    def launch_pad_x(self) -> float:
        return self.launch_x + self.GROUND_ROTATION_SPEED * self.elapsed

    @property
    def landing_pad_x(self) -> float:
        return self.landing_x + self.GROUND_ROTATION_SPEED * self.elapsed

    @property
    def altitude(self) -> float:
        return max(0.0, self.rocket.y - self.body_half_height(self.rocket.angle))

    @property
    def engine_on(self) -> bool:
        return (
            self.phase == "AUTO ASCENT"
            or self.phase == "AUTO LANDING" and self.rocket.throttle > 0.0
        ) and self.rocket.fuel > 0.0

    @property
    def nozzle_command_deg(self) -> float:
        return math.degrees(self.rocket.nozzle_command)

    @property
    def nozzle_angle_deg(self) -> float:
        return math.degrees(self.rocket.nozzle_angle)

    def set_sites(self, launch_x: float, landing_x: float) -> None:
        if self.phase not in ("READY", "LANDED", "CRASHED"):
            raise RuntimeError("Launch and landing sites can only change between flights.")
        if not math.isfinite(launch_x) or not math.isfinite(landing_x):
            raise ValueError("Site coordinates must be finite numbers.")
        self.launch_x = launch_x
        self.landing_x = landing_x

    def set_ascent_target_altitude(self, altitude: float) -> None:
        if self.phase not in ("READY", "LANDED", "CRASHED"):
            raise RuntimeError("The ascent target can only change between flights.")
        if (
            not math.isfinite(altitude)
            or altitude < self.MIN_ASCENT_ALTITUDE
            or altitude > self.MAX_ASCENT_ALTITUDE
        ):
            raise ValueError(
                f"Ascent altitude must be between {self.MIN_ASCENT_ALTITUDE:g} "
                f"and {self.MAX_ASCENT_ALTITUDE:g} metres."
            )
        self.ascent_target_altitude = altitude

    def set_nozzle_angle_deg(self, angle: float) -> float:
        if not math.isfinite(angle):
            raise ValueError("Nozzle angle must be a finite number.")
        limit = math.degrees(self.GIMBAL_LIMIT)
        self.rocket.nozzle_command = math.radians(max(-limit, min(limit, angle)))
        return self.nozzle_command_deg

    def set_throttle_percent(self, percent: float) -> float:
        if not math.isfinite(percent):
            raise ValueError("Thrust command must be a finite number.")
        self.rocket.throttle = max(0.0, min(100.0, percent)) / 100.0
        return self.throttle_percent

    @property
    def throttle_percent(self) -> float:
        return self.rocket.throttle * 100.0

    def launch(self, skip_ascent: bool = False) -> bool:
        if self.phase not in ("READY", "LANDED", "CRASHED"):
            return False
        self.rocket = Rocket(
            x=self.launch_x,
            y=self.BOOSTER_LENGTH / 2.0,
            vx=self.GROUND_ROTATION_SPEED,
            fuel=self.FUEL_CAPACITY,
            throttle=1.0,
        )
        self.phase = "AUTO ASCENT"
        self.elapsed = 0.0
        self.max_altitude = 0.0
        self.message = (
            f"Vertical ascent to {self.ascent_target_altitude / 1_000:.1f} km."
        )
        self._reset_controllers()
        self.recovery_success = None
        self.touchdown_x = None
        self.touchdown_vx = None
        self.touchdown_vy = None
        self.touchdown_angle = None
        self.touchdown_angular_rate = None
        self.touchdown_surface_height = None
        self.trail = [(self.launch_x, 0.0)]
        self._trail_time = 0.0
        if skip_ascent:
            while self.phase == "AUTO ASCENT":
                self._step_once(self.MAX_STEP)
            if self.phase == "AUTO LANDING":
                self.message = (
                    "Ascent visually skipped. PID landing controller engaged "
                    f"at {self.altitude / 1_000:.1f} km."
                )
        return True

    def reset(self) -> None:
        self.rocket = Rocket(fuel=self.FUEL_CAPACITY)
        self.phase = "READY"
        self.elapsed = 0.0
        self.max_altitude = 0.0
        self.message = "Choose sites and an ascent target, then launch."
        self.recovery_success = None
        self.touchdown_x = None
        self.touchdown_vx = None
        self.touchdown_vy = None
        self.touchdown_angle = None
        self.touchdown_angular_rate = None
        self.trail = []
        self._trail_time = 0.0
        self._reset_controllers()

    def step(self, dt: float) -> None:
        if self.phase not in self.ACTIVE_PHASES or dt <= 0.0:
            return
        remaining = min(dt, self.MAX_FRAME_STEP)
        while remaining > 1e-9 and self.phase in self.ACTIVE_PHASES:
            step_dt = min(remaining, self.MAX_STEP)
            self._step_once(step_dt)
            remaining -= step_dt

    def _step_once(self, dt: float) -> None:
        rocket = self.rocket
        self.elapsed += dt
        self.max_altitude = max(self.max_altitude, self.altitude)

        if (
            self.phase == "AUTO ASCENT"
            and rocket.vy <= 0.0
            and self.altitude >= (
                self.ascent_target_altitude - self.ASCENT_ALTITUDE_TOLERANCE
            )
        ):
            self.phase = "AUTO LANDING"
            self.message = "Ascent apogee reached. Automatic PID landing controller engaged."
        if self.phase == "AUTO ASCENT":
            self._update_ascent_controller()
        elif self.phase == "AUTO LANDING":
            self._update_landing_controller(dt)
        if rocket.fuel <= 0.0:
            rocket.throttle = 0.0
            rocket.nozzle_command = 0.0
            self.message = "Propellant depleted. Automatic controller cannot produce thrust."

        rho, pressure = self.atmosphere(self.altitude)
        pressure_fraction = pressure / self.SEA_LEVEL_PRESSURE
        thrust = 0.0
        mass_flow = 0.0
        if self.phase in self.ACTIVE_PHASES and rocket.fuel > 0.0:
            max_thrust = self.VACUUM_THRUST - (
                self.VACUUM_THRUST - self.SEA_LEVEL_THRUST
            ) * pressure_fraction
            isp = self.VACUUM_ISP - (
                self.VACUUM_ISP - self.SEA_LEVEL_ISP
            ) * pressure_fraction
            thrust = max_thrust * rocket.throttle
            mass_flow = thrust / (isp * self.GRAVITY)
        burn = min(rocket.fuel, mass_flow * dt)
        if mass_flow > 0.0 and burn < mass_flow * dt:
            thrust *= burn / (mass_flow * dt)
        average_mass = self.DRY_MASS + rocket.fuel - burn / 2.0
        rocket.fuel = max(0.0, rocket.fuel - burn)
        rocket.thrust = thrust

        gimbal_delta = self.GIMBAL_RATE * dt
        rocket.nozzle_angle += max(
            -gimbal_delta,
            min(gimbal_delta, rocket.nozzle_command - rocket.nozzle_angle),
        )

        body_x = math.sin(rocket.angle)
        body_y = math.cos(rocket.angle)
        side_x = math.cos(rocket.angle)
        side_y = -math.sin(rocket.angle)
        axial_speed = (
            self.air_relative_vx * body_x + rocket.vy * body_y
        )
        side_speed = (
            self.air_relative_vx * side_x + rocket.vy * side_y
        )

        axial_force = (
            -0.5 * rho * self.AXIAL_DRAG_COEFFICIENT * self.FRONT_AREA
            * axial_speed * abs(axial_speed)
        )
        side_force = (
            -0.5 * rho * self.SIDE_DRAG_COEFFICIENT * self.SIDE_AREA
            * side_speed * abs(side_speed)
        )

        ax = (
            thrust * math.sin(rocket.angle + rocket.nozzle_angle)
            + body_x * axial_force + side_x * side_force
        ) / average_mass - (
            rocket.vx * rocket.vy / (self.EARTH_RADIUS + self.altitude)
        )
        ay = (
            thrust * math.cos(rocket.angle + rocket.nozzle_angle)
            + body_y * axial_force + side_y * side_force
        ) / average_mass - self.GRAVITY

        dynamic_pressure = 0.5 * rho * self.speed**2
        normal_moment = -self.CENTER_OF_PRESSURE_OFFSET * side_force
        damping_moment = -(
            dynamic_pressure * self.SIDE_AREA * self.BOOSTER_LENGTH
            * self.PITCH_DAMPING_COEFFICIENT
            * rocket.angular_rate * self.BOOSTER_LENGTH
            / (2.0 * max(self.speed, 1.0))
        )
        engine_moment = -thrust * self.ENGINE_LEVER_ARM * math.sin(rocket.nozzle_angle)
        moment_of_inertia = average_mass * self.BOOSTER_LENGTH**2 / 12.0
        angular_acceleration = (
            engine_moment + normal_moment + damping_moment
        ) / moment_of_inertia

        rocket.vx += ax * dt
        rocket.vy += ay * dt
        rocket.angular_rate += angular_acceleration * dt
        rocket.angle += rocket.angular_rate * dt
        rocket.x += rocket.vx * dt
        rocket.y += rocket.vy * dt
        self._trail_time += dt
        if self._trail_time >= 0.15:
            self.trail.append((rocket.x, self.altitude))
            self._trail_time = 0.0

        if self.phase in self.ACTIVE_PHASES and rocket.fuel <= 0.0:
            rocket.thrust = 0.0
            rocket.throttle = 0.0
            rocket.nozzle_command = 0.0
            self.message = "Propellant depleted. Automatic controller cannot produce thrust."
        surface_height = self._surface_height_at(rocket.x)
        if (
            rocket.y
            <= self.body_half_height(rocket.angle) + surface_height
            and rocket.vy < 0.0
            and self.elapsed > 0.02
        ):
            self._touchdown()

    def _touchdown(self) -> None:
        rocket = self.rocket
        surface_height = self._surface_height_at(rocket.x)
        rocket.y = self.body_half_height(rocket.angle) + surface_height
        self.touchdown_surface_height = surface_height
        rocket.throttle = 0.0
        rocket.nozzle_command = 0.0
        self.touchdown_x = rocket.x
        self.touchdown_vx = self.relative_vx
        self.touchdown_vy = rocket.vy
        self.touchdown_angle = rocket.angle
        self.touchdown_angular_rate = rocket.angular_rate
        rocket.thrust = 0.0
        self.recovery_success = (
            abs(rocket.x - self.landing_pad_x) <= self.PAD_RADIUS
            and abs(self.relative_vx) <= self.SAFE_TOUCHDOWN_HORIZONTAL_SPEED
            and abs(rocket.vy) <= self.SAFE_TOUCHDOWN_SPEED
            and abs(self._wrap_angle(rocket.angle)) <= self.SAFE_TOUCHDOWN_ANGLE
            and abs(rocket.angular_rate) <= self.SAFE_TOUCHDOWN_ANGULAR_RATE
        )
        self.phase = "LANDED" if self.recovery_success else "CRASHED"
        if self.recovery_success:
            self.landings += 1
            self.message = "Booster recovered within the selected pad limits."
        else:
            self.message = "Hard landing. Review the landing site and PID tuning."

    def _update_landing_controller(self, dt: float) -> None:
        rocket = self.rocket
        altitude = self.altitude
        target_vertical_speed = -min(
            self.MAX_LANDING_DESCENT_SPEED,
            math.sqrt(2.0 * self.LANDING_DECELERATION * max(altitude, 0.0)),
        )
        horizontal_acceleration = self.horizontal_pid.update(
            self.landing_pad_x, rocket.x, dt,
            measurement_rate=self.relative_vx,
        )
        vertical_acceleration = self.vertical_pid.update(
            target_vertical_speed, rocket.vy, dt
        )
        vertical_acceleration = max(
            -self.GRAVITY + 0.1,
            min(20.0, vertical_acceleration),
        )

        thrust_x = horizontal_acceleration
        thrust_y = vertical_acceleration + self.GRAVITY
        requested_acceleration = math.hypot(thrust_x, thrust_y)
        if requested_acceleration < 0.05:
            desired_angle = 0.0
        else:
            desired_angle = math.atan2(thrust_x, thrust_y)
        upright_blend = min(1.0, max(0.0, altitude / 2_000.0))
        landing_tilt_limit = math.radians(
            4.0 + (math.degrees(self.MAX_LANDING_TILT) - 4.0) * upright_blend
        )
        desired_angle = max(
            -landing_tilt_limit, min(landing_tilt_limit, desired_angle)
        )

        max_thrust = self.available_thrust
        max_acceleration = max_thrust / self.mass
        rocket.throttle = max(
            0.0,
            min(1.0, requested_acceleration / max_acceleration),
        )
        requested_thrust = max_thrust * rocket.throttle

        angular_acceleration = self.attitude_pid.update(
            desired_angle, rocket.angle, dt,
            measurement_rate=rocket.angular_rate, angular_error=True,
        )
        if requested_thrust > 0.0:
            inertia = self.mass * self.BOOSTER_LENGTH**2 / 12.0
            sin_gimbal = -(
                angular_acceleration * inertia
                / (requested_thrust * self.ENGINE_LEVER_ARM)
            )
            sin_limit = math.sin(self.GIMBAL_LIMIT)
            sin_gimbal = max(-sin_limit, min(sin_limit, sin_gimbal))
            rocket.nozzle_command = math.asin(sin_gimbal)
        else:
            rocket.nozzle_command = 0.0

    def _update_ascent_controller(self) -> None:
        rocket = self.rocket
        estimated_apogee = self.altitude + (
            max(rocket.vy, 0.0) ** 2 / (2.0 * self.GRAVITY)
        )
        rocket.throttle = (
            1.0
            if estimated_apogee
            < self.ascent_target_altitude - self.ASCENT_APOGEE_MARGIN
            else 0.0
        )
        rocket.nozzle_command = 0.0

    def _surface_height_at(self, x: float) -> float:
        pad_positions = (self.launch_pad_x, self.landing_pad_x)
        if any(abs(x - pad_x) <= self.PAD_RADIUS for pad_x in pad_positions):
            return self.PAD_DECK_HEIGHT
        return 0.0

    @classmethod
    def atmosphere(cls, altitude: float) -> tuple[float, float]:
        """Return exponential-model air density (kg/m^3) and pressure (Pa)."""
        fraction = math.exp(-max(altitude, 0.0) / cls.SCALE_HEIGHT)
        return cls.SEA_LEVEL_DENSITY * fraction, cls.SEA_LEVEL_PRESSURE * fraction

    @staticmethod
    def _wrap_angle(angle: float) -> float:
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    @classmethod
    def body_half_height(cls, angle: float) -> float:
        return (
            cls.BOOSTER_LENGTH / 2.0 * abs(math.cos(angle))
            + cls.BOOSTER_DIAMETER / 2.0 * abs(math.sin(angle))
        )

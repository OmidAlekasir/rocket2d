# RETURN — automatic reusable-booster flight sandbox

RETURN is an interactive 2D flight simulation for a Falcon 9-inspired first
stage. It flies two automatic phases:

1. **Vertical ascent:** the nine-engine cluster runs at full thrust with the
   nozzle centered until the selected altitude is reached.
2. **PID landing:** an onboard cascaded PID controller steers the booster to
   the selected landing zone, adjusts engine thrust, and attempts a soft
   touchdown.

There are no manual nozzle or thrust sliders. The HUD displays controller
commands and vehicle state; the remaining controls are mission setup, pause,
reset, and simulation rate. The drawing is a stylized booster (white tank,
dark interstage and engine section, grid fins, and landing legs), rather than a
scale-perfect rendering or an official vehicle replica.

## Run

```powershell
python main.py
```

The app uses Python's standard-library Tkinter; no third-party packages are
needed. Run the tests with:

```powershell
python -B -m unittest discover -s tests -v
```

## Controls

- **Place Launch Pad** / **Place Landing Pad**: select a site, then click in
  the flight view. The click's horizontal world coordinate is saved; the pad
  is placed on the ground line. Sites can be changed between flights.
- **Ascent Target**: choose a first-phase cutoff altitude from 1 to 100 km
  (default 10 km).
- **Launch** or **Space**: start the automatic ascent and PID-guided landing.
- **Pause / Resume** or **Space**: freeze or continue the simulation.
- **Reset** or **R**: return to the ready state without changing the sites or
  recovery count.
- **Sim Rate**: change simulation speed from 0.25x to 10x.

The rocket is rendered with its visual base and landing legs on the terrain
line at launch and touchdown. Ascent altitude is measured from the ground
contact point. During recovery the PID controller automatically commands
nozzle gimbal and thrust; these commands are visible in the telemetry panel.

## Vehicle and model assumptions

The model represents one reusable first-stage-like booster with approximate
reference values, not the complete two-stage Falcon 9 launch system:

| Quantity | Model value |
| --- | ---: |
| Booster length / diameter | 70 m / 3.7 m |
| Dry mass | 22,200 kg |
| Propellant capacity | 411,000 kg |
| Engine cluster | 9 engines, throttle-scaled together |
| Sea-level / vacuum thrust | 7.607 / 8.227 MN |
| Sea-level / vacuum specific impulse | 282 / 311 s |
| Nozzle gimbal limit / slew rate | +/- 5 deg / 20 deg/s |

These are approximate publicly reported vehicle-class values. Simplifications
include a point terrain line, constant gravity, exponential atmosphere, fixed
aerodynamic coefficients, no wind, no Earth curvature, and no aerodynamic
lift. The nine engines are treated as one throttle-scaled cluster; engine
minimum throttle, start delays, individual engine outages, stage separation,
second-stage flight, and the real boostback/entry/landing burn sequence are
not modeled. This is a controller-development sandbox, not a flight-certified
vehicle simulation.

## Physics

World coordinates are `x` (downrange, metres) and `y` (centre-of-mass height,
metres), with positive `y` upward. The vehicle begins with its centre of mass
one half-length above the ground. The rocket's attitude `theta` is measured
from vertical, positive when the nose points right. The actual nozzle
deflection from the body axis is `delta`; normalized thrust is `tau` in
`[0, 1]`.

### Atmosphere and propulsion

Air density and pressure use an exponential atmosphere:

```text
rho(h) = rho_0 * exp(-h / H)
p(h)   = p_0   * exp(-h / H)
```

where `rho_0 = 1.225 kg/m^3`, `p_0 = 101325 Pa`, and `H = 8500 m`. Maximum
cluster thrust and specific impulse are linearly interpolated from sea-level
to vacuum values by the pressure fraction `f = p / p_0`:

```text
T_max(h) = T_vac - (T_vac - T_sl) * f
Isp(h)   = Isp_vac - (Isp_vac - Isp_sl) * f
T        = tau * T_max(h)
mdot     = T / (Isp * g_0)
```

Fuel consumption per step is `burn = min(m_propellant, mdot * dt)`. If the
remaining fuel cannot sustain commanded thrust for the whole step, applied
thrust is scaled by the fraction of that step for which fuel remains. Vehicle
mass is `m = m_dry + m_propellant`. During ascent `tau = 1` and `delta = 0`.
At the target altitude ascent thrust is cut and the landing controller takes
over. Manual throttle and engine controls are not exposed in the UI.

### Translation and aerodynamic drag

The rocket body and side unit vectors are:

```text
e_body = (sin(theta),  cos(theta))
e_side = (cos(theta), -sin(theta))
v_body = v dot e_body
v_side = v dot e_side
```

Axial and broadside aerodynamic forces are approximated with quadratic drag:

```text
F_axial = -0.5 * rho * Cd_axial * A_front * v_body * abs(v_body)
F_side  = -0.5 * rho * Cd_side  * A_side  * v_side * abs(v_side)
F_aero  = F_axial * e_body + F_side * e_side
```

Thrust acts along the actual nozzle direction, `theta + delta`. Translation
follows:

```text
ax = (T * sin(theta + delta) + F_aero_x) / m
ay = (T * cos(theta + delta) + F_aero_y) / m - g_0
vx_dot = ax                 vy_dot = ay
x_dot  = vx                 y_dot  = vy
```

### Attitude and nozzle actuation

The commanded gimbal is clamped to +/-5 degrees, and the actual nozzle tracks
the command at up to 20 degrees per second. Engine thrust at a lever arm behind
the centre of mass creates pitch torque. Aerodynamic side force and simplified
rate damping also create moments:

```text
M_engine = -T * L_engine * sin(delta)
M_aero   = -d_CP * F_side
M_damp   = -q * A_side * L * C_q * (omega * L / (2 * max(speed, 1)))
I        = m * L^2 / 12
theta_ddot = (M_engine + M_aero + M_damp) / I
```

Here `omega = theta_dot`, `q = 0.5 * rho * speed^2`, and `I` approximates the
booster as a uniform slender body. The negative engine-torque sign follows
from positive `theta` meaning nose-right (clockwise in the x-right/y-up
drawing): a positive gimbal sends thrust right, pushes the tail right, and
initially rotates the nose left. Ground contact uses the projected
half-length and half-diameter of the body.

## Automatic PID controller

The ascent phase holds the nozzle at zero and commands full thrust. At the
altitude setpoint, the controller computes a desired horizontal acceleration
from landing-site position and horizontal velocity:

```text
ax_command = PID_x(x_LZ, x, vx)
```

The desired vertical descent speed is a braking profile that slows as the
booster approaches the ground:

```text
vy_target = -min(100 m/s, sqrt(2 * 5 m/s^2 * altitude))
ay_command = clamp(PID_y(vy_target, vy), -g_0 + 0.1, 20 m/s^2)
```

The two desired accelerations define a thrust direction and magnitude:

```text
thrust_x = ax_command
thrust_y = ay_command + g_0
theta_target = clamp(atan2(thrust_x, thrust_y), -70 deg, +70 deg)
tau = clamp(sqrt(thrust_x^2 + thrust_y^2) / (T_max / mass), 0, 1)
```

An inner attitude PID converts the target attitude and angular rate into a
desired angular acceleration. That acceleration becomes a nozzle command
through the engine torque model:

```text
alpha_command = PID_theta(theta_target, theta, omega)
delta = asin(clamp(-alpha_command * I / (T * L_engine),
                   -sin(5 deg), +sin(5 deg)))
```

The PID implementation uses derivative-on-measurement, bounded integral
terms, output limits, and wrapped angular error. Current gains in
`RocketSimulation._reset_controllers()` are:

| Loop | Kp | Ki | Kd | Output range |
| --- | ---: | ---: | ---: | --- |
| Horizontal position -> acceleration | 0.0025 | 0.000005 | 0.15 | +/- 12 m/s^2 |
| Vertical speed -> acceleration | 1.4 | 0.02 | 0.05 | -9.5 to +25 m/s^2 |
| Attitude -> angular acceleration | 2.5 | 0 | 2.5 | +/- 0.8 rad/s^2 |

These are initial simulation gains, not a tuned or validated flight-control
law. Controller output is limited by the vehicle's thrust and gimbal authority;
automatic landing is an attempt, not a guarantee.

### Numerical integration and landing check

The integrator uses semi-implicit Euler updates with a 0.01-second internal
step. Simulation calls are subdivided, and a single frame is capped at
0.25 seconds:

```text
v_next     = v_now + a_now * dt
position_next = position_now + v_next * dt
omega_next = omega_now + angular_acceleration * dt
theta_next = theta_now + omega_next * dt
```

A touchdown counts as a recovery only when it is within 40 m of the selected
LZ, vertical speed is at most 8 m/s, horizontal speed at most 5 m/s, attitude
within 8 degrees of vertical, and angular rate within 5 degrees per second.
These are simulation scoring limits, not a complete landing gear or
structural-load model.

## Extending the controller

The PID loops are reset at launch and run inside
`RocketSimulation._update_landing_controller()`. Tune the gains in
`RocketSimulation._reset_controllers()` and the descent profile in that
controller. Vehicle state is available on `sim.rocket`; `sim.altitude`,
`sim.mass`, and `sim.phase` are convenient derived values. Physics and
controller code live in [`simulation.py`](./simulation.py); the Tkinter
visualization and mission setup controls live in [`main.py`](./main.py).

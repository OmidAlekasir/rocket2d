# RETURN — Rocket2D automatic booster sandbox

RETURN is an interactive 2D reusable-booster simulation with a Falcon 9-inspired
vehicle and automatic PID guidance. The UI provides mission setup, automatic
flight, Earth-rotating launch/landing pads, and a live flight-instruments
sidebar. It is a controller-development sandbox, not a flight-certified
vehicle model.

## Screenshots

### Starting point

![Simulation at the starting point](screenshots/starting-point.png)

### Mid-air during automatic landing

![Rocket descending during the automatic landing phase](screenshots/rocket-midflight.png)

## Run

```powershell
python main.py
```

The app uses Python's standard-library Tkinter; no third-party packages are
needed. Run the tests with:

```powershell
python -B -m unittest discover -s tests -v
```

## Mission controls

- **Place Launch Pad** / **Place Landing Pad**: select a site, then click in
  the flight view. Clicks set the horizontal coordinates in the local
  eastward/tangent-plane world.
- **Landing Start / Ascent Target**: choose an altitude from 1 to 100 km
  (default 10 km). When ascent is skipped, this is the initial landing-phase
  altitude; otherwise it is the ascent cutoff altitude.
- **Skip Ascent**: a toggle, **ON by default**, that fast-forwards the
  full-thrust ascent to the selected altitude and displays the vehicle at
  landing-controller handoff. The ascent physics still runs, so the rocket
  carries realistic upward velocity, consumed fuel, and pad displacement into
  recovery. Turn it off to watch the ascent in real time.
- **Launch** or **Space**: begin the selected flight mode. The PID controller
  automatically commands throttle and nozzle gimbal; there are no manual
  thrust or nozzle sliders.
- **Pause / Resume** or **Space**: freeze or continue the simulation.
- **Reset** or **R**: return to the ready state without changing the sites or
  recovery count.
- **Sim Rate**: change simulation speed from 0.25x to 10x.

The right-side instruments show available-thrust fraction, remaining fuel,
and a circular attitude indicator. Its green line follows the booster body,
its orange line points down along the nozzle and shows gimbal deflection
relative to the body, and the dashed vertical line is the upright reference.
The left HUD reports horizontal speed relative to the rotating surface. Pads
drift eastward during flight, and the camera follows the mission.

## Vehicle and model assumptions

The model represents one reusable first-stage-like booster with approximate
reference values, not the complete two-stage launch system:

| Quantity | Model value |
| --- | ---: |
| Booster length / diameter | 70 m / 3.7 m |
| Dry mass | 22,200 kg |
| Propellant capacity | 411,000 kg |
| Engine cluster | 9 engines, throttle-scaled together |
| Sea-level / vacuum thrust | 7.607 / 8.227 MN |
| Sea-level / vacuum specific impulse | 282 / 311 s |
| Nozzle gimbal limit / slew rate | +/- 5 deg / 20 deg/s |
| Earth rotation rate | 7.2921159e-5 rad/s |
| Reference launch latitude | 28.5 deg (Cape Canaveral) |

At this latitude the model's eastward ground speed is approximately
408 m/s.

These are approximate publicly reported vehicle-class values. Simplifications
include a flat tangent-plane world, constant local gravity, an exponential
atmosphere, fixed aerodynamic coefficients, no wind, and no aerodynamic
lift. The atmosphere is assumed to co-rotate with Earth. Full Earth curvature
and Coriolis acceleration, latitude variation, terrain beyond the
launch/landing pad decks, engine minimum throttle,
engine-out behavior, staging, and the actual boostback/entry/landing-burn
sequence are not modeled.

## Earth-rotation model

The horizontal world axis points east. At the reference latitude, the ground
has a constant eastward inertial velocity. Both pads translate with that
velocity while the rocket's inertial motion is integrated:

$$
v_{\mathrm{ground}}
= \Omega R_{\oplus}\cos\phi
$$

$$
x_{\mathrm{launch}}(t)
= x_{\mathrm{launch},0} + v_{\mathrm{ground}}t,
\qquad
x_{\mathrm{LZ}}(t)
= x_{\mathrm{LZ},0} + v_{\mathrm{ground}}t
$$

The booster begins at the launch site's position with the ground's eastward
inertial velocity, so it does not instantaneously lose the motion it had while
resting on Earth. This initial velocity is sometimes mistaken for a continuing
"ground lock," but there is no tether or position constraint in flight: after
launch the rocket's horizontal position and velocity are integrated normally.
The pads continue translating eastward independently, and the landing
controller targets the LZ's current position and regulates horizontal velocity
relative to the surface:

$$
v_{x,\mathrm{relative}}
= v_{x,\mathrm{rocket}} - v_{\mathrm{ground}}
$$

In practice, the initial ground speed is about 408 m/s east. A booster would
otherwise appear to have that speed relative to a non-rotating inertial frame
even while motionless on the pad. Both pad coordinates use the same constant
speed, so their separation does not change; after 65 seconds they have shifted
about 26.5 km in the inertial scene. The simulation also uses surface-relative
speed for landing checks and co-rotating air speed for drag. A small
horizontal-acceleration correction approximates angular-momentum conservation
as altitude changes, but this is not a full rotating-Earth or orbital model.

On contact, the booster rests on the local surface: ordinary terrain is at
zero altitude, while either pad deck is modeled 2 m above it. This prevents
the vehicle from passing through a pad and is separate from the initial
eastward-velocity treatment. Pausing or reaching a terminal state also pauses
the simulation clock, so the pads stop moving on screen until the simulation
resumes; that is a frozen clock, not a force holding the rocket to the ground.

At altitude \(h\), the co-rotating atmosphere's eastward speed includes the
larger radius:

$$
v_{\mathrm{air}}(h)
= \Omega (R_{\oplus}+h)\cos\phi,
\qquad
v_{x,\mathrm{air-relative}}
= v_{x,\mathrm{rocket}} - v_{\mathrm{air}}(h)
$$

This captures the visible pad drift and the dominant surface-relative
horizontal velocity. It is deliberately not a full rotating-Earth inertial
model: gravity remains a constant local downward vector and the tangent-plane
approximation is only useful over limited distances and durations.

The scene camera keeps the rocket and pads in frame, so their shared eastward
translation is easy to miss visually. The flight HUD therefore reports the
cumulative eastward pad displacement since launch. During a 65-second ascent,
the pads move about 26.5 km east in the inertial world even though their
separation from one another stays constant.

## Atmosphere and propulsion

Air density and pressure use an exponential atmosphere:

$$
\rho(h) = \rho_0 e^{-h/H},
\qquad
p(h) = p_0 e^{-h/H}
$$

where \(\rho_0=1.225\ \mathrm{kg/m^3}\),
\(p_0=101325\ \mathrm{Pa}\), and \(H=8500\ \mathrm{m}\). Define the pressure
fraction \(f=p/p_0\). Maximum cluster thrust and specific impulse are linearly
interpolated from sea level to vacuum:

$$
T_{\max}(h) = T_{\mathrm{vac}}
- (T_{\mathrm{vac}}-T_{\mathrm{sl}})f
$$

$$
I_{\mathrm{sp}}(h) = I_{\mathrm{sp,vac}}
- (I_{\mathrm{sp,vac}}-I_{\mathrm{sp,sl}})f,
\qquad
T = \tau T_{\max}(h),
\qquad
\dot m = \frac{T}{I_{\mathrm{sp}}g_0}
$$

Here \(\tau\in[0,1]\) is commanded throttle. Fuel consumption per step is
limited to the propellant remaining, with thrust scaled for a partial final
burn step. Vehicle mass is \(m=m_{\mathrm{dry}}+m_{\mathrm{propellant}}\).
During ascent, \(\tau=1\) and nozzle deflection is zero.

## Translation, drag, and attitude

World coordinates are \(x\) (east, metres) and \(y\) (height, metres), with
positive \(y\) upward. The attitude \(\theta\) is measured from vertical and is
positive when the nose points right. The actual nozzle deflection is
\(\delta\). Air-relative velocity components along and across the body are:

$$
\mathbf e_{\mathrm{body}}=(\sin\theta,\cos\theta),
\qquad
\mathbf e_{\mathrm{side}}=(\cos\theta,-\sin\theta)
$$

$$
v_{\mathrm{body}}
= v_{x,\mathrm{air-relative}}\sin\theta + v_y\cos\theta,
\qquad
v_{\mathrm{side}}
= v_{x,\mathrm{air-relative}}\cos\theta - v_y\sin\theta
$$

Axial and broadside aerodynamic forces use quadratic drag:

$$
F_{\mathrm{axial}}
= -\frac12\rho C_{D,a}A_{\mathrm{front}}
v_{\mathrm{body}}|v_{\mathrm{body}}|
$$

$$
F_{\mathrm{side}}
= -\frac12\rho C_{D,s}A_{\mathrm{side}}
v_{\mathrm{side}}|v_{\mathrm{side}}|,
\qquad
\mathbf F_{\mathrm{aero}}
= F_{\mathrm{axial}}\mathbf e_{\mathrm{body}}
+ F_{\mathrm{side}}\mathbf e_{\mathrm{side}}
$$

Thrust acts along the actual nozzle direction, \(\theta+\delta\). Translation
is integrated in the inertial tangent-plane frame. The horizontal curvature
term below approximates conservation of angular momentum as the booster moves
radially in the local tangent-plane model:

$$
a_x = \frac{T\sin(\theta+\delta)+F_{\mathrm{aero},x}}{m}
- \frac{v_xv_y}{R_{\oplus}+h},
\qquad
a_y = \frac{T\cos(\theta+\delta)+F_{\mathrm{aero},y}}{m}-g_0
$$

$$
\dot v_x=a_x,\quad \dot v_y=a_y,\quad
\dot x=v_x,\quad \dot y=v_y
$$

Engine thrust at a lever arm behind the center of mass creates pitch torque.
Aerodynamic side force and simplified angular-rate damping also create
moments:

$$
M_{\mathrm{engine}}=-T L_{\mathrm{engine}}\sin\delta,
\qquad
M_{\mathrm{aero}}=-d_{\mathrm{CP}}F_{\mathrm{side}}
$$

$$
M_{\mathrm{damp}}
= -qA_{\mathrm{side}}LC_q
\frac{\omega L}{2\max(v_{\mathrm{air}},1)},
\qquad
q=\frac12\rho v_{\mathrm{air}}^2,
\qquad
v_{\mathrm{air}}=
\sqrt{v_{x,\mathrm{air-relative}}^2+v_y^2},
\qquad
I=\frac{mL^2}{12}
$$

$$
\dot\omega
= \frac{M_{\mathrm{engine}}+M_{\mathrm{aero}}+M_{\mathrm{damp}}}{I},
\qquad
\dot\theta=\omega
$$

The booster is approximated as a uniform slender body for inertia. Positive
gimbal sends thrust toward the nose side, pushing the tail oppositely. Nozzle
motion is rate-limited to 20 deg/s and clamped to +/-5 deg.

## Automatic PID controller

When ascent is enabled, the vehicle holds zero gimbal and full thrust until its
ballistic apogee estimate reaches the selected target, then cuts thrust and
coasts to apogee before handing off to the landing controller:

$$
h_{\mathrm{apogee,est}}
= h + \frac{\max(v_y,0)^2}{2g_0},
\qquad
\tau_{\mathrm{ascent}} =
\begin{cases}
1,& h_{\mathrm{apogee,est}} < h_{\mathrm{target}}\\
0,& h_{\mathrm{apogee,est}} \ge h_{\mathrm{target}}
\end{cases}
$$

The handoff occurs at apogee once the vehicle is within 50 m of the target;
measured peaks for 1, 10, and 100 km targets are within 20 m. When ascent is
skipped, the same physics advances immediately to this apogee handoff, so
vertical velocity, propellant use, elapsed time, and Earth-rotation pad drift
are preserved.

The horizontal PID drives the rocket toward the landing zone's **moving**
position. The vertical speed reference uses a braking profile that slows near
the ground:

$$
v_{y,\mathrm{target}}
= -\min\left(v_{\mathrm{descent,max}},
\sqrt{2a_{\mathrm{brake}}h}\right)
$$

The current profile uses \(v_{\mathrm{descent,max}}=80\ \mathrm{m/s}\) and
\(a_{\mathrm{brake}}=3\ \mathrm{m/s^2}\). PID outputs are requested horizontal
and vertical accelerations. Vertical acceleration is bounded to
\(-g_0+0.1\) through \(20\ \mathrm{m/s^2}\). The requested thrust direction
and throttle are:

$$
a_{x,\mathrm{cmd}}=\mathrm{PID}_x(x_{\mathrm{LZ}}(t),x,v_{x,\mathrm{relative}}),
\qquad
a_{y,\mathrm{cmd}}=\mathrm{PID}_y(v_{y,\mathrm{target}},v_y)
$$

$$
\theta_{\mathrm{thrust}}
= \operatorname{atan2}(a_{x,\mathrm{cmd}},a_{y,\mathrm{cmd}}+g_0),
\qquad
\tau=\operatorname{clamp}\left(
\frac{\sqrt{a_{x,\mathrm{cmd}}^2+(a_{y,\mathrm{cmd}}+g_0)^2}}
{T_{\max}/m},0,1\right)
$$

The outer attitude reference follows the thrust direction, but is constrained
to become progressively more upright near touchdown. The allowed tilt narrows
from 45 deg above 2 km to 4 deg at ground level:

$$
\lambda=\operatorname{clamp}\left(\frac{h}{2000\ \mathrm{m}},0,1\right),
\qquad
\theta_{\mathrm{limit}}=(4+41\lambda)\ \mathrm{deg}
$$

$$
\theta_{\mathrm{target}}
=\operatorname{clamp}(\theta_{\mathrm{thrust}},
-\theta_{\mathrm{limit}},+\theta_{\mathrm{limit}})
$$

The inner attitude PID requests angular acceleration. The corresponding engine
torque is converted to a nozzle command through the lever arm and moment of
inertia, with the physical gimbal limit applied:

$$
\alpha_{\mathrm{cmd}}
= \mathrm{PID}_{\theta}(\theta_{\mathrm{target}},\theta,\omega)
$$

$$
\delta
=\arcsin\left(
\operatorname{clamp}\left(
-\frac{\alpha_{\mathrm{cmd}}I}{T L_{\mathrm{engine}}},
-\sin 5^\circ,+\sin 5^\circ
\right)\right)
$$

The PID implementation uses derivative-on-measurement, bounded integral
terms, output limits, and wrapped angular error. Current gains in
`RocketSimulation._reset_controllers()` are:

| Loop | Kp | Ki | Kd | Output range |
| --- | ---: | ---: | ---: | --- |
| Horizontal position -> acceleration | 0.0035 | 0.000005 | 0.15 | +/- 12 m/s^2 |
| Vertical speed -> acceleration | 1.4 | 0.02 | 0.05 | -9.5 to +25 m/s^2 |
| Attitude -> angular acceleration | 2.5 | 0 | 3.5 | +/- 0.8 rad/s^2 |

These are simulation gains, not a validated flight-control law. Thrust,
gimbal, propellant, and aerodynamic limits constrain the controller; landing
is an attempt rather than a guarantee.

## Numerical integration and landing check

The integrator uses semi-implicit Euler updates with a 0.01-second internal
step. Simulation calls are subdivided, and a single frame is capped at
0.25 seconds:

$$
\mathbf v_{n+1}=\mathbf v_n+\mathbf a_n\Delta t,
\qquad
\mathbf x_{n+1}=\mathbf x_n+\mathbf v_{n+1}\Delta t
$$

$$
\omega_{n+1}=\omega_n+\dot\omega_n\Delta t,
\qquad
\theta_{n+1}=\theta_n+\omega_{n+1}\Delta t
$$

A touchdown counts as a recovery only when it is within 40 m of the moving LZ,
horizontal speed relative to the ground is at most 5 m/s, vertical speed at
most 8 m/s, attitude within 8 deg of vertical, and angular rate within 5
deg/s. These are simulation scoring limits, not a landing-gear or
structural-load model.

## Extending the controller

The PID loops are reset at launch and run inside
`RocketSimulation._update_landing_controller()`. Tune the gains in
`RocketSimulation._reset_controllers()` and the descent profile constants in
`RocketSimulation`. Vehicle state is available on `sim.rocket`;
`sim.altitude`, `sim.mass`, `sim.relative_vx`, and `sim.phase` are convenient
derived values. Physics and guidance live in
[`simulation.py`](./simulation.py); the Tkinter visualization and mission
controls live in [`main.py`](./main.py).

# Vehicle dynamics simulator: understeer, oversteer and spins

SYSMER 2A / 3A project, Camille Berta and Enzo Cherif.

The project starts from the vehicle dynamics report ([`rapport/`](rapport/), in French) and the MATLAB application
written in the second year. The current version is a Python simulator ([`python/`](python/)). It keeps the bicycle
model of the report and adds what is needed to follow a car all the way to a loss of control: nonlinear tyres, load
transfer, braking and acceleration, driver aids, and a driver who countersteers.

This document presents the model, its equations and the results. Detailed usage instructions are in
[`python/README.md`](python/README.md).

![Simulator interface: BMW M4 CS without aids, expert driver in a slide](docs/figures/10_appli_m4cs.png)

*The interface during an acceleration out of a bend in the BMW M4 CS, with the aids off. The rear lets go at about
7.5 s. The expert driver countersteers up to −30° and catches the car.*

## Contents

1. [Bicycle model](#1-bicycle-model)
2. [Equations of motion](#2-equations-of-motion)
3. [Stability in the linear range](#3-stability-in-the-linear-range)
4. [Tyres](#4-tyres)
5. [Wheel loads and rollover](#5-wheel-loads-and-rollover)
6. [Braking, engine and driver aids](#6-braking-engine-and-driver-aids)
7. [Expert driver](#7-expert-driver)
8. [Manoeuvres and criteria](#8-manoeuvres-and-criteria)
9. [Vehicles](#9-vehicles)
10. [Model verification](#10-model-verification)
11. [Results](#11-results)
12. [Limits](#12-limits)
13. [Repository layout](#13-repository-layout)

## 1. Bicycle model

The two wheels of each axle are merged into a single wheel at the middle of the axle. The vehicle is a rigid body
moving in the plane, with three degrees of freedom: moving forward, sliding sideways, and turning about itself.

![Bicycle model seen from above](docs/figures/01_schema_bicyclette.png)

The notation is the report's:

| Symbol | Meaning |
|---|---|
| $u$ | speed of the centre of gravity G |
| $\delta$ | vehicle sideslip: angle between the velocity of G and the vehicle axis |
| $\delta_f$, $\delta_r$ | slip angles of the front tyre (at A) and the rear tyre (at B) |
| $\beta$ | steering angle of the front wheels |
| $\theta$, $\dot\theta$ | heading and yaw rate |
| $L_f$, $L_r$, $L = L_f + L_r$ | distances from G to the front and rear axles; wheelbase |
| $m$, $I_z$ | mass and moment of inertia about the vertical axis through G |
| $C_f$, $C_r$ | cornering stiffnesses of the front and rear axles |
| $F_f$, $F_r$ | lateral forces of the front and rear tyres |
| $F_{xf}$, $F_{xr}$ | longitudinal forces (braking or traction) |
| $h$, $v$ | height of the centre of gravity, track width |
| $\mu$ | road grip: 1 dry, 0.7 wet, 0.3 snow, 0.1 ice |

## 2. Equations of motion

### What the report does

The report applies Newton's second law and assumes small angles. It obtains:

$$
\ddot\theta = \frac{L_f F_f - L_r F_r}{I_z}, \qquad
\dot\delta = \frac{F_r + F_f}{m u} - \dot\theta \qquad (8)
$$

$$
\delta_f = \delta + \frac{L_f\dot\theta}{u} - \beta, \qquad
\delta_r = \delta - \frac{L_r\dot\theta}{u} \qquad (11,\ 12)
$$

With linear tyres, $F_f = -C_f\,\delta_f$ and $F_r = -C_r\,\delta_r$ (13), the system becomes linear:

$$
\begin{pmatrix}\ddot\theta\\ \dot\delta\end{pmatrix} = A\begin{pmatrix}\dot\theta\\ \delta\end{pmatrix} + B\,\beta,
\qquad
A = \begin{pmatrix}
-\dfrac{C_f L_f^2 + C_r L_r^2}{u I_z} & \dfrac{C_r L_r - C_f L_f}{I_z}\\[2ex]
\dfrac{C_r L_r - C_f L_f}{m u^2} - 1 & -\dfrac{C_r + C_f}{m u}
\end{pmatrix},
\qquad
B = \begin{pmatrix}\dfrac{C_f L_f}{I_z}\\[2ex] \dfrac{C_f}{m u}\end{pmatrix} \qquad (15)
$$

### What the simulator computes

To follow a car into a spin, the sideslip goes far beyond 10°, so the small-angle assumption no longer holds. The
simulator therefore keeps the sines and cosines. The speed $u$ becomes a state variable, because the car brakes
and accelerates.

The tyre slip angles come directly from the velocity of each axle:

$$
\delta_f = \operatorname{atan2}\left(u\sin\delta + L_f\dot\theta,\ u\cos\delta\right) - \beta,
\qquad
\delta_r = \operatorname{atan2}\left(u\sin\delta - L_r\dot\theta,\ u\cos\delta\right)
$$

The tyre forces are projected into the vehicle frame. The front wheel is turned by $\beta$, and air drag slows the
car ($F_{aero}$, section 6):

$$
F_X = F_{xf}\cos\beta - F_f\sin\beta + F_{xr} - F_{aero},
\qquad
F_Y = F_{xf}\sin\beta + F_f\cos\beta + F_r
$$

$$
M_z = L_f\left(F_f\cos\beta + F_{xf}\sin\beta\right) - L_r F_r
$$

Newton's second law, written in the velocity frame, gives the three equations the simulator integrates:

$$
\boxed{\
\dot u = \frac{F_X\cos\delta + F_Y\sin\delta}{m},
\qquad
\dot\delta = \frac{-F_X\sin\delta + F_Y\cos\delta}{m u} - \dot\theta,
\qquad
\ddot\theta = \frac{M_z}{I_z}
\ }
$$

With $F_X = 0$, the second equation gives back equation (7) of the report:

$$
\dot\delta = \frac{F_r\cos\delta + F_f\cos(\beta+\delta)}{m u} - \dot\theta \qquad (7)
$$

Linearised, these equations give back system (15).

The position is obtained by integrating the velocity in the road frame:

$$
\dot x_G = u\cos(\theta + \delta), \qquad \dot y_G = u\sin(\theta + \delta)
$$

Integration uses an explicit Euler scheme with a 1 ms time step by default. Below 5 km/h, the car follows a
kinematic model (rolling without slip), because the $1/u$ term blows up at standstill.

## 3. Stability in the linear range

This is the analysis of section 4 of the report. The car is stable if both eigenvalues of $A$ have a negative real
part, that is if:

$$
\lambda_1 + \lambda_2 = -\frac{C_f L_f^2 + C_r L_r^2}{u I_z} - \frac{C_f + C_r}{m u} < 0
\qquad (19)
$$

$$
\lambda_1\lambda_2 = \frac{L^2 C_f C_r + m u^2\,(L_r C_r - L_f C_f)}{m u^2 I_z} > 0
\qquad (20)
$$

The sum is always negative. The sign of the product depends on:

$$
\xi_1 = L_r C_r - L_f C_f
$$

- If $\xi_1 > 0$, the car understeers and is always stable in the linear range.
- If $\xi_1 < 0$, the car oversteers and becomes unstable above:

$$
u_{crit} = \sqrt{\frac{L^2 C_f C_r}{m\,(L_f C_f - L_r C_r)}} \qquad (21)
$$

In steady state, the yaw rate obtained for a steering angle $\beta$ is:

$$
\frac{\dot\theta}{\beta} = \frac{u}{L + K u^2},
\qquad
K = \frac{m\,(L_r C_r - L_f C_f)}{C_f C_r L}
$$

$K$ is the understeer gradient. An understeering car ($K > 0$) turns less and less as speed increases. For an
oversteering car ($K < 0$), the denominator goes to zero at $u_{crit}$.

This analysis only holds while the tyres stay in their linear range. A car with $\xi_1 > 0$ can still oversteer if
the rear loses grip under braking or acceleration. The next sections add these effects.

## 4. Tyres

### Lateral force: Fiala model

The report uses a linear tyre, $F = -C\,\delta$, with no limit. A real tyre saturates: its force levels off at
$\mu F_z$. The simulator uses the Fiala brush model, with $x = \tan\delta_i$ and $x_{max} = 3F_{y,max}/C$:

$$
F_y =
\begin{cases}
-C\,x + \dfrac{C^2}{3F_{y,max}}\,|x|\,x - \dfrac{C^3}{27F_{y,max}^2}\,x^3 & \text{if } |x| < x_{max}\\[2ex]
-F_{y,max}\,\operatorname{sign}(x) & \text{otherwise}
\end{cases}
$$

For small angles, the slope is $C$, as in the report. The force then reaches its maximum $F_{y,max}$, which depends
on the road.

### Friction circle

A tyre cannot brake hard and hold the bend at the same time. The total force stays inside a circle of radius
$\mu F_z$:

$$
F_{y,max} = \sqrt{(\mu F_z)^2 - F_x^2}
$$

![Fiala curve and friction circle](docs/figures/02_pneu_fiala_cercle.png)

### Load sensitivity

A more heavily loaded tyre grips slightly less per kilogram. For a wheel with load $F_{z,i}$ and static load
$F_{z0,i}$, the grip is $\mu F_{z,i}\left(1 + e - e\,F_{z,i}/F_{z0,i}\right)$, with $e = 0.15$. The cornering
stiffness follows the axle load: $C = C_0\,(F_z/F_{z0})^{0.7}$.

The two wheels of an axle, loaded $F_z/2 \pm \Delta F$, give together:

$$
\text{capacity} = \mu\left[F_z(1+e) - e\,\frac{F_z^2/2 + 2\,\Delta F^2}{F_{z0}/2}\right]
$$

The lateral transfer $\Delta F$ therefore costs the axle some grip. This is why the axle that takes the most roll
moment lets go first.

## 5. Wheel loads and rollover

**Longitudinal transfer.** Under braking, load moves from the rear to the front:

$$
F_{zf} = F_{z0f} - \frac{m\,a_x h}{L}, \qquad F_{zr} = F_{z0r} + \frac{m\,a_x h}{L}
$$

Braking unloads the rear, which can then let go: this is oversteer under braking.

**Lateral transfer.** In a bend, load moves from the inner wheels to the outer wheels. The share taken by the
front, $r_f$, depends on the anti-roll bars:

$$
\Delta F_f = \frac{m\,|a_y|\,h\,r_f}{v}, \qquad \Delta F_r = \frac{m\,|a_y|\,h\,(1-r_f)}{v}
$$

**Rollover.** The inner wheel of an axle lifts when $\Delta F$ reaches half that axle's load. For the whole car,
that would be at $a_y = g\,v/(2h)$. Here each axle takes its share of the transfer for its share of the weight, so
the least favoured axle lifts first:

$$
a_{y,roll} = \frac{g\,v}{2h}\,\min\left(\frac{F_{z0f}/mg}{r_f},\ \frac{F_{z0r}/mg}{1 - r_f}\right)
$$

The simulator reports a rollover when a wheel stays lifted for at least 0.3 s.

## 6. Braking, engine and driver aids

**Driver.** A controller follows the requested speed $u_c$:

$$
a_{x,d} = \max\big(k_v\,(u_c - u) + \dot u_c,\ -g\big), \qquad k_v = 2\ \text{s}^{-1}
$$

**Engine and air.** The requested force is limited by the torque (the vehicle's maximum acceleration $a_{max}$) and
by the power $P$, with 15 % lost in the drivetrain. The driver makes up for air drag:

$$
F_{aero} = \tfrac12\,\rho\,S C_x\,u^2,
\qquad
F_x = \min\left(m\,a_{x,d} + F_{aero},\ m\,a_{max},\ \frac{0.85\,P}{u}\right)
$$

$F_x$ is split between the axles. Under braking, the split depends on the vehicle (55 to 70 % on the front). Under
acceleration, it depends on the drivetrain: front-wheel drive, rear-wheel drive, or 4x4 at 40/60.

**With the aids (ABS, traction control, ESP).**

- ABS limits braking to 90 % of the front axle's capacity and 60 % of the rear's, to keep some steering at the
  rear.
- Traction control and ESP limit the driving force to leave the tyre the lateral force the bend needs:

$$
F_{x,max} = \sqrt{(0.9\,\text{cap})^2 - F_{y,need}^2}, \qquad
F_{y,need,f} = m\,|a_y|\,\frac{L_r}{L}, \qquad F_{y,need,r} = m\,|a_y|\,\frac{L_f}{L}
$$

**Without the aids.**

| Situation | Longitudinal force | Remaining lateral force |
|---|---|---|
| Locked wheel (braking too hard) | $-0.85\ \text{cap}$ | $0.05\ \text{cap}$ |
| Spinning wheel (accelerating too hard) | $+0.85\ \text{cap}$ | $0.3\ \text{cap}$ |

In both cases, the tyre hardly steers any more. If this happens at the rear, the car spins.

## 7. Expert driver

With the "expert driver" option, the steering is no longer imposed. The driver reacts like a racing driver.

**Countersteering.** The driver keeps the front wheels pointing where the front of the car is going,
$\varphi_f = \operatorname{atan2}(u\sin\delta + L_f\dot\theta,\ u\cos\delta)$, give or take the angle at which the
tyre gives 90 % of its force:

$$
\beta_d = \operatorname{clip}\left(\beta_{input},\ \varphi_f - \alpha_{lim},\ \varphi_f + \alpha_{lim}\right),
\qquad \alpha_{lim} = \arctan\frac{1.6\,F_{y,max}}{C_f}
$$

Steering is limited to ±35° at the wheels. The hands turn at most 40°/s at the wheels, about 720°/s at the
steering wheel.

**Pedal modulation.** The driver eases off the throttle or brake when the sideslip exceeds 10°, and lets go
completely at 20°:

$$
F_x \leftarrow F_x \cdot \operatorname{clip}\left(2 - \frac{|\delta|}{10^\circ},\ 0,\ 1\right)
$$

## 8. Manoeuvres and criteria

Every manoeuvre starts with a bend. The steering rises progressively:

$$
\beta(t) = \beta_0\,\frac{t/4}{\sqrt{1 + (t/4)^2}}
$$

| Manoeuvre | What happens |
|---|---|
| Steady cornering | constant speed and steering |
| Emergency braking in a bend | from 6 s, the driver requests 0.8 g of deceleration |
| Accelerating out of a bend | from 6 s, the driver goes to full throttle; the request rises over 2 s |
| Swerving around an obstacle | from 6 s, the steering doubles |
| Steering wobble | from 5 s, the steering oscillates at 0.5 Hz |
| Constant-speed bend | straight line, with a steering input between 5 and 13 s |

**Understeer or oversteer.** The report compares the slip angles of the two axles:

$$
DA = |\delta_f| - |\delta_r|
$$

If $DA > 0$, the front slips more and the car understeers. If $DA < 0$, the rear slips more and it oversteers. The
verdict uses the mean of $DA$ over the second half of the bend.

**An axle slides** when it uses at least 90 % of its available lateral force for at least 0.3 s.

| Category | Criterion |
|---|---|
| understeer, oversteer | sign of $DA$, no axle slides |
| front slides, rear slides | the axle saturates for at least 0.3 s |
| spin | $\lvert\delta\rvert > 80^\circ$: the car is sideways |
| rollover | an inner wheel stays lifted for at least 0.3 s |

## 9. Vehicles

Masses, dimensions, power and SCx come from the spec sheets. Cornering stiffnesses, inertia and the height of the
centre of gravity are not published by manufacturers. They are estimated from tyre sizes and typical values from
the literature.

| Vehicle | m (kg) | L (m) | weight on front | h (m) | $C_f$ / $C_r$ (kN/rad) | P (kW) | drivetrain | $\xi_1$ | inner wheel lifts at |
|---|---|---|---|---|---|---|---|---|---|
| Quad MF400H (report) | 414 | 1.28 | 55 % | 0.60 | 70 / 63 | 21 | rear-wheel drive | +3,973 | 0.72 g |
| Mercedes S-Class | 2,000 | 3.04 | 52 % | 0.58 | 140 / 150 | 235 | rear-wheel drive | +35,500 | 1.20 g |
| Renault Twingo I | 865 | 2.35 | 62 % | 0.56 | 63 / 46 | 40 | front-wheel drive | +10,749 | 1.20 g |
| VW Beetle 1303 | 950 | 2.42 | 42 % | 0.55 | 55 / 69 | 37 | rear-wheel drive, rear engine | −7,066 | 1.02 g |
| Ford Mustang GT V8 | 1,820 | 2.72 | 53 % | 0.53 | 142 / 145 | 330 | rear-wheel drive | +27,499 | 1.46 g |
| BMW M4 CS (F82) | 1,655 | 2.81 | 52 % | 0.48 | 144 / 152 | 338 | rear-wheel drive | +28,570 | 1.57 g |
| Porsche 911 Carrera (992) | 1,580 | 2.45 | 39 % | 0.47 | 103 / 185 | 283 | rear-wheel drive, rear engine | +22,834 | 1.45 g |
| Dacia Duster 4x4 | 1,400 | 2.67 | 58 % | 0.65 | 104 / 90 | 84 | 4x4 | +22,782 | 1.16 g |
| Renault Master L2H2 (loaded) | 3,500 | 3.68 | 45 % | 0.95 | 185 / 260 | 120 | front-wheel drive | +56,150 | 0.83 g |

Only the Beetle has $\xi_1 < 0$. In the linear range, it becomes unstable above 207 km/h.

**The report's Mercedes.** The report used $C_f = 75{,}000$ N/rad, $C_r = 65{,}000$ N/rad, $I_z = 1{,}750$ kg·m²
and $L = 2.85$ m. With these values $\xi_1 < 0$: the Mercedes would oversteer and be unstable above 154 km/h. A
two-tonne saloon on wide tyres is closer to $C \approx 140{,}000$ N/rad at the front, slightly more at the rear,
and $I_z \approx 4{,}000$ kg·m². With these values it understeers, like every production saloon. The report's
values are still used in section 10 to check equation (21).

## 10. Model verification

### Linear range and critical speed

![Linear range validation](docs/figures/03_validation_lineaire.png)

**Left: steady-state yaw gain for 0.3° of steering.** The dots are simulations, the lines the formula
$u/(L + K u^2)$.

- The gap is below 1 % up to 100 km/h.
- It reaches 4 % at 180 km/h. This is not an error: at 0.2 g the Fiala curve is already starting to bend, which the
  report's linear tyre ignores.
- The gain of the Beetle, which oversteers, rises much faster, as expected.

**Right: eigenvalues of the Mercedes with the report's values.** They are computed on the full model, linearised
numerically around straight-line driving. The largest changes sign at 154 km/h. Equation (21) gives 154.5 km/h.

### Rollover

![Load transfer in steady cornering](docs/figures/09_renversement.png)

In steady cornering, the simulated load transfer matches the formula of section 5 within 1 % for all vehicles.

### Other checks

| Check | Result |
|---|---|
| Emergency braking, 0.8 g requested | 0.78 g, with a 1 ms or a 4 ms time step alike |
| Maximum lateral acceleration | $\mu g$ within a few % on all 4 roads |
| 10 → 100 km/h, Twingo | 13.0 s simulated; the spec sheet gives 14.6 s for 0 to 100 km/h |
| Top speed, Twingo | 159 km/h simulated for 150 km/h claimed |
| Behaviour map compared with individual simulations | same category in 479 cases out of 480 |

## 11. Results

### Paths in a bend

![Paths of five vehicles](docs/figures/04_trajectoires.png)

The same bend, 3° of steering, for five vehicles.

- **On a dry road at 80 km/h.**
  - The Twingo, the M4 CS and the Master understeer and widen their line.
  - The Beetle, with its engine overhanging the rear axle, oversteers and then spins.
  - The quad, light and tall, also spins.
- **On a wet road at 70 km/h.** The Beetle slides at the rear, but does not turn sideways.

### Speed at which grip is lost

![Speed at which each vehicle loses grip](docs/figures/05_vitesse_decrochage.png)

Entry speed above which an axle slides, for a bend at 3° of steering.

- The speed drops roughly as $\sqrt{\mu}$. The available lateral force is proportional to $\mu$, and the centrifugal
  force to $u^2$.
- Almost all vehicles let go at the front: they understeer.
- The Beetle lets go at the rear.
- On a dry road, the quad rolls over before its tyres slide.

### Behaviour maps

![Behaviour maps](docs/figures/06_cartes_comportement.png)

Each map gathers 570 simulations on a dry road: 38 speeds × 15 steering angles.

- **Mercedes, steady cornering.** It understeers everywhere. Beyond the limit, the front slides and the car runs
  wide.
- **Beetle, steady cornering.** It oversteers from low speeds, then spins above 55 to 115 km/h depending on the
  steering.
- **Mercedes, emergency braking in a bend.** Braking shifts load to the front. The unloaded rear lets go: the same
  car spins above 55 to 120 km/h depending on the steering. A car that understeers in the linear range can
  therefore oversteer. This is what the theory of section 3 cannot predict.

### Emergency braking in a bend: the role of ABS

![Mercedes braking in a bend with and without ABS](docs/figures/07_freinage_en_virage.png)

Mercedes at 70 km/h on a wet road ($\mu = 0.7$), braking at 0.8 g from 6 s.

- **With ABS**, the wheels do not lock. The car slows down while keeping its direction.
- **Without ABS**, the wheels lock. The rear tyres no longer steer, and the sideslip grows into a spin within 3 s.

### BMW M4 CS without aids: power oversteer

![M4 CS accelerating out of a bend](docs/figures/08_m4cs_sans_aides.png)

Full throttle out of a bend, at 60 km/h and 4° of steering, on a dry road. All 338 kW go through the rear wheels
alone.

- **With the aids**, traction control cuts the power. The car keeps understeering.
- **Without the aids**, the rear wheels spin at about 7.5 s. The rear lets go and the car spins within one second.
- **With the expert driver**, the driver countersteers up to −30° and lifts off the throttle. The sideslip peaks at
  36° and then comes back: the slide is caught.

## 12. Limits

- **Estimated parameters.** Cornering stiffnesses, inertia and the height of the centre of gravity are estimated.
  The results are orders of magnitude, not measurements.
- **Same grip for all tyres.** On a dry road, all tyres have $\mu = 1$, whereas sports tyres grip more. The powerful
  rear-wheel-drive cars (M4 CS, Mustang, 911) are therefore 30 to 40 % slower than their spec sheet from
  0-100 km/h, because their traction is limited by grip.
- **Bicycle model.** There is no dynamic roll and no suspension: load transfer is instantaneous. There is no
  differential, and both wheels of an axle have the same slip angle.
- **Simplified aids.** The ESP only limits the driving force. It does not brake a single wheel to straighten the
  car.
- **Limited expert driver.** The driver countersteers and modulates the pedals, but does not follow a path.

## 13. Repository layout

| Folder | Contents |
|---|---|
| [`python/`](python/) | Python simulator: model (`vehicule.py`), interface (`app_virage.py`), study of all vehicles (`etude_virage.py`), figures of this document (`figures_rapport.py`) |
| [`docs/figures/`](docs/figures/) | Figures of this document |
| [`rapport/`](rapport/) | Vehicle dynamics report and the "obstacle avoidance strategy" presentation (in French) |
| [`app-finale/`](app-finale/) | Final MATLAB application (`Simu.mlapp`) |
| [`versions-2A/`](versions-2A/) | Successive MATLAB versions written in the second year |

The Python code keeps French identifiers (function and variable names, command-line arguments), consistent with
the report. The interface, comments and outputs are in English.

### Running the simulator

On Windows:

```powershell
cd python
python -m venv .venv
.\.venv\Scripts\pip install numpy matplotlib pillow customtkinter
.\.venv\Scripts\python app_virage.py                 # interface
.\.venv\Scripts\python etude_virage.py --braquage 3  # study of all vehicles
.\.venv\Scripts\python figures_rapport.py            # regenerates the figures of this document
```

The vehicle photos come from Wikimedia Commons, under CC BY or CC BY-SA licences. Their authors are credited in
[`python/README.md`](python/README.md#photo-credits).

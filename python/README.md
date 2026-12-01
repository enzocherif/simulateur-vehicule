# Oversteer / understeer simulator — Python version

The bicycle model of the report `rapport/CR_CHERIF_BERTA_DYNAMIQUE_VEHICULE.pdf` (equations 1 to 21), extended so
that it stays correct when the car loses grip. It does not need a MATLAB licence.

The full report, with the equations and the figures, is the [README at the root of the repository](../README.md).

## Installation

```powershell
cd python
python -m venv .venv
.\.venv\Scripts\pip install numpy matplotlib pillow customtkinter
```

## Usage

```powershell
.\.venv\Scripts\python app_virage.py                               # interface: animated simulation and behaviour map
.\.venv\Scripts\python etude_virage.py                             # sweep over vehicle × road × speed
.\.venv\Scripts\python etude_virage.py --scenario freinage --braquage 8
.\.venv\Scripts\python etude_virage.py --cas mercedes neige 100    # one detailed case (6 plots)
.\.venv\Scripts\python etude_virage.py --scenario acceleration --braquage 4 --cas m4cs sec 60 --sans-aides --expert
.\.venv\Scripts\python figures_rapport.py                          # regenerates the figures of the report
```

The command-line names are the ones used in the code, which is written in French:

| Argument | Values |
|---|---|
| `--scenario` | `virage` (steady cornering), `freinage` (emergency braking in a bend), `acceleration` (accelerating out of a bend), `evitement` (swerving), `guidonnage` (steering wobble), `vitesse_constante` (constant-speed bend) |
| road in `--cas` | `sec` (dry), `mouille` (wet), `neige` (snow), `verglas` (ice) |
| vehicle in `--cas` | `quad`, `mercedes`, `twingo`, `coccinelle`, `mustang`, `m4cs`, `911`, `duster`, `master` |
| `--braquage` | wheel steering angle in degrees |
| `--sans-aides` | turns off ABS, traction control and ESP |
| `--expert` | expert driver who countersteers and modulates the pedals |

Outputs (CSV and PNG) go into `resultats/`.

## The interface

- **Vehicle**: the quad and the Mercedes from the project, plus 7 very different real models:
  - Renault Twingo I (small front-wheel drive);
  - Volkswagen Beetle 1303 (rear engine, oversteers);
  - Ford Mustang GT V8 and BMW M4 CS (powerful rear-wheel drive);
  - Porsche 911 992 (modern rear engine);
  - Dacia Duster 4x4;
  - loaded Renault Master.

  Mass, wheelbase, track, weight distribution, drivetrain and power come from the spec sheets. Cf, Cr, Iz and the
  height of the centre of gravity are not published and are estimated.
- **Edit** opens an editor for mass, weight distribution, wheelbase, centre of gravity height, track, Cf, Cr, roll
  split, brake balance, acceleration, power and driven wheels. It shows the tendency (ξ1) and the rollover threshold
  live.
- **Expert driver** (option): countersteers and eases off the throttle or brake when the car slides. Without it,
  the steering follows the input and the pedals stay pressed.
- **Driver aids** (ABS, traction control, ESP) can be turned off. Without them, hard braking locks the wheels and
  hard acceleration spins the driven wheels.
- **Run** simulates, then animates the car along its path in real time. The animation can be paused or scrubbed
  with the slider.
- **Top bar**: four warning lights (understeer, oversteer, spin, rollover) that follow the animation live and show
  the verdict at the end, plus two gauges showing the grip in use at the front and rear at each instant.
- **5 plots**: path (coloured by understeer or oversteer), speed and steering, grip in use, tyres (operating point on
  the tyre curve), slip-angle difference.
- **Behaviour map**: about 2,300 cases (38 speeds × 15 steering angles × 4 roads) computed in 2 to 5 s, in the
  background.

## What the simulator shows

- In steady cornering, most cars end up **sliding at the front** at the limit. Manufacturers want it that way, and
  load transfer contributes to it.
- The **Beetle** oversteers even in steady cornering: at 3° on a dry road, the rear slides from 70 km/h.
- **Braking in a bend** makes the rear step out: it is unloaded and loses grip. The Mercedes, which understeers in
  steady cornering, oversteers when braking (the rear slides from 74 km/h at 3° on a dry road).
- **Accelerating out of a bend** in a powerful rear-wheel-drive car (M4 CS, Mustang, 911) **without aids** spins the
  rear wheels: the rear lets go (oversteer) and the car spins, from 10 km/h for the M4 CS. With the aids, the same
  manoeuvre stays understeering.
- **Expert driver**: the M4 CS without aids then holds a slide of about 2 s (sideslip up to 36°, 30° of
  countersteer) instead of spinning.
- Without ABS, hard braking locks the front and the car goes straight on.
- On a dry road, the **quad** rolls over before it slides (from 52 km/h at 3° of steering).

## Checks

- Linear range: the steady-state yaw rate matches the report's formula within 1 % up to 100 km/h for all
  9 vehicles. The gap grows to 4 % at 180 km/h, where the Fiala tyre curve is already bending.
- Critical speed: for the report's Mercedes, the eigenvalues of the linearised model change sign between 150 and
  158 km/h; equation (21) gives 154.5 km/h.
- Braking: 0.78 g measured for 0.8 g requested, the same with a 1 ms or a 4 ms time step.
- Maximum lateral acceleration: μ·g within a few percent on all 4 roads.
- Load transfer in steady cornering matches the formula within 1 %; the quad lifts at 0.72 g as predicted.
- The map (batched, single precision, adaptive step) and the single simulation give the same category in 479 cases
  out of 480.

**Known limits.**
- The powerful rear-wheel-drive cars (M4 CS, Mustang, 911) are 30 to 40 % slower than their spec sheet from
  0-100 km/h: on a dry road all tyres have μ = 1, whereas sports tyres grip more.
- The expert driver only countersteers and modulates the pedals: it does not follow a path.
- Cf, Cr, Iz and h are estimated.

## Differences from Simulateur.m

The original MATLAB code had a typo in `Coefficient()`: a21 = ((Cr·Lr − Cf·Lf)/(m·u²))**^-1** instead of **− 1**
(equation 15). The "− 1" comes from the centripetal term. With the inverse, the model diverged from about 40 to
50 km/h. The script also reduced Cf and Cr during the computation (counter `cpt`), which is not in the report.

## Photo credits

Photos from Wikimedia Commons:
- `images/twingo.jpg`: Renault Twingo 1.2 (1993), Rutger van der Maar, CC BY 2.0
- `images/coccinelle.jpg`: VW 1303, Dietmar Rabich, CC BY-SA 4.0
- `images/mustang.jpg`: Ford Mustang GT (2018), Carfanatic2019, CC BY-SA 4.0
- `images/m4cs.jpg`: BMW M4 CS (2018), MrWalkr, CC BY-SA 4.0
- `images/porsche911.jpg`: Porsche 992 Carrera S, Alexander Migl, CC BY-SA 4.0
- `images/duster.jpg`: Dacia Duster 4x4 2018, RicardoKnows, CC BY-SA 4.0
- `images/master.jpg`: Renault Master III, Vauxford, CC BY-SA 4.0

Without an image file, the app draws a top view of the vehicle instead.

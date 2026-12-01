"""Bicycle model of the vehicle: nonlinear tyres, friction circle, load transfer.

Based on the report CR_CHERIF_BERTA_DYNAMIQUE_VEHICULE, sections 2 to 4.
    (1)  dθ/dt = u·tan(β)/L                                  (kinematic, u <= 5 km/h)
    (11) δf = δ + Lf·θ'/u − β        (12) δr = δ − Lr·θ'/u   (small angles)
    (13) Ff = −Cf·δf                 Fr = −Cr·δr             (linear tyres)
    (15) [θ'', δ']ᵀ = A·[θ', δ]ᵀ + B·β
    (21) u_crit = sqrt(L²·Cf·Cr / (m·(Lf·Cf − Lr·Cr)))       if ξ1 = Lr·Cr − Lf·Cf < 0

What this file adds to the report, axle by axle:
  * Tyres (brush model, Fiala): F = −C·α for a small angle, then capped at the available lateral force.
    Linearised, the model gives back exactly (11) to (15).
  * Road grip μ and load sensitivity: a more heavily loaded tyre grips slightly less per newton
    (−15 % of μ for a doubled load). The stiffness C grows as Fz^0.7.
  * Longitudinal load transfer (m·ax·h/L): under braking, the front is loaded and the rear unloaded.
  * Lateral load transfer (m·ay·h/track), split between the axles according to roll stiffness. It reduces the
    grip of the axle that takes it; if the inner wheel lifts, the vehicle may roll over.
  * Friction circle: the braking or driving force Fx uses up grip; sqrt((μ·Fz)² − Fx²) is left for cornering.
    With the driver aids (ABS, traction control), Fx is limited to 90 % of the grip.
    Without aids, braking too hard locks the wheels and accelerating too hard spins the driven wheels:
    in both cases the tyre hardly steers any more.
  * Engine: driving force limited by the maximum acceleration and by the power (F = P / V).
  * Computed (no longer imposed) speed: a controller follows the speed requested by the scenario, within the
    vehicle's acceleration and the available grip. Emergency braking: 0.8 g requested.
  * Equations without the small-angle assumption, to follow the car all the way to a spin:
        m·V'        = Fx·cos δ + Fy·sin δ
        m·V·(δ'+θ') = −Fx·sin δ + Fy·cos δ        (Fx, Fy: sum of the forces in the car's frame)
        Iz·θ''      = Lf·(Fyf·cos β + Fxf·sin β) − Lr·Fyr
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

G = 9.81
ULIM = 5 / 3.6            # below: kinematic model (rolling without slip)
SEUIL_GLISSE = 0.90       # share of the grip in use above which the axle is at the limit
DUREE_GLISSE = 0.3        # minimum duration (s) of a slide or a wheel lift for it to count
SEUIL_TAQ = 80.0          # sideslip (°) beyond which the car is sideways: spin
SENSIBILITE = 0.15        # relative drop of μ per unit of tyre overload
EXPOSANT_C = 0.7          # C ∝ Fz^0.7
MARGE_ABS = 0.9           # ABS (and traction control) limit |Fx| to 90 % of the grip
MARGE_ABS_AR = 0.6        # under braking, the rear is limited to 60 % to keep some steering (brake proportioning)
KV = 2.0                  # gain (1/s) of the driver's speed controller
RENDEMENT = 0.85          # share of the engine power that reaches the wheels
DEMI_RHO = 0.6125         # ρ_air / 2 (kg/m³)
DEC_CONDUCTEUR = 1.0 * G  # maximum braking the driver can request
DEC_URGENCE = 0.8 * G     # braking requested by the "freinage" (braking) scenario
BRAQ_MAX = math.radians(35)        # maximum steering angle of the wheels
VITESSE_MAINS = math.radians(40)   # maximum steering rate at the wheels (720°/s at the steering wheel)
DERIVE_DOSAGE = math.radians(10)   # expert driver: eases off beyond 10° of sideslip (nothing left at 20°)

# --------------------------------------------------------------------------- vehicles

@dataclass(frozen=True)
class Vehicule:
    nom: str
    m: float              # mass (kg)
    Iz: float             # yaw inertia (kg.m²)
    Lf: float             # CoG -> front axle (m)
    Lr: float             # CoG -> rear axle (m)
    Cf: float             # cornering stiffness of the front axle at static load (N/rad)
    Cr: float             # cornering stiffness of the rear axle at static load (N/rad)
    h: float = 0.55       # height of the centre of gravity (m)
    voie: float = 1.55    # track width (m)
    roulis_av: float = 0.55   # share of the lateral load transfer taken by the front axle
    transmission: str = "arriere"   # "avant" (front-wheel drive), "arriere" (rear-wheel drive) or "4x4"
    freinage_av: float = 0.65       # share of the braking on the front axle
    acc_max: float = 3.0  # maximum acceleration at low revs, ignoring grip (m/s²)
    puissance: float = math.inf   # engine power (kW)
    SCx: float = 0.7      # frontal area × drag coefficient (m²)
    largeur: float = 1.8  # for the drawing (m)
    image: str | None = None
    description: str = field(default="", compare=False)

    @property
    def L(self) -> float:
        return self.Lf + self.Lr

    @property
    def xi1(self) -> float:
        """ξ1 = Lr·Cr − Lf·Cf (report §4.2). > 0: always stable; < 0: critical speed."""
        return self.Lr * self.Cr - self.Lf * self.Cf

    @property
    def Fz(self) -> tuple[float, float]:
        """Static load (N) on the front axle and on the rear axle."""
        return self.m * G * self.Lr / self.L, self.m * G * self.Lf / self.L

    @property
    def repartition_av(self) -> float:
        return self.Lr / self.L

    @property
    def ay_renversement(self) -> float:
        """Lateral acceleration (m/s²) at which an inner wheel lifts first.

        For the whole car, g·track / (2·h). But each axle takes its share of the transfer (roulis_av) for its share
        of the weight: the axle whose share of the transfer most exceeds its share of the weight lifts first."""
        rf = self.repartition_av
        k = min(rf / self.roulis_av, (1 - rf) / (1 - self.roulis_av))
        return k * G * self.voie / (2 * self.h)

    def u_crit(self) -> float:
        """Critical speed (m/s) from equation (21) in the linear range, inf if always stable."""
        den = self.m * (self.Lf * self.Cf - self.Lr * self.Cr)
        return math.inf if den <= 0 else math.sqrt(self.L**2 * self.Cf * self.Cr / den)

    def modifier(self, **kw) -> "Vehicule":
        return replace(self, **kw)


# The two vehicles of the project: values from Simulateur.m (h, track… added, orders of magnitude)
QUAD = Vehicule("Quad MF400H", m=414, Iz=176, Lf=0.58, Lr=0.70, Cf=69740, Cr=63460, h=0.60, voie=0.95,
                roulis_av=0.5, transmission="arriere", freinage_av=0.6, acc_max=4.0, puissance=21, SCx=0.9, largeur=1.2,
                image="quadmf400H.png", description="Project vehicle. Narrow track, high centre of gravity.")
# Mercedes: realistic values (wheelbase 3.04 m, Cf and Cr ≈ 15 × the axle load, Iz ≈ 0.22·m·L²).
# The report used Iz=1750, Lf=1.40, Lr=1.45, Cf=75000, Cr=65000, h=0.55 (oversteering, ξ1 < 0).
MERCEDES = Vehicule("Mercedes S-Class", m=2000, Iz=4000, Lf=1.45, Lr=1.59, Cf=140000, Cr=150000, h=0.58,
                    voie=1.60, roulis_av=0.6, transmission="arriere", freinage_av=0.65, acc_max=4.5, puissance=235, SCx=0.74,
                    largeur=1.9, image="mercedesclasseS.jpg",
                    description="Project vehicle. Large, heavy saloon.")
# Real models. From the spec sheets: mass (kerb + driver), wheelbase, track, weight distribution, drivetrain,
# power. Estimated (not published): Cf and Cr (≈ 12 to 17 × the axle load depending on the tyres, the rear a bit
# stiffer for mild understeer), Iz (≈ 0.24 to 0.28 × m·L²), h.
def _modele(nom, m, L, avant, **kw) -> Vehicule:
    """avant = share of the weight on the front axle; Lf and Lr follow from it."""
    return Vehicule(nom, m=m, Lf=L * (1 - avant), Lr=L * avant, **kw)


TWINGO = _modele("Renault Twingo I", 865, 2.347, 0.62, Iz=1150, Cf=63000, Cr=46000, h=0.56, voie=1.34,
                 roulis_av=0.62, transmission="avant", freinage_av=0.70, acc_max=3.0, puissance=40, SCx=0.63, largeur=1.63,
                 image="twingo.jpg", description="1993 city car: light, tall, narrow tyres (145 mm).")
# Oversteers: engine overhanging the rear axle, the same narrow tyres front and rear (the more heavily loaded rear
# lacks stiffness: ξ1 < 0), and a swing-axle rear that takes most of the lateral load transfer.
COCCINELLE = _modele("Volkswagen Beetle 1303", 950, 2.420, 0.42, Iz=1400, Cf=55000, Cr=69000, h=0.55,
                     voie=1.36, roulis_av=0.30, transmission="arriere", freinage_av=0.60, acc_max=2.5,
                     puissance=37, SCx=0.86, largeur=1.59, image="coccinelle.jpg",
                     description="Rear engine, same tyres front and rear: oversteers.")
MUSTANG = _modele("Ford Mustang GT V8", 1820, 2.720, 0.53, Iz=3200, Cf=142000, Cr=145000, h=0.53, voie=1.61,
                  roulis_av=0.55, transmission="arriere", freinage_av=0.64, acc_max=9.0, puissance=330, SCx=0.77,
                  largeur=1.92, image="mustang.jpg",
                  description="Rear-wheel-drive muscle car, 450 hp V8, nose-heavy.")
M4CS = _modele("BMW M4 CS (F82)", 1655, 2.812, 0.52, Iz=3100, Cf=143500, Cr=152000, h=0.48, voie=1.59,
               roulis_av=0.55, transmission="arriere", freinage_av=0.64, acc_max=9.5, puissance=338, SCx=0.69,
               largeur=1.87, image="m4cs.jpg",
               description="460 hp rear-wheel-drive sports car, Cup 2 tyres. Turn the aids off to make it slide.")
P911 = _modele("Porsche 911 Carrera (992)", 1580, 2.450, 0.39, Iz=2500, Cf=103000, Cr=185000, h=0.47,
               voie=1.57, roulis_av=0.45, transmission="arriere", freinage_av=0.55, acc_max=9.0, puissance=283, SCx=0.58,
               largeur=1.85, image="porsche911.jpg",
               description="Modern rear engine: wide rear tyres, set up to stay understeering.")
DUSTER = _modele("Dacia Duster 4x4", 1400, 2.674, 0.58, Iz=2500, Cf=104000, Cr=90000, h=0.65, voie=1.56,
                 roulis_av=0.60, transmission="4x4", freinage_av=0.68, acc_max=3.5, puissance=84, SCx=0.96, largeur=1.80,
                 image="duster.jpg", description="Compact four-wheel-drive SUV, high ground clearance.")
MASTER = _modele("Renault Master L2H2 (loaded)", 3500, 3.682, 0.45, Iz=12000, Cf=185000, Cr=260000, h=0.95,
                 voie=1.75, roulis_av=0.50, transmission="avant", freinage_av=0.60, acc_max=2.0, puissance=120, SCx=1.55,
                 largeur=2.07, image="master.jpg",
                 description="Front-wheel-drive van at full load (3.5 t), load over the rear.")
VEHICULES = {"quad": QUAD, "mercedes": MERCEDES, "twingo": TWINGO, "coccinelle": COCCINELLE, "mustang": MUSTANG,
             "m4cs": M4CS, "911": P911, "duster": DUSTER, "master": MASTER}

ROUTES = {"sec": 1.0, "mouille": 0.7, "neige": 0.3, "verglas": 0.1}   # grip coefficient μ (dry, wet, snow, ice)

SCENARIOS = ("virage", "freinage", "acceleration", "evitement", "guidonnage", "vitesse_constante")


def force_pneu(alpha, C, Fmax):
    """Lateral force (N) of the brush model (Fiala) for a slip angle alpha (rad).

    Slope −C at the origin (like F = −C·α), then capped at −Fmax·sign(α) once |tan α| >= 3·Fmax/C.
    """
    lim = 3 * Fmax / C
    x = np.clip(np.tan(alpha), -lim, lim)
    return -C * x + C**2 / (3 * Fmax) * np.abs(x) * x - C**3 / (27 * Fmax**2) * x**3

# --------------------------------------------------------------------------- driver inputs

def _rampe(t: np.ndarray, tc: float) -> np.ndarray:
    """Progressive ramp x/sqrt(1+x²), x = t/tc (§5.1.4)."""
    x = t / tc
    return x / np.sqrt(1 + x**2)


def consignes(scenario: str, vitesse_kmh: float, braquage_deg: float, t: np.ndarray, dt: float = 0.0,
              tc_beta: float = 4.0) -> tuple[np.ndarray, np.ndarray]:
    """Requested speed (m/s) and steering β(t) (rad). The car arrives at the requested entry speed."""
    u0 = vitesse_kmh / 3.6
    b0 = math.radians(braquage_deg)
    u = np.full(len(t), u0)
    beta = b0 * _rampe(t, tc_beta)
    if scenario == "virage":
        pass
    elif scenario == "freinage":                     # emergency braking in the bend from 6 s
        u = np.maximum(u0 - DEC_URGENCE * np.maximum(t - 6, 0), 0)
    elif scenario == "acceleration":                 # accelerates out of the bend from 6 s:
        tau = np.maximum(t - 6, 0)                   # request rising to full throttle (1 g) in 2 s
        u = u0 + G * np.where(tau < 2, tau**3 / 12, 2 / 3 + (tau - 2))
    elif scenario == "evitement":
        beta[t >= 6] *= 2                            # steering doubled from 6 s
    elif scenario == "guidonnage":
        beta = beta + np.where(t >= 5, 0.1 * np.sin(2 * math.pi * 0.5 * t), 0.0)
    elif scenario == "vitesse_constante":
        beta = np.zeros(len(t))
        m = (t >= 5) & (t <= 13)
        beta[m] = b0 * _rampe(t[m] - 5, 2.0)
    else:
        raise ValueError(f"unknown scenario: {scenario} (choices: {SCENARIOS})")
    return u, beta

# --------------------------------------------------------------------------- equations

class _Tableaux:
    """Operations on numpy arrays (several simulations at once)."""
    cos, sin, tan, atan2, sqrt, abs = np.cos, np.sin, np.tan, np.arctan2, np.sqrt, np.abs
    where, maximum, minimum = np.where, np.maximum, np.minimum


class _Scalaires:
    """Same operations on plain numbers: a single simulation runs much faster."""
    cos, sin, tan, atan2, sqrt, abs = math.cos, math.sin, math.tan, math.atan2, math.sqrt, abs
    maximum, minimum = max, min

    @staticmethod
    def where(c, a, b):
        return a if c else b


def _pas(M, P: dict, mu: float, abs_actif: bool, x: dict, uc, duc, b) -> dict:
    """Computes the forces for state x and returns the useful quantities and the derivatives.

    M: _Tableaux or _Scalaires; P: vehicle constants; x: V, r, d (sideslip), ax, ay (previous step).
    """
    V, r, d = x["V"], x["r"], x["d"]
    m, h, L, Lf, Lr = P["m"], P["h"], P["L"], P["Lf"], P["Lr"]
    Fz0f, Fz0r = P["Fz0f"], P["Fz0r"]

    # loads: static + longitudinal transfer (ax); lateral transfer (ay) split according to roll stiffness
    dFx = m * x["ax"] * h / L
    Fzf = M.maximum(Fz0f - dFx, 0.05 * Fz0f)
    Fzr = M.maximum(Fz0r + dFx, 0.05 * Fz0r)
    roulis = M.abs(m * x["ay"] * h)
    dyf = M.minimum(roulis * P["roulis_av"] / P["voie"], Fzf / 2)
    dyr = M.minimum(roulis * (1 - P["roulis_av"]) / P["voie"], Fzr / 2)
    decolle = M.maximum(dyf / (Fzf / 2), dyr / (Fzr / 2))          # 1: the inner wheel lifts

    # axle grip (two wheels, load sensitivity) and cornering stiffness
    e = SENSIBILITE
    capf = M.maximum(mu * (Fzf * (1 + e) - e * (Fzf * Fzf / 2 + 2 * dyf * dyf) / (Fz0f / 2)), 0.02 * mu * Fzf)
    capr = M.maximum(mu * (Fzr * (1 + e) - e * (Fzr * Fzr / 2 + 2 * dyr * dyr) / (Fz0r / 2)), 0.02 * mu * Fzr)
    Cf = P["Cf"] * (Fzf / Fz0f) ** EXPOSANT_C
    Cr = P["Cr"] * (Fzr / Fz0r) ** EXPOSANT_C

    # driver: wanted acceleration, making up for air drag. The engine limits the driving force:
    # torque at low revs (acc_max), then power (F = efficiency × P / V).
    Faero = DEMI_RHO * P["SCx"] * V * V
    axd = M.maximum(KV * (uc - V) + duc, -DEC_CONDUCTEUR)
    Fx = M.minimum(m * axd + Faero, M.minimum(m * P["acc_max"], RENDEMENT * P["puissance"] / M.maximum(V, 1.0)))
    if P["contre"]:   # the expert driver eases off the throttle or brake when the car slides too much
        Fx = Fx * M.minimum(M.maximum(2.0 - M.abs(d) / DERIVE_DOSAGE, 0.0), 1.0)
    axd = (Fx - Faero) / m       # acceleration obtained if the tyres keep up (kinematic model)
    Fxf_d = M.where(Fx >= 0, Fx * P["traction_av"], Fx * P["freinage_av"])
    Fxr_d = Fx - Fxf_d
    # friction circle. Aids: ABS and traction control keep |Fx| below the limit. Without aids: wheels lock under
    # braking, driven wheels spin under acceleration; the tyre slides and hardly steers any more.
    bloque_f = (Fxf_d < -capf) & (not abs_actif)
    bloque_r = (Fxr_d < -capr) & (not abs_actif)
    patine_f = (Fxf_d > capf) & (not abs_actif)
    patine_r = (Fxr_d > capr) & (not abs_actif)
    if abs_actif:   # traction control + ESP: cut the power to keep the grip the bend needs
        fyf, fyr = m * M.abs(x["ay"]) * Lr / L, m * M.abs(x["ay"]) * Lf / L
        tracf = M.sqrt(M.maximum((MARGE_ABS * capf) ** 2 - fyf * fyf, (0.15 * capf) ** 2))
        tracr = M.sqrt(M.maximum((MARGE_ABS * capr) ** 2 - fyr * fyr, (0.15 * capr) ** 2))
    else:
        tracf, tracr = capf, capr
    Fxf = M.where(bloque_f, -0.85 * capf, M.where(patine_f, 0.85 * capf,
                                                   M.minimum(M.maximum(Fxf_d, -MARGE_ABS * capf), tracf)))
    Fxr = M.where(bloque_r, -0.85 * capr, M.where(patine_r, 0.85 * capr,
                                                   M.minimum(M.maximum(Fxr_d, -MARGE_ABS_AR * capr), tracr)))
    Fyf_max = M.where(bloque_f | patine_f, M.where(patine_f, 0.3, 0.05) * capf,
                      M.sqrt(M.maximum(capf * capf - Fxf * Fxf, (0.05 * capf) ** 2)))
    Fyr_max = M.where(bloque_r | patine_r, M.where(patine_r, 0.3, 0.05) * capr,
                      M.sqrt(M.maximum(capr * capr - Fxr * Fxr, (0.05 * capr) ** 2)))

    # slip angles (no small-angle assumption), brought back into ]−90°, 90°]
    Vd = M.maximum(V, ULIM)
    vx, vy = Vd * M.cos(d), Vd * M.sin(d)
    if P["contre"]:
        # countersteering driver: keeps the front wheels pointing where the front of the car is going, give or take
        # the slip angle at which the tyre gives 90 % of its force. When the rear steps out, the front heads
        # outwards and the wheels follow it. The driver's hands have a limited speed.
        phi = M.atan2(vy + Lf * r, vx)
        lim = M.atan2(1.6 * Fyf_max, Cf)
        bd = M.minimum(M.maximum(M.minimum(M.maximum(b, phi - lim), phi + lim), -BRAQ_MAX), BRAQ_MAX)
        pas_b = VITESSE_MAINS * P["dt"]
        b = x["b"] + M.minimum(M.maximum(bd - x["b"], -pas_b), pas_b)
    af = M.atan2(vy + Lf * r, vx)
    af = M.where(af > math.pi / 2, af - math.pi, M.where(af < -math.pi / 2, af + math.pi, af)) - b
    ar = M.atan2(vy - Lr * r, vx)
    ar = M.where(ar > math.pi / 2, ar - math.pi, M.where(ar < -math.pi / 2, ar + math.pi, ar))

    # lateral forces (Fiala, cap = remaining grip)
    xf = M.minimum(M.maximum(M.tan(af), -3 * Fyf_max / Cf), 3 * Fyf_max / Cf)
    Fyf = -Cf * xf + Cf * Cf / (3 * Fyf_max) * M.abs(xf) * xf - Cf ** 3 / (27 * Fyf_max * Fyf_max) * xf ** 3
    xr = M.minimum(M.maximum(M.tan(ar), -3 * Fyr_max / Cr), 3 * Fyr_max / Cr)
    Fyr = -Cr * xr + Cr * Cr / (3 * Fyr_max) * M.abs(xr) * xr - Cr ** 3 / (27 * Fyr_max * Fyr_max) * xr ** 3

    dyn = V > ULIM
    Fyf = M.where(dyn, Fyf, 0.0)
    Fyr = M.where(dyn, Fyr, 0.0)
    cb, sb = M.cos(b), M.sin(b)
    FX = Fxf * cb - Fyf * sb + Fxr - Faero
    FY = Fxf * sb + Fyf * cb + Fyr
    Mz = Lf * (Fyf * cb + Fxf * sb) - Lr * Fyr
    cd, sd = M.cos(d), M.sin(d)
    return {
        "dyn": dyn, "Vp": M.where(dyn, (FX * cd + FY * sd) / m, axd),
        "dp": (-FX * sd + FY * cd) / (m * Vd) - r, "rp": Mz / P["Iz"],
        "ax": M.where(dyn, FX / m, axd), "ay": M.where(dyn, FY / m, V * V * M.tan(b) / L),
        "af": M.where(V > 0, af, 0.0), "ar": M.where(V > 0, ar, 0.0), "Ff": Fyf, "Fr": Fyr, "Fxf": Fxf, "Fxr": Fxr,
        "util_f": M.sqrt(Fxf * Fxf + Fyf * Fyf) / capf, "util_r": M.sqrt(Fxr * Fxr + Fyr * Fyr) / capr,
        "sat_f": M.abs(Fyf) / Fyf_max, "sat_r": M.abs(Fyr) / Fyr_max,
        "Fyf_max": Fyf_max, "Fyr_max": Fyr_max, "Cf_eff": Cf, "Cr_eff": Cr, "Fzf": Fzf, "Fzr": Fzr,
        "decolle": decolle, "bloque": M.where(bloque_f, 1.0, 0.0) + M.where(bloque_r, 2.0, 0.0),
        "patine": M.where(patine_f, 1.0, 0.0) + M.where(patine_r, 2.0, 0.0), "b": b,
    }


def _constantes(veh: Vehicule) -> dict:
    Fz0f, Fz0r = veh.Fz
    return {"m": veh.m, "Iz": veh.Iz, "h": veh.h, "L": veh.L, "Lf": veh.Lf, "Lr": veh.Lr, "Cf": veh.Cf,
            "Cr": veh.Cr, "Fz0f": Fz0f, "Fz0r": Fz0r, "roulis_av": veh.roulis_av, "voie": veh.voie,
            "freinage_av": veh.freinage_av, "acc_max": veh.acc_max, "puissance": veh.puissance * 1000,
            "SCx": veh.SCx,
            "traction_av": {"avant": 1.0, "arriere": 0.0, "4x4": 0.4}[veh.transmission]}


SORTIES = ("V", "r", "theta", "d", "af", "ar", "Ff", "Fr", "Fxf", "Fxr", "util_f", "util_r", "sat_f", "sat_r",
           "Fyf_max",
           "Fyr_max", "Cf_eff", "Cr_eff", "Fzf", "Fzr", "decolle", "bloque", "patine", "b", "ax", "ay", "Bx", "By")
ANALYSE = ("V", "d", "af", "ar", "util_f", "util_r", "sat_f", "sat_r", "decolle")


def _integrer(veh: Vehicule, mu, uc: np.ndarray, beta: np.ndarray, dt: float, abs_actif: bool = True,
              garder=SORTIES, contre: bool = False) -> dict[str, np.ndarray]:
    """Explicit Euler. uc and beta of shape (n,): one simulation (scalar computation);
    of shape (n, N): N simulations at once (vectorised). Angles in rad."""
    vect = uc.ndim == 2
    M = _Tableaux if vect else _Scalaires
    if vect:                                  # single precision: twice as fast for the maps
        uc, beta = uc.astype(np.float32), beta.astype(np.float32)
    P = _constantes(veh)
    P.update(contre=contre, dt=dt)
    n = uc.shape[0]
    duc = np.gradient(uc, dt, axis=0) if n > 1 else np.zeros_like(uc)
    forme = uc.shape
    o = {k: np.zeros(forme, np.float64 if not vect else np.float32) for k in garder}
    conv = (lambda a: a) if vect else float
    x = {"V": conv(uc[0]), "r": conv(uc[0] * 0.0), "d": conv(veh.Lr / veh.L * beta[0]),
         "ax": conv(uc[0] * 0.0), "ay": conv(uc[0] * 0.0), "b": conv(beta[0])}
    th = Bx = By = conv(uc[0] * 0.0)
    sorties_pas = [k for k in garder if k not in ("V", "r", "theta", "d", "Bx", "By")]
    pos = "Bx" in garder
    for i in range(n):
        ui, bi, dui = conv(uc[i]), conv(beta[i]), conv(duc[i])
        s = _pas(M, P, mu, abs_actif, x, ui, dui, bi)
        o_i = {"V": x["V"], "r": x["r"], "theta": th, "d": x["d"]}
        for k in garder:
            o[k][i] = o_i[k] if k in o_i else (s[k] if k in s else 0.0)
        if pos:
            o["Bx"][i], o["By"][i] = Bx, By
            c, sn = M.cos(th), M.sin(th)
            vx, vry = x["V"] * M.cos(x["d"]), x["V"] * M.sin(x["d"]) - veh.Lr * x["r"]
            Bx = Bx + dt * (vx * c - vry * sn)
            By = By + dt * (vx * sn + vry * c)
        V1 = M.maximum(x["V"] + dt * s["Vp"], 0.0)
        dyn = s["dyn"]
        x = {"V": V1,
             "r": M.where(dyn, x["r"] + dt * s["rp"], V1 * M.tan(s["b"]) / veh.L),
             "d": M.where(dyn, x["d"] + dt * s["dp"], veh.Lr / veh.L * s["b"]),
             "ax": s["ax"], "ay": s["ay"], "b": s["b"]}
        th = th + dt * x["r"]
    del sorties_pas
    return o


def simuler(veh: Vehicule, route: str = "sec", scenario: str = "virage", vitesse_kmh: float = 60,
            braquage_deg: float = 5, dt: float = 1e-3, tf: float = 10.0, abs_actif: bool = True,
            contre_braquage: bool = False) -> dict:
    """One complete simulation. Angles in degrees, speed in km/h, forces in N."""
    t = np.arange(0, tf + dt / 2, dt)
    uc, beta = consignes(scenario, vitesse_kmh, braquage_deg, t)
    o = _integrer(veh, ROUTES[route], uc, beta, dt, abs_actif, contre=contre_braquage)
    res = {"t": t, "u_kmh": o["V"] * 3.6, "u_consigne_kmh": uc * 3.6, "beta_deg": np.degrees(o["b"]),
           "beta_consigne_deg": np.degrees(beta),
           "thetap": np.degrees(o["r"]), "theta": np.degrees(o["theta"]), "delta": np.degrees(o["d"]),
           "delta_f": np.degrees(o["af"]), "delta_r": np.degrees(o["ar"]),
           "DA": np.degrees(np.abs(o["af"]) - np.abs(o["ar"])), "ax_g": o["ax"] / G, "ay_g": o["ay"] / G}
    for k in ("Ff", "Fr", "Fxf", "Fxr", "util_f", "util_r", "sat_f", "sat_r", "Fyf_max", "Fyr_max", "Cf_eff", "Cr_eff", "Fzf",
              "Fzr", "decolle", "bloque", "patine", "Bx", "By"):
        res[k] = o[k]
    c, s = np.cos(o["theta"]), np.sin(o["theta"])
    res["Gx"], res["Gy"] = o["Bx"] + veh.Lr * c, o["By"] + veh.Lr * s
    res["Ax"], res["Ay"] = o["Bx"] + veh.L * c, o["By"] + veh.L * s
    tq = np.flatnonzero(np.abs(res["delta"]) > 90)
    if tq.size:                              # spin: beyond this point the model no longer makes sense
        for k, v in res.items():
            if k not in ("t", "u_consigne_kmh", "beta_deg", "beta_consigne_deg"):
                v[tq[0]:] = np.nan
    res["mu"] = ROUTES[route]
    return res

# --------------------------------------------------------------------------- analysis

def _phase_virage(u_kmh: np.ndarray, beta_deg: np.ndarray) -> np.ndarray:
    """Indices where the car is moving (u > 5 km/h) and steering (|β| >= 20 % of the max)."""
    b = np.abs(beta_deg)
    bmax = np.nanmax(b) if b.size else 0.0
    if not bmax > 0:
        return np.array([], dtype=int)
    return np.flatnonzero((np.nan_to_num(u_kmh) > 5) & (b >= 0.2 * bmax))


def _debut(ok: np.ndarray, k: int) -> float:
    """Index of the start of the first run of at least k consecutive steps where ok is true, inf otherwise."""
    if ok.size < k:
        return math.inf
    i = np.flatnonzero(np.convolve(ok.astype(float), np.ones(k), "valid") >= k - 0.5)
    return float(i[0]) if i.size else math.inf


def analyser(res: dict) -> dict:
    """Diagnosis of a simulation (angles in degrees).

    verdict   : SOUS-VIRAGE (understeer) / SURVIRAGE (oversteer) (sign of the mean DA over the 2nd half of the bend),
                INSTABLE (|δ| > 80°, car sideways: spin) or NEUTRE (neutral)
    glisse    : "avant" (front), "arriere" (rear) or None: first axle whose lateral force reaches 90 % of what
                the tyre can still give (after braking or traction, friction circle)
    categorie : sous (understeer), sous_limite (front slides), sur (oversteer), sur_limite (rear slides),
                renversement (rollover: inner wheels lifted), tete_a_queue (spin), neutre (neutral)
    """
    actif = _phase_virage(res["u_kmh"], res.get("beta_consigne_deg", res["beta_deg"]))
    t = res["t"]
    k = max(1, int(round(DUREE_GLISSE / (t[1] - t[0]))))
    delta = np.asarray(res["delta"], float)
    uf = np.asarray(res["util_f"], float)[actif]
    ur = np.asarray(res["util_r"], float)[actif]
    sortie = {"util_f": float(np.nanmax(uf)) if np.any(np.isfinite(uf)) else 0.0,
              "util_r": float(np.nanmax(ur)) if np.any(np.isfinite(ur)) else 0.0,
              "bloque": bool(np.nanmax(res["bloque"]) > 0) if "bloque" in res else False,
              "patine": bool(np.nanmax(res["patine"]) > 0) if "patine" in res else False}

    if np.any(np.isnan(delta)) or np.nanmax(np.abs(delta)) > SEUIL_TAQ:   # NaN: computation stopped at 90°
        v = "INSTABLE"
    else:
        da = float(np.mean(np.asarray(res["DA"], float)[actif[actif.size // 2:]])) if actif.size else math.nan
        v = "NEUTRE" if not np.isfinite(da) or abs(da) < 1e-9 else ("SOUS-VIRAGE" if da > 0 else "SURVIRAGE")

    sf = np.asarray(res.get("sat_f", res["util_f"]), float)[actif]
    sr = np.asarray(res.get("sat_r", res["util_r"]), float)[actif]
    tf_, tr_ = _debut(sf >= SEUIL_GLISSE, k), _debut(sr >= SEUIL_GLISSE, k)
    if tf_ == tr_ == math.inf:
        glisse = None
    elif abs(tr_ - tf_) < k:                 # both axles let go together: DA decides
        glisse = "arriere" if v == "SURVIRAGE" else "avant"
    else:
        glisse = "arriere" if tr_ < tf_ else "avant"
    renverse = _debut(np.nan_to_num(np.asarray(res["decolle"], float)) >= 0.999, k) < math.inf

    if v == "INSTABLE":
        cat = "tete_a_queue"
    elif renverse:
        cat = "renversement"
    elif glisse == "arriere":
        cat = "sur_limite"
    elif glisse == "avant":
        cat = "sous_limite"
    else:
        cat = {"SOUS-VIRAGE": "sous", "SURVIRAGE": "sur", "NEUTRE": "neutre"}[v]
    # spin: did the rear let go just before (oversteer)? Look at the last second.
    fin_survirage = False
    if cat == "tete_a_queue":
        ok = np.flatnonzero(np.isfinite(delta) & (np.abs(np.nan_to_num(delta)) <= SEUIL_TAQ))
        if ok.size:
            fen = slice(max(0, ok[-1] - int(round(1.0 / (t[1] - t[0])))), ok[-1] + 1)
            fin_survirage = bool(np.nanmean(np.asarray(res["DA"], float)[fen]) < 0)
    sortie.update(verdict=v, glisse=glisse, categorie=cat, fin_survirage=fin_survirage)
    return sortie


def verdict(res: dict) -> str:
    """SOUS-VIRAGE (understeer), SURVIRAGE (oversteer), INSTABLE (spin) or NEUTRE (neutral)."""
    return analyser(res)["verdict"]


def da_virage(res: dict) -> float:
    """Mean DA (°) over the second half of the cornering phase."""
    actif = _phase_virage(res["u_kmh"], res["beta_deg"])
    return float(np.mean(res["DA"][actif[actif.size // 2:]])) if actif.size else float("nan")

# --------------------------------------------------------------------------- maps and thresholds

CATEGORIES = ("sous", "sous_limite", "sur", "sur_limite", "renversement", "tete_a_queue", "neutre")
PART = ("sous_limite", "sur_limite", "renversement", "tete_a_queue")   # the car "lets go"


def pas_conseille(veh: Vehicule, vmin_kmh: float, dt_max: float = 1e-2) -> float:
    """Time step such that dt·|λ| <= 0.5 for the fastest dynamics (at the lowest speed)."""
    u = max(vmin_kmh / 3.6, 2 * ULIM)
    lam = max((veh.Cf * veh.Lf**2 + veh.Cr * veh.Lr**2) / (u * veh.Iz), (veh.Cf + veh.Cr) / (veh.m * u))
    return min(dt_max, 0.5 / lam)


def carte(veh: Vehicule, routes, scenario: str, vitesses, braquages, dt: float | None = None,
          tf: float = 10.0, abs_actif: bool = True, contre_braquage: bool = False) -> dict[str, np.ndarray]:
    """Behaviour category for each (road, steering, speed), all simulated in one batch.

    Returns {road: array (len(braquages), len(vitesses)) of categories}.
    """
    dt = dt or pas_conseille(veh, float(np.min(vitesses)))
    vitesses = np.asarray(vitesses, float)
    braquages = np.asarray(braquages, float)
    t = np.arange(0, tf + dt / 2, dt)
    nb, nv = len(braquages), len(vitesses)
    paires = [(b, v) for b in braquages for v in vitesses]          # columns: b0v0 b0v1 … b1v0 …
    uc = np.stack([consignes(scenario, v, 0.0, t)[0] for b, v in paires], axis=1)
    beta = np.repeat(np.stack([consignes(scenario, 1.0, b, t)[1] for b in braquages], axis=1), nv, axis=1)
    routes = list(routes)
    nr, nc = len(routes), nb * nv
    # all roads in a single batch: μ differs by column
    mu = np.repeat(np.array([ROUTES[r] for r in routes], np.float32), nc)
    o = _integrer(veh, mu, np.tile(uc, (1, nr)), np.tile(beta, (1, nr)), dt, abs_actif, garder=ANALYSE,
                  contre=contre_braquage)
    beta_deg = np.degrees(beta)
    sortie = {}
    for ir, route in enumerate(routes):
        cats = np.empty(nc, dtype=object)
        for j in range(nc):
            jj = ir * nc + j
            d = np.degrees(o["d"][:, jj].astype(float))
            tq = np.flatnonzero(np.abs(d) > 90)
            if tq.size:
                d[tq[0]:] = np.nan
            res = {"delta": d, "DA": np.degrees(np.abs(o["af"][:, jj]) - np.abs(o["ar"][:, jj])),
                   "util_f": o["util_f"][:, jj], "util_r": o["util_r"][:, jj], "decolle": o["decolle"][:, jj],
                   "sat_f": o["sat_f"][:, jj], "sat_r": o["sat_r"][:, jj],
                   "u_kmh": o["V"][:, jj] * 3.6, "beta_deg": beta_deg[:, j], "t": t}
            cats[j] = analyser(res)["categorie"]
        sortie[route] = cats.reshape(nb, nv)
    return sortie


def seuils(veh: Vehicule, route: str, scenario: str, braquage_deg: float, vmax: float = 200,
           pas: float = 2.0, **kw) -> dict:
    """First entry speed (km/h) at which the car lets go (an axle slides, rollover or spin) for a given
    steering angle. NaN if that does not happen up to vmax."""
    v = np.arange(max(pas, 10.0), vmax + pas / 2, pas)
    cats = carte(veh, [route], scenario, v, [abs(braquage_deg) or 0.5], **kw)[route][0]
    part = np.isin(cats, PART)
    i = np.flatnonzero(part)
    tq = np.flatnonzero(cats == "tete_a_queue")
    return {"part": float(v[i[0]]) if i.size else math.nan, "comment": cats[i[0]] if i.size else None,
            "tete_a_queue": float(v[tq[0]]) if tq.size else math.nan}

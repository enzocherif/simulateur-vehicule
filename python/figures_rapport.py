"""Figures of the report (README at the root of the repository).

    python figures_rapport.py                    # writes the PNGs into ../docs/figures/
    python figures_rapport.py cas_m4 cartes      # only some of them

All figures are recomputed with the model in vehicule.py: if the model changes, run this script again.
"""
from __future__ import annotations

import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap
from matplotlib.patches import Arc, FancyArrowPatch, Patch, Polygon, Rectangle

import vehicule as V
from vehicule import (CATEGORIES, COCCINELLE, M4CS, MERCEDES, QUAD, ROUTES, VEHICULES, analyser, carte,
                      force_pneu, seuils, simuler)

SORTIE = Path(__file__).resolve().parent.parent / "docs" / "figures"
SOUS, SUR, QUEUE, RENV, GRIS = "#2F6FDE", "#D8434B", "#E39A17", "#B0479A", "#8A9099"
AVANT, ARRIERE, SABLE = "#1E9E8F", "#8E5BC9", "#C99A2E"
COUL_ROUTE = {"sec": "#30343A", "mouille": AVANT, "neige": ARRIERE, "verglas": SABLE}
COUL_CAT = {"sous": "#9DBCF0", "sous_limite": SOUS, "sur": "#F0A3A7", "sur_limite": SUR, "renversement": RENV,
            "tete_a_queue": QUEUE, "neutre": "#D5D8DC"}
NOM_CAT = {"sous": "understeer", "sous_limite": "front slides", "sur": "oversteer", "sur_limite": "rear slides",
           "renversement": "rollover", "tete_a_queue": "spin", "neutre": "no cornering"}
ROUTE_EN = {"sec": "dry", "mouille": "wet", "neige": "snow", "verglas": "ice"}
MERCEDES_RAPPORT = MERCEDES.modifier(nom="Mercedes (report values)", Iz=1750, Lf=1.40, Lr=1.45, Cf=75000,
                                     Cr=65000, h=0.55)

plt.rcParams.update({
    "figure.facecolor": "white", "axes.facecolor": "white", "savefig.facecolor": "white", "font.size": 10,
    "axes.grid": True, "grid.color": "#E3E5E8", "grid.linewidth": 0.7, "axes.edgecolor": "#9AA0A6",
    "axes.spines.top": False, "axes.spines.right": False, "axes.titlesize": 11, "axes.titlelocation": "left",
    "legend.frameon": False, "legend.fontsize": 9, "lines.linewidth": 1.8, "axes.unicode_minus": False,
})


def enregistrer(fig, nom: str) -> None:
    SORTIE.mkdir(parents=True, exist_ok=True)
    fig.savefig(SORTIE / nom, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print("  ", nom)


# ---------------------------------------------------------------------------------------------- 1. diagram
def schema() -> None:
    """Bicycle model seen from above, with the report's notation."""
    fig, ax = plt.subplots(figsize=(9, 4.6))
    ax.set_aspect("equal"); ax.axis("off")
    Lf, Lr = 1.4, 1.6
    ax.add_patch(Rectangle((-Lr - 0.55, -0.55), Lf + Lr + 1.15, 1.1, fc="#F2F3F5", ec="#9AA0A6", lw=1.2, zorder=0))
    ax.plot([-Lr, Lf], [0, 0], color="#30343A", lw=2.5)
    beta = math.radians(18)

    def roue(x, ang, coul):
        c, s = math.cos(ang), math.sin(ang)
        pts = [(x + dx * c - dy * s, dy * c + dx * s) for dx, dy in ((-0.35, -0.11), (0.35, -0.11), (0.35, 0.11), (-0.35, 0.11))]
        ax.add_patch(Polygon(pts, closed=True, fc=coul, ec="#30343A", lw=1.2, zorder=3))
    roue(Lf, beta, AVANT); roue(-Lr, 0, ARRIERE)
    ax.plot(0, 0, "o", ms=10, mfc=QUEUE, mec="#30343A", zorder=4)
    ax.text(0.05, -0.32, "G", fontsize=12, weight="bold")
    ax.text(Lf + 0.05, -0.42, "A", fontsize=12, weight="bold"); ax.text(-Lr - 0.05, -0.42, "B", fontsize=12, weight="bold")
    # dimensions
    for x0, x1, t in ((-Lr, 0, "$L_r$"), (0, Lf, "$L_f$")):
        ax.annotate("", (x0, -0.85), (x1, -0.85), arrowprops=dict(arrowstyle="<->", color="#5F6368"))
        ax.text((x0 + x1) / 2, -1.05, t, ha="center", fontsize=12)
    # vehicle axis and velocities
    ax.plot([Lf, Lf + 1.6], [0, 0], color="#9AA0A6", ls="--", lw=1)
    ax.plot([0, 1.7], [0, 0], color="#9AA0A6", ls="--", lw=1)
    d = math.radians(-9)
    ax.add_patch(FancyArrowPatch((0, 0), (1.6 * math.cos(d), 1.6 * math.sin(d)), arrowstyle="-|>", mutation_scale=16,
                                 color=SOUS, lw=2, zorder=5))
    ax.text(1.65, -0.38, r"$\vec u$", color=SOUS, fontsize=14)
    ax.add_patch(Arc((0, 0), 1.5, 1.5, theta1=-9, theta2=0, color=SOUS, lw=1.4))
    ax.text(0.8, -0.3, r"$\delta$", color=SOUS, fontsize=13)
    # steering and front slip angle
    ax.plot([Lf, Lf + 1.5 * math.cos(beta)], [0, 1.5 * math.sin(beta)], color=AVANT, lw=1, ls=":")
    ax.add_patch(Arc((Lf, 0), 2.2, 2.2, theta1=0, theta2=18, color=SABLE, lw=1.6))
    ax.text(Lf + 1.15, 0.12, r"$\beta$", color=SABLE, fontsize=14)
    vf = math.radians(6)
    ax.add_patch(FancyArrowPatch((Lf, 0), (Lf + 1.4 * math.cos(vf), 1.4 * math.sin(vf)), arrowstyle="-|>",
                                 mutation_scale=14, color=SOUS, lw=1.5))
    ax.add_patch(Arc((Lf, 0), 3.0, 3.0, theta1=6, theta2=18, color=AVANT, lw=1.4))
    ax.text(Lf + 1.55, 0.42, r"$\delta_f$", color=AVANT, fontsize=13)
    # lateral forces
    nf = beta + math.pi / 2
    ax.add_patch(FancyArrowPatch((Lf, 0), (Lf + 0.9 * math.cos(nf), 0.9 * math.sin(nf)), arrowstyle="-|>",
                                 mutation_scale=16, color=SUR, lw=2.2))
    ax.text(Lf - 0.55, 0.95, r"$F_f$", color=SUR, fontsize=14)
    ax.add_patch(FancyArrowPatch((-Lr, 0), (-Lr, 0.9), arrowstyle="-|>", mutation_scale=16, color=SUR, lw=2.2))
    ax.text(-Lr + 0.1, 0.85, r"$F_r$", color=SUR, fontsize=14)
    vr = math.radians(-14)
    ax.add_patch(FancyArrowPatch((-Lr, 0), (-Lr + 1.2 * math.cos(vr), 1.2 * math.sin(vr)), arrowstyle="-|>",
                                 mutation_scale=14, color=SOUS, lw=1.5))
    ax.text(-Lr + 0.75, -0.62, r"$\delta_r$", color=ARRIERE, fontsize=13)
    # yaw
    ax.add_patch(Arc((0, 0), 0.9, 0.9, theta1=40, theta2=150, color="#30343A", lw=1.4))
    ax.annotate("", (-0.32, 0.33), (-0.28, 0.36), arrowprops=dict(arrowstyle="-|>", color="#30343A"))
    ax.text(-0.25, 0.55, r"$\dot\theta$", fontsize=14)
    ax.set_xlim(-2.6, 3.4); ax.set_ylim(-1.2, 1.4)
    enregistrer(fig, "01_schema_bicyclette.png")


# ---------------------------------------------------------------------------------------------- 2. tyre
def pneus() -> None:
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4))
    C, Fz = 90000, 6000
    al = np.linspace(0, 14, 300)
    for route, mu in ROUTES.items():
        a.plot(al, -force_pneu(np.radians(al), C, mu * Fz) / 1000, color=COUL_ROUTE[route], label=f"{ROUTE_EN[route]} (μ = {mu})")
    a.plot(al[:60], C * np.radians(al[:60]) / 1000, "--", color=GRIS, lw=1.2, label="linear $C\\,\\delta$ (report)")
    a.set(title="Lateral force of an axle (Fiala brush model)", xlabel="slip angle (°)", ylabel="force (kN)",
          ylim=(0, 7.2))
    a.legend(loc="lower right")
    # friction circle
    th = np.linspace(0, 2 * np.pi, 300)
    b.plot(np.cos(th), np.sin(th), color="#30343A")
    b.fill(np.cos(th), np.sin(th), color="#F2F3F5")
    fx = 0.6
    b.annotate("", (fx, 0), (0, 0), arrowprops=dict(arrowstyle="-|>", color=SABLE, lw=2))
    b.annotate("", (fx, math.sqrt(1 - fx**2)), (fx, 0), arrowprops=dict(arrowstyle="-|>", color=AVANT, lw=2))
    b.text(0.22, -0.13, "$F_x$ (braking\nor traction)", color=SABLE, ha="center", va="top")
    b.text(fx + 0.05, 0.42, "$F_{y,max}$", color=AVANT, fontsize=11)
    b.text(-0.95, -0.75, "$F_{y,max}=\\sqrt{(\\mu F_z)^2-F_x^2}$", color=AVANT, fontsize=11)
    b.text(-0.95, 0.85, "$\\mu F_z$", fontsize=11)
    b.set(title="Friction circle", xlabel="$F_x / \\mu F_z$", ylabel="$F_y / \\mu F_z$", xlim=(-1.15, 1.6),
          ylim=(-1.15, 1.15))
    b.set_aspect("equal")
    fig.tight_layout()
    enregistrer(fig, "02_pneu_fiala_cercle.png")


# ---------------------------------------------------------------------------------------------- 3. linear validation
def validation() -> None:
    fig, (a, b) = plt.subplots(1, 2, figsize=(11, 4))
    vit = np.arange(20, 181, 20)
    for veh, coul in ((MERCEDES, SOUS), (COCCINELLE, SUR), (M4CS, AVANT)):
        u = np.linspace(5, 50, 200)
        K = veh.m * (veh.Lr * veh.Cr - veh.Lf * veh.Cf) / (veh.Cf * veh.Cr * veh.L)
        a.plot(u * 3.6, u / (veh.L + K * u**2), color=coul, lw=1.4, label=veh.nom.split(" (")[0])
        pts = []
        for v in vit:
            r = simuler(veh, "sec", "virage", v, 0.3, tf=14)
            pts.append(math.radians(r["thetap"][-1]) / math.radians(r["beta_deg"][-1]))
        a.plot(vit, pts, "o", color=coul, ms=5)
    a.set(title="Steady-state yaw gain $\\dot\\theta/\\beta$ (0.3° steering)", xlabel="speed (km/h)",
          ylabel="$\\dot\\theta / \\beta$ (1/s)", ylim=(0, 9))
    a.plot([], [], "o", color=GRIS, label="dots: simulation")
    a.legend(fontsize=8, loc="lower right", title="lines: linear theory", title_fontsize=8)
    # eigenvalues of the report's Mercedes, computed on the nonlinear model linearised numerically
    P = V._constantes(MERCEDES_RAPPORT); P.update(contre=False, dt=1e-3)

    def f(u, d, r):
        x = {"V": u, "r": r, "d": d, "ax": 0.0, "ay": 0.0, "b": 0.0}
        s = V._pas(V._Scalaires, P, 1.0, True, x, u, 0.0, 0.0)
        return np.array([s["dp"], s["rp"]])
    kmh = np.linspace(40, 220, 60); lam = []
    for k in kmh:
        u, e = k / 3.6, 1e-6
        J = np.column_stack([(f(u, e, 0) - f(u, -e, 0)) / (2 * e), (f(u, 0, e) - f(u, 0, -e)) / (2 * e)])
        lam.append(np.sort(np.linalg.eigvals(J).real))
    lam = np.array(lam)
    b.plot(kmh, lam[:, 1], color=SUR, label="largest eigenvalue")
    b.plot(kmh, lam[:, 0], color=SOUS, label="other eigenvalue")
    uc = MERCEDES_RAPPORT.u_crit() * 3.6
    b.axhline(0, color="#30343A", lw=0.8)
    b.axvline(uc, color=QUEUE, ls="--", lw=1.2)
    b.text(uc + 3, -4, f"$u_{{crit}}$ = {uc:.0f} km/h\n(equation 21)", color=QUEUE)
    b.set(title="Mercedes with the report's values ($\\xi_1 < 0$)", xlabel="speed (km/h)",
          ylabel="real part (1/s)", ylim=(-8, 1))
    b.legend(loc="lower left")
    fig.tight_layout()
    enregistrer(fig, "03_validation_lineaire.png")


# ---------------------------------------------------------------------------------------------- 4. paths
def trajectoires() -> None:
    fig, axs = plt.subplots(1, 2, figsize=(12, 5))
    cas = [("quad", "Quad"), ("twingo", "Twingo I"), ("coccinelle", "Beetle 1303"), ("m4cs", "M4 CS"),
           ("master", "Master (loaded)")]
    couls = [RENV, SOUS, SUR, AVANT, "#30343A"]
    for ax, (route, vit, nom_route) in zip(axs, (("sec", 80, "dry"), ("mouille", 70, "wet"))):
        for (kv, nom), c in zip(cas, couls):
            r = simuler(VEHICULES[kv], route, "virage", vit, 3)
            cat = analyser(r)["categorie"]
            ax.plot(r["Gx"], r["Gy"], color=c, label=f"{nom}: {NOM_CAT[cat]}")
            ok = np.flatnonzero(np.isfinite(r["Gx"]))
            ax.plot(r["Gx"][ok[-1]], r["Gy"][ok[-1]], "o", color=c, ms=6)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set(title=f"Steady cornering, 3° steering, {vit} km/h, {nom_route} road", xlabel="x (m)", ylabel="y (m)")
        ax.legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    enregistrer(fig, "04_trajectoires.png")


# ---------------------------------------------------------------------------------------------- 5. thresholds
def seuils_vehicules() -> None:
    fig, ax = plt.subplots(figsize=(12, 4.6))
    noms = list(VEHICULES)
    largeur = 0.2
    marque = {"sous_limite": "", "sur_limite": "//", "renversement": "xx", "tete_a_queue": ".."}
    for j, (route, mu) in enumerate(ROUTES.items()):
        for i, kv in enumerate(noms):
            s = seuils(VEHICULES[kv], route, "virage", 3)
            if math.isfinite(s["part"]):
                ax.bar(i + (j - 1.5) * largeur, s["part"], largeur, color=COUL_ROUTE[route], hatch=marque[s["comment"]],
                       edgecolor="white")
    court = {"quad": "Quad", "mercedes": "Mercedes\nS-Class", "twingo": "Twingo I", "coccinelle": "Beetle\n1303",
             "mustang": "Mustang\nGT V8", "m4cs": "M4 CS", "911": "911\nCarrera", "duster": "Duster\n4x4",
             "master": "Master\n(loaded)"}
    ax.set_xticks(range(len(noms)), [court.get(k, VEHICULES[k].nom) for k in noms], fontsize=9)
    ax.set(title="Entry speed at which the car loses grip (steady cornering, 3° steering)",
           ylabel="speed (km/h)")
    h1 = ax.legend(handles=[Patch(fc=COUL_ROUTE[r], label=ROUTE_EN[r]) for r in ROUTES], title="road", loc="upper left", ncol=4)
    ax.add_artist(h1)
    ax.legend(handles=[Patch(fc="white", ec="#5F6368", hatch=h, label=NOM_CAT[c]) for c, h in marque.items()],
              loc="upper right", ncol=4)
    ax.set_ylim(0, 175)
    ax.grid(axis="x", visible=False)
    fig.tight_layout()
    enregistrer(fig, "05_vitesse_decrochage.png")


# ---------------------------------------------------------------------------------------------- 6. maps
def cartes() -> None:
    vit, braq = np.arange(10, 201, 5.0), np.arange(1, 16, 1.0)
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.4), sharey=True)
    cmap = ListedColormap([COUL_CAT[c] for c in CATEGORIES])
    presentes = set()
    for ax, (veh, sc, titre) in zip(axs, ((MERCEDES, "virage", "Mercedes, steady cornering"),
                                          (COCCINELLE, "virage", "Beetle, steady cornering"),
                                          (MERCEDES, "freinage", "Mercedes, emergency braking in a bend"))):
        cats = carte(veh, ["sec"], sc, vit, braq)["sec"]
        presentes |= set(cats.ravel())
        idx = np.vectorize(CATEGORIES.index)(cats)
        ax.imshow(idx, origin="lower", aspect="auto", interpolation="nearest", cmap=cmap, vmin=-0.5,
                  vmax=len(CATEGORIES) - 0.5, extent=[7.5, 202.5, 0.5, 15.5])
        ax.grid(False)
        ax.set(title=titre + ", dry road", xlabel="entry speed (km/h)")
    axs[0].set_ylabel("wheel steering angle (°)")
    fig.legend(handles=[Patch(fc=COUL_CAT[c], label=NOM_CAT[c]) for c in CATEGORIES if c in presentes],
               loc="lower center", ncol=7, bbox_to_anchor=(0.5, -0.06))
    fig.tight_layout()
    enregistrer(fig, "06_cartes_comportement.png")


# ---------------------------------------------------------------------------------------------- 7. worked cases
def _trois_cas(cas, titre, fichier, scen_t0=6.0):
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.4))
    for (r, nom, c) in cas:
        d = analyser(r)
        axs[0].plot(r["Gx"], r["Gy"], color=c, label=f"{nom}: {NOM_CAT[d['categorie']]}")
        axs[1].plot(r["t"], r["delta"], color=c)
        axs[2].plot(r["t"], r["beta_deg"], color=c)
    axs[0].set_aspect("equal", adjustable="datalim")
    axs[0].set(title="Path of the centre of gravity", xlabel="x (m)", ylabel="y (m)")
    axs[0].legend(fontsize=8, loc="upper left")
    axs[1].set(title="Vehicle sideslip $\\delta$", xlabel="time (s)", ylabel="°")
    axs[2].set(title="Wheel steering $\\beta$ (input or driver)", xlabel="time (s)", ylabel="°")
    for a in axs[1:]:
        a.axvline(scen_t0, color=GRIS, ls=":", lw=1)
    fig.suptitle(titre, x=0.01, ha="left", fontsize=12, weight="bold")
    fig.tight_layout()
    enregistrer(fig, fichier)


def cas_freinage() -> None:
    cas = [(simuler(MERCEDES, "mouille", "freinage", 70, 4), "with ABS", SOUS),
           (simuler(MERCEDES, "mouille", "freinage", 70, 4, abs_actif=False), "without ABS (wheels locked)", SUR)]
    _trois_cas(cas, "Mercedes: emergency braking (0.8 g) in a bend at 70 km/h, 4°, wet road",
               "07_freinage_en_virage.png")


def cas_m4() -> None:
    cas = [(simuler(M4CS, "sec", "acceleration", 60, 4), "with aids", SOUS),
           (simuler(M4CS, "sec", "acceleration", 60, 4, abs_actif=False), "no aids", SUR),
           (simuler(M4CS, "sec", "acceleration", 60, 4, abs_actif=False, contre_braquage=True),
            "no aids, expert driver", AVANT)]
    _trois_cas(cas, "BMW M4 CS: accelerating out of a bend (60 km/h, 4°, dry road)", "08_m4cs_sans_aides.png")


def renversement() -> None:
    """Steady state: load transfer of the most loaded axle as a function of lateral acceleration."""
    fig, ax = plt.subplots(figsize=(8, 4.2))
    for v, c in ((QUAD, RENV), (VEHICULES["master"], "#30343A"), (VEHICULES["duster"], SABLE), (M4CS, AVANT)):
        ay, dec = [], []
        for b in (2.0, 3.0, 4.0):
            for vit in np.arange(20, 121, 10.0):
                r = simuler(v, "sec", "virage", vit, b, tf=8)
                d = analyser(r)
                if d["categorie"] != "sous":
                    continue
                ay.append(abs(r["ay_g"][-1])); dec.append(r["decolle"][-1])
        k = v.ay_renversement / 9.81
        x = np.linspace(0, k, 50)
        ax.plot(x, x / k, color=c, lw=1, ls="--")
        ax.plot(ay, dec, "o", color=c, ms=4, label=f"{v.nom}: lifts at {k:.2f} g")
    ax.axhline(1, color=SUR, lw=0.8)
    ax.text(0.02, 1.02, "the inner wheel lifts", color=SUR, fontsize=9)
    ax.set(title="Load transfer in steady cornering (dots: simulation, dashes: formula)",
           xlabel="lateral acceleration (g)", ylabel="transfer / axle load", ylim=(0, 1.1), xlim=(0, 1.0))
    ax.legend(fontsize=8, loc="lower right")
    fig.tight_layout()
    enregistrer(fig, "09_renversement.png")


def capture_appli() -> None:
    """Full view of the interface on the M4 CS in a controlled slide."""
    import time
    import app_virage as a
    app = a.Simulateur()
    for _ in range(10):
        app.update(); time.sleep(0.05)
    app.choisir_vehicule(M4CS.nom); app.abs.set(False); app.expert.set(True)
    app.manoeuvre.set("Accelerating out of a bend")
    app.vitesse.set(60); app._maj_vit(); app.roues.set(4); app._maj_roues()
    app.lancer(); app.arreter_animation(); app._glisser_temps(7.9)
    for _ in range(20):
        app.update(); time.sleep(0.03)
    SORTIE.mkdir(parents=True, exist_ok=True)
    app.fig.savefig(SORTIE / "10_appli_m4cs.png", dpi=110)
    print("   10_appli_m4cs.png")
    app.quitter()


if __name__ == "__main__":
    print("Figures ->", SORTIE)
    import sys
    choix = sys.argv[1:] or ["schema", "pneus", "validation", "trajectoires", "seuils_vehicules", "cartes",
                             "cas_freinage", "cas_m4", "renversement", "capture_appli"]
    for nom in choix:
        globals()[nom]()

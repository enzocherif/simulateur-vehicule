"""Quand la voiture part-elle en survirage ou en sous-virage ?

    python etude_virage.py                       # balayage complet
    python etude_virage.py --cas mercedes neige 90 --scenario virage   # un seul cas détaillé

Résultats (CSV + PNG) dans resultats/.
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from vehicule import ROUTES, SCENARIOS, VEHICULES, analyser, da_virage, seuils, simuler

VITESSES = [20, 40, 60, 80, 100, 130, 160]
OUT = Path(__file__).with_name("resultats")


def theorie() -> None:
    print("=== Théorie linéaire (rapport §4.2) : ξ1 = Lr·Cr − Lf·Cf ===")
    for v in VEHICULES.values():
        if v.xi1 > 0:
            print(f"  {v.nom:18s} ξ1 = {v.xi1:+9.0f}  -> toujours stable, tendance SOUS-VIREUSE")
        else:
            print(f"  {v.nom:18s} ξ1 = {v.xi1:+9.0f}  -> SURVIREUR, instable au-delà de {v.u_crit() * 3.6:.0f} km/h "
                  "(en régime linéaire, avant toute glisse)")
    print()


def tableau_seuils(scenario: str, braquage: float) -> None:
    print(f"=== Vitesse à laquelle la voiture décroche ({scenario}, braquage {braquage:g}°) ===")
    for kv, veh in VEHICULES.items():
        cases = []
        for route in ROUTES:
            s = seuils(veh, route, scenario, braquage)
            cases.append(f"{route} {s['part']:.0f} km/h ({s['comment']})" if np.isfinite(s["part"])
                         else f"{route} tient jusqu'à 200 km/h")
        print(f"  {veh.nom:18s} " + " | ".join(cases))
    print()


def balayage(scenario: str, braquage: float) -> list[dict]:
    rows = []
    for kv, veh in VEHICULES.items():
        for route in ROUTES:
            for vit in VITESSES:
                r = simuler(veh, route, scenario, vit, braquage)
                a = analyser(r)
                rows.append(dict(vehicule=kv, route=route, vitesse_kmh=vit, braquage_deg=braquage,
                                 DA_virage_deg=round(da_virage(r), 4), verdict=a["verdict"],
                                 categorie=a["categorie"], adherence_avant=round(a["util_f"], 3),
                                 adherence_arriere=round(a["util_r"], 3), res=r))
    return rows


def afficher(rows: list[dict], scenario: str) -> None:
    print(f"=== Simulation : scénario {scenario}, braquage {rows[0]['braquage_deg']}° ===")
    print("(S = sous-virage, R = survirage, X = tête-à-queue, V = renversement ; ! = l'essieu décroche)\n")
    lettre = {"sous": "S", "sous_limite": "S!", "sur": "R", "sur_limite": "R!", "tete_a_queue": "X",
              "renversement": "V", "neutre": "0"}
    for kv in VEHICULES:
        print(f"  {VEHICULES[kv].nom}")
        print("    " + "route".ljust(9) + "".join(f"{v:>7}" for v in VITESSES))
        for route in ROUTES:
            cells = [lettre[r["categorie"]]
                     for r in rows if r["vehicule"] == kv and r["route"] == route]
            print("    " + route.ljust(9) + "".join(f"{c:>7}" for c in cells))
        print()


def figures(rows: list[dict], scenario: str) -> None:
    tag = f"{scenario}_{rows[0]['braquage_deg']:g}deg"
    ordre = ["sur_limite", "sur", "neutre", "sous", "sous_limite", "tete_a_queue", "renversement"]
    code = {k: i for i, k in enumerate(ordre)}
    cmap = matplotlib.colors.ListedColormap(["#b02a30", "#e99a9e", "#bbbbbb", "#9dbcf0", "#2f63c4", "#e39a17",
                                             "#b0479a"])
    routes = list(ROUTES)

    # carte des verdicts
    n = len(VEHICULES)
    fig, axs = plt.subplots((n + 2) // 3, 3, figsize=(18, 3.3 * ((n + 2) // 3)), constrained_layout=True)
    axs = axs.ravel()
    for ax in axs[n:]:
        ax.axis("off")
    for ax, kv in zip(axs, VEHICULES):
        M = np.array([[code[r["categorie"]] for r in rows if r["vehicule"] == kv and r["route"] == ro]
                      for ro in routes])
        ax.imshow(M, cmap=cmap, vmin=-0.5, vmax=len(ordre) - 0.5, aspect="auto")
        ax.set_xticks(range(len(VITESSES)), VITESSES)
        ax.set_yticks(range(len(routes)), routes)
        ax.set_xlabel("Vitesse (km/h)")
        ax.set_title(VEHICULES[kv].nom)
        lbl = dict(enumerate(["SUR !", "SUR", "neutre", "SOUS", "SOUS !", "TàQ", "RENV"]))
        for i in range(M.shape[0]):
            for j in range(M.shape[1]):
                ax.text(j, i, lbl[M[i, j]], ha="center", va="center", color="w", fontweight="bold")
    fig.suptitle(f"Bleu = sous-virage, rouge = survirage, « ! » = l'essieu décroche, orange = tête-à-queue, violet = renversement  ({tag})")
    fig.savefig(OUT / f"carte_verdicts_{tag}.png", dpi=150)
    plt.close(fig)

    # DA(t) et trajectoires
    for kv in VEHICULES:
        fig, axs = plt.subplots(2, 4, figsize=(18, 8), constrained_layout=True)
        for j, ro in enumerate(routes):
            for r in (r for r in rows if r["vehicule"] == kv and r["route"] == ro):
                res = r["res"]
                axs[0, j].plot(res["t"], res["DA"], lw=1.2, label=f"{r['vitesse_kmh']} km/h")
                axs[1, j].plot(res["Gx"], res["Gy"], lw=1.2)
            axs[0, j].axhline(0, color="k", lw=0.8)
            axs[0, j].set(title=f"route {ro}", xlabel="Temps (s)", ylabel="DA = |δf| − |δr| (°)")
            axs[1, j].set(xlabel="x (m)", ylabel="y (m)", title="trajectoire du CdG")
            axs[1, j].set_aspect("equal", adjustable="datalim")
            for a in axs[:, j]:
                a.grid(alpha=0.3)
        axs[0, 0].legend(fontsize=8)
        fig.suptitle(f"{VEHICULES[kv].nom} — DA > 0 sous-virage, DA < 0 survirage ({tag})")
        fig.savefig(OUT / f"DA_trajectoires_{kv}_{tag}.png", dpi=130)
        plt.close(fig)


def cas_unique(kv: str, route: str, vit: float, scenario: str, braquage: float, **options) -> None:
    veh = VEHICULES[kv]
    r = simuler(veh, route, scenario, vit, braquage, **options)
    print(f"{veh.nom}, route {route}, {vit} km/h, {scenario}, braquage {braquage}°")
    diag = analyser(r)
    print(f"  -> {diag['categorie']}   adhérence utilisée : avant {diag['util_f']:.0%}, arrière {diag['util_r']:.0%}")
    fig, axs = plt.subplots(2, 3, figsize=(16, 8), constrained_layout=True)
    t = r["t"]
    axs[0, 0].plot(t, r["u_kmh"]); axs[0, 0].set(title="Vitesse d'entrée", ylabel="km/h")
    axs[0, 1].plot(t, r["beta_deg"]); axs[0, 1].set(title="Braquage β", ylabel="°")
    axs[0, 2].plot(t, r["thetap"]); axs[0, 2].set(title="Vitesse de lacet θ'", ylabel="°/s")
    axs[1, 0].plot(t, r["delta_f"], label="δf"); axs[1, 0].plot(t, r["delta_r"], label="δr")
    axs[1, 0].plot(t, r["delta"], "--", label="δ"); axs[1, 0].legend(); axs[1, 0].set(title="Angles de dérive", ylabel="°")
    axs[1, 1].plot(t, r["DA"]); axs[1, 1].axhline(0, color="k", lw=0.8)
    axs[1, 1].set(title="DA = |δf| − |δr|  (>0 sous-virage, <0 survirage)", ylabel="°")
    axs[1, 2].plot(r["Ax"], r["Ay"], label="roue avant"); axs[1, 2].plot(r["Gx"], r["Gy"], label="CdG")
    axs[1, 2].plot(r["Bx"], r["By"], label="roue arrière"); axs[1, 2].legend(); axs[1, 2].set_aspect("equal", adjustable="datalim")
    axs[1, 2].set(title="Trajectoire", xlabel="x (m)", ylabel="y (m)")
    for a in axs.flat:
        a.grid(alpha=0.3)
        if a is not axs[1, 2]:
            a.set_xlabel("Temps (s)")
    fig.suptitle(f"{veh.nom}, {route}, {vit} km/h, {scenario} : {diag['categorie']}")
    p = OUT / f"cas_{kv}_{route}_{vit:g}kmh_{scenario}.png"
    fig.savefig(p, dpi=130)
    print(f"  figure : {p}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--scenario", choices=SCENARIOS, default="virage")
    ap.add_argument("--braquage", type=float, default=5.0, help="angle de braquage (°)")
    ap.add_argument("--sans-aides", action="store_true", help="couper ABS, antipatinage et ESP")
    ap.add_argument("--expert", action="store_true", help="conducteur expert : contre-braque et dose les pédales")
    ap.add_argument("--cas", nargs=3, metavar=("VEHICULE", "ROUTE", "VITESSE"),
                    help="un seul cas, ex : --cas mercedes neige 90")
    a = ap.parse_args()
    OUT.mkdir(exist_ok=True)
    theorie()
    if a.cas:
        cas_unique(a.cas[0], a.cas[1], float(a.cas[2]), a.scenario, a.braquage,
                   abs_actif=not a.sans_aides, contre_braquage=a.expert)
        return
    tableau_seuils(a.scenario, a.braquage)
    rows = balayage(a.scenario, a.braquage)
    afficher(rows, a.scenario)
    tag = f"{a.scenario}_{a.braquage:g}deg"
    with open(OUT / f"verdicts_{tag}.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=[k for k in rows[0] if k != "res"])
        w.writeheader()
        w.writerows({k: v for k, v in r.items() if k != "res"} for r in rows)
    figures(rows, a.scenario)
    print(f"Résultats : {OUT}")


if __name__ == "__main__":
    main()

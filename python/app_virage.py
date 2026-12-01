"""Cornering simulator — user interface (modern rewrite of Simu.mlapp, App Designer).

    python app_virage.py

Left column: vehicle (9 models + editor), entry speed and steering (wheels and steering wheel linked,
ratio 18), manoeuvre, road, driver aids. Top: warning lights, grip gauges, buttons. Centre: the simulation
(5 animated plots) or the behaviour map. "Run" (or Enter) simulates and then animates the car.
Colours: blue = understeer, red = oversteer, amber = spin, magenta = rollover.
"""
from __future__ import annotations

import math
import threading
import time
import tkinter as tk
from pathlib import Path

import customtkinter as ctk
import matplotlib
matplotlib.use("TkAgg")
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.collections import LineCollection
from matplotlib.colors import ListedColormap
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Polygon
from matplotlib.transforms import Bbox
from PIL import Image, ImageDraw

from vehicule import (CATEGORIES, PART, ROUTES, VEHICULES, Vehicule, analyser, carte, force_pneu, seuils,
                      simuler)

ICI = Path(__file__).parent
IMAGES = ICI / "images"
SORTIE = ICI / "resultats"
RAPPORT_VOLANT = 18                      # 360° at the steering wheel for 20° at the wheels
ECHELLE_VOITURE = 2.0                    # the animated car is drawn twice as large

# ------------------------------------------------------------------ "test track" palette
ASPHALTE = "#1F2226"     # window background
PANNEAU = "#2A2E33"      # cards and panels
GRAVIER = "#3A3F46"      # borders, grids, inactive elements
MARQUAGE = "#ECE9E1"     # main text (road-marking paint)
POUSSIERE = "#9AA0A6"    # secondary text
SOUS = "#4C8DF6"         # understeer
SUR = "#F2545B"          # oversteer
QUEUE = "#F5A524"        # spin
RENV = "#D35FB7"         # rollover
AVANT = "#5EC4B6"        # front axle (curves)
ARRIERE = "#C792EA"      # rear axle (curves)
SABLE = "#E6C07B"        # steering
LANCER = "#2E9E5B"
SURVOL = "#4A5058"

F = "Bahnschrift"
F_GRAS = "Bahnschrift SemiBold"

MANOEUVRES = {"Steady cornering": "virage", "Emergency braking in a bend": "freinage",
              "Accelerating out of a bend": "acceleration",
              "Swerving left around an obstacle": "evitement", "Steering wobble": "guidonnage",
              "Constant-speed bend": "vitesse_constante"}
ROUTES_NOMS = {"Dry": "sec", "Wet": "mouille", "Snow": "neige", "Ice": "verglas"}
LAMPES = {"SOUS": ("Understeer", SOUS), "SUR": ("Oversteer", SUR), "TAQ": ("Spin", QUEUE),
          "REN": ("Rollover", RENV)}
LAMPE_CAT = {"sous": "SOUS", "sous_limite": "SOUS", "sur": "SUR", "sur_limite": "SUR", "tete_a_queue": "TAQ",
             "renversement": "REN", "neutre": None}
PHRASE = {"sous": "Understeer: the line widens slightly.",
          "sous_limite": "The front slides: the car runs wide.",
          "sur": "Oversteer: the line tightens.",
          "sur_limite": "The rear slides: the car oversteers hard.",
          "tete_a_queue": "Spin: the car turns sideways (sideslip over 80°).",
          "renversement": "The inner wheels lift: risk of rollover.",
          "neutre": "No cornering: zero steering or the car is stopped."}
NOM_CAT = {"sous": "understeer", "sous_limite": "front slides", "sur": "oversteer",
           "sur_limite": "rear slides", "renversement": "rollover", "tete_a_queue": "spin",
           "neutre": "no cornering"}
COUL_CAT = {"sous": "#3A5C93", "sous_limite": SOUS, "sur": "#8E4046", "sur_limite": SUR, "renversement": RENV,
            "tete_a_queue": QUEUE, "neutre": GRAVIER}
# Wikimedia Commons photos, Creative Commons licences: the author must be credited
CREDITS = {"twingo.jpg": ("Rutger van der Maar", "CC BY"), "coccinelle.jpg": ("Dietmar Rabich", "CC BY-SA"),
           "mustang.jpg": ("Carfanatic2019", "CC BY-SA"), "m4cs.jpg": ("MrWalkr", "CC BY-SA"),
           "porsche911.jpg": ("Alexander Migl", "CC BY-SA"), "duster.jpg": ("RicardoKnows", "CC BY-SA"),
           "master.jpg": ("Vauxford", "CC BY-SA")}
TRANSMISSIONS = {"FWD": "avant", "RWD": "arriere", "4x4": "4x4"}
V_CARTE = np.arange(10, 201, 5.0)          # km/h
B_CARTE = np.arange(1, 16, 1.0)            # wheel steering angle in degrees
COUL_ROUTE = {"sec": MARQUAGE, "mouille": AVANT, "neige": ARRIERE, "verglas": SABLE}
ONGLET_CARTE = "Behaviour map"
TITRES = {"position": "Path seen from above", "vitesse": "Speed and steering",
          "adherence": "Grip in use", "forces": "Tyres: lateral force",
          "difference": "Slip gap |αf| − |αr|"}

matplotlib.rcParams.update({
    "font.family": [F, "Segoe UI"], "font.size": 8, "axes.unicode_minus": False,
    "figure.facecolor": ASPHALTE, "axes.facecolor": PANNEAU, "savefig.facecolor": ASPHALTE,
    "axes.edgecolor": GRAVIER, "axes.labelcolor": POUSSIERE, "axes.titlecolor": MARQUAGE,
    "axes.titlesize": 9.5, "axes.titlelocation": "left", "axes.titlepad": 6, "axes.labelsize": 8,
    "xtick.color": POUSSIERE, "ytick.color": POUSSIERE, "xtick.labelsize": 7.5, "ytick.labelsize": 7.5,
    "axes.grid": True, "grid.color": GRAVIER, "grid.linewidth": 0.5,
    "axes.spines.top": False, "axes.spines.right": False,
    "legend.frameon": False, "legend.fontsize": 7.5, "legend.labelcolor": POUSSIERE,
    "lines.linewidth": 1.5, "lines.solid_capstyle": "round",
})
ctk.set_appearance_mode("dark")


# ------------------------------------------------------------------ images
def photo_arrondie(fichier: Path, w: int, h: int, r: int = 10) -> Image.Image:
    img = Image.open(fichier).convert("RGB")
    s = max(w / img.width, h / img.height)
    img = img.resize((round(img.width * s), round(img.height * s)), Image.LANCZOS)
    x, y = (img.width - w) // 2, (img.height - h) // 2
    img = img.crop((x, y, x + w, y + h)).convert("RGBA")
    masque = Image.new("L", (w, h), 0)
    ImageDraw.Draw(masque).rounded_rectangle((0, 0, w - 1, h - 1), r, fill=255)
    img.putalpha(masque)
    return img


def schema_vehicule(veh: Vehicule, w: int = 300, h: int = 150) -> Image.Image:
    """Schematic top view: driven wheels light, centre of gravity in amber, front to the right."""
    img = Image.new("RGBA", (w, h), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    d.rounded_rectangle((0, 0, w - 1, h - 1), 16, fill=PANNEAU)
    xr, xf = -(veh.Lr + 0.22 * veh.L), veh.Lf + 0.25 * veh.L
    s = min((w - 40) / (xf - xr), (h - 34) / max(veh.largeur, veh.voie + 0.3))
    xm = (xr + xf) / 2

    def P(x, y):
        return w / 2 + (x - xm) * s, h / 2 - y * s
    la = veh.largeur / 2
    d.rounded_rectangle((*P(xr, la), *P(xf, -la)), int(0.18 * s), fill=GRAVIER, outline=POUSSIERE, width=2)
    d.polygon([P(xf - 0.02 * veh.L, 0.25 * la), P(xf + 0.12, 0), P(xf - 0.02 * veh.L, -0.25 * la)], fill=POUSSIERE)
    motrices = {"avant": ("av",), "arriere": ("ar",), "4x4": ("av", "ar")}[veh.transmission]
    rl, rw = 0.33, 0.12
    for cle, x in (("av", veh.Lf), ("ar", -veh.Lr)):
        for y in (veh.voie / 2, -veh.voie / 2):
            d.rounded_rectangle((*P(x - rl, y + rw), *P(x + rl, y - rw)), 4,
                                fill=MARQUAGE if cle in motrices else ASPHALTE, outline=MARQUAGE, width=2)
    cx, cy = P(0, 0)
    d.ellipse((cx - 9, cy - 9, cx + 9, cy + 9), fill=QUEUE, outline=ASPHALTE, width=2)
    return img


def _melange(c1: str, c2: str, t: float) -> str:
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    return "#" + "".join(f"{round(x * t + y * (1 - t)):02x}" for x, y in zip(a, b))


def _points_voiture(x, y, th, beta, veh: Vehicule, k: float = ECHELLE_VOITURE) -> list[np.ndarray]:
    """Body and four wheels of a car seen from above (world coordinates), enlarged k times."""
    c, s = math.cos(th), math.sin(th)

    def rot(px, py, ang=0.0, cx=0.0, cy=0.0):
        ca, sa = math.cos(ang), math.sin(ang)
        qx, qy = cx + px * ca - py * sa, cy + px * sa + py * ca
        return x + k * (qx * c - qy * s), y + k * (qx * s + qy * c)
    la = veh.largeur / 2
    av, ar = veh.Lf + 0.25 * veh.L, -(veh.Lr + 0.22 * veh.L)
    caisse = np.array([rot(ar, -la), rot(av - 0.1 * la, -la), rot(av + 0.08 * la, 0), rot(av - 0.1 * la, la),
                       rot(ar, la)])
    roues = []
    rl, rw = 0.33, 0.12
    for px, ang in ((veh.Lf, beta), (-veh.Lr, 0.0)):
        for py in (veh.voie / 2, -veh.voie / 2):
            roues.append(np.array([rot(dx, dy, ang, px, py) for dx, dy in ((-rl, -rw), (rl, -rw), (rl, rw), (-rl, rw))]))
    return [caisse] + roues


# ------------------------------------------------------------------ application
class Simulateur(ctk.CTk):
    def __init__(self) -> None:
        super().__init__(fg_color=ASPHALTE)
        self.title("Cornering simulator")
        self.geometry("1500x860")
        self.minsize(1180, 640)
        try:
            self.after(0, lambda: self.state("zoomed"))
        except tk.TclError:
            pass
        self.protocol("WM_DELETE_WINDOW", self.quitter)
        self.k = ctk.ScalingTracker.get_window_scaling(self)
        self.resultat = None
        self.diag = None
        self._lien = False
        self._anim = False
        self._editeur = None
        self.vehicules = {v.nom: v for v in VEHICULES.values()}
        self.veh = VEHICULES["quad"]
        self.carte, self.carte_cle = None, None

        self.cote = ctk.CTkScrollableFrame(self, width=330, fg_color=ASPHALTE, corner_radius=0,
                                           scrollbar_button_color=GRAVIER)
        self.cote.pack(side="left", fill="y", padx=(14, 4), pady=10)
        ctk.CTkLabel(self.cote, text="Cornering simulator", font=(F_GRAS, 22), text_color=MARQUAGE,
                     anchor="w").pack(fill="x")
        self._panneau_vehicule(self.cote)
        self._consignes(self.cote)
        self._situation(self.cote)
        self._avance(self.cote)

        droite = ctk.CTkFrame(self, fg_color=ASPHALTE, corner_radius=0)
        droite.pack(side="right", fill="both", expand=True, padx=(4, 12), pady=10)
        barre = ctk.CTkFrame(droite, fg_color=PANNEAU, corner_radius=12)
        barre.pack(fill="x")
        self._boutons(barre)
        self._voyants(barre)
        self._jauges(barre)
        self.message = ctk.CTkLabel(droite, text="Choose a vehicle and a road, then press Run.",
                                    font=(F, 12.5), text_color=POUSSIERE, anchor="w", justify="left",
                                    wraplength=1100)
        self.message.pack(fill="x", padx=4, pady=(8, 0))
        # wrap according to the column width (not the text width, to avoid a loop)
        self.bind("<Configure>", lambda _e: self._ajuster_message(), add="+")
        self._graphiques(droite)
        self.choisir_vehicule(self.veh.nom)

    # ------------------------------------------------------------------ generic widgets
    def _titre(self, parent, texte):
        ctk.CTkLabel(parent, text=texte, font=(F, 12), text_color=POUSSIERE, anchor="w").pack(fill="x", pady=(10, 2))

    def _curseur(self, p, titre, de, a, pas, v0, unite, cmd=None, fmt="{:g}"):
        tete = ctk.CTkFrame(p, fg_color="transparent")
        tete.pack(fill="x", pady=(2, 0))
        ctk.CTkLabel(tete, text=titre, font=(F, 12), text_color=POUSSIERE).pack(side="left")
        val = ctk.CTkLabel(tete, text="", font=(F_GRAS, 13), text_color=MARQUAGE)
        val.pack(side="right")
        var = tk.DoubleVar(value=v0)

        def maj(x=None):
            val.configure(text=f"{fmt.format(var.get())} {unite}".replace(",", " ").strip())
            if cmd and x is not None:
                cmd()
        ctk.CTkSlider(p, from_=de, to=a, number_of_steps=max(1, int(round((a - de) / pas))), variable=var,
                      command=maj, height=16, button_color=MARQUAGE, button_hover_color="#FFFFFF",
                      progress_color=POUSSIERE, fg_color=GRAVIER).pack(fill="x", pady=(2, 0))
        maj()
        return var, maj

    def _menu(self, p, valeurs, cmd):
        return ctk.CTkOptionMenu(p, values=valeurs, font=(F, 12), dropdown_font=(F, 12), fg_color=PANNEAU,
                                 button_color=GRAVIER, button_hover_color=SURVOL, dropdown_fg_color=PANNEAU,
                                 dropdown_hover_color=GRAVIER, text_color=MARQUAGE, corner_radius=8, height=32,
                                 command=cmd)

    def _segments(self, p, valeurs, cmd=None):
        return ctk.CTkSegmentedButton(p, values=valeurs, font=(F, 12), height=32, fg_color=PANNEAU,
                                      selected_color=SURVOL, selected_hover_color="#545B64", unselected_color=PANNEAU,
                                      unselected_hover_color=GRAVIER, text_color=MARQUAGE, corner_radius=8,
                                      command=cmd)

    # ------------------------------------------------------------------ left column
    def _panneau_vehicule(self, p) -> None:
        self._titre(p, "Vehicle")
        ligne = ctk.CTkFrame(p, fg_color="transparent")
        ligne.pack(fill="x")
        self.menu_veh = self._menu(ligne, list(self.vehicules), self.choisir_vehicule)
        self.menu_veh.pack(side="left", fill="x", expand=True)
        ctk.CTkButton(ligne, text="Edit", width=78, height=32, font=(F, 12), fg_color=PANNEAU,
                      hover_color=GRAVIER, border_width=1, border_color=GRAVIER, text_color=MARQUAGE,
                      corner_radius=8, command=self.ouvrir_editeur).pack(side="left", padx=(6, 0))
        fiche = ctk.CTkFrame(p, fg_color=PANNEAU, corner_radius=12)
        fiche.pack(fill="x", pady=(8, 0))
        self.l_image = ctk.CTkLabel(fiche, text="")
        self.l_image.pack(padx=8, pady=(8, 4))
        self.l_fiche = ctk.CTkLabel(fiche, text="", font=(F, 11.5), text_color=POUSSIERE, anchor="w",
                                    justify="left", wraplength=300)
        self.l_fiche.pack(fill="x", padx=12, pady=(0, 10))

    def choisir_vehicule(self, nom: str) -> None:
        self.veh = self.vehicules[nom]
        self.menu_veh.set(nom)
        v = self.veh
        photo = v.image and (IMAGES / v.image).exists()
        img = photo_arrondie(IMAGES / v.image, 600, 260, 28) if photo else schema_vehicule(v, 600, 260)
        self._photo = ctk.CTkImage(light_image=img, dark_image=img, size=(300, 130))
        self.l_image.configure(image=self._photo)
        trans = {"avant": "front-wheel drive", "arriere": "rear-wheel drive", "4x4": "four-wheel drive"}[v.transmission]
        tendance = ("understeers in the linear range (ξ1 > 0)" if v.xi1 > 0 else
                    f"oversteers in the linear range (ξ1 < 0), unstable above {v.u_crit() * 3.6:.0f} km/h")
        texte = "Photo: {} (Wikimedia, {})\n".format(*CREDITS[v.image]) if photo and v.image in CREDITS else ""
        texte += (f"{v.description}\n" if v.description else "")
        masse = f"{v.m:,.0f}"
        texte += f"{masse} kg, {v.repartition_av:.0%} of the weight on the front, {trans}.\n"
        texte += f"Tendency: {tendance}.\nThe inner wheel lifts at {v.ay_renversement / 9.81:.2f} g."
        self.l_fiche.configure(text=texte)
        self._maj_carte()

    def _consignes(self, p) -> None:
        self._titre(p, "Driver inputs")
        self.vitesse, self._maj_vit = self._curseur(p, "Entry speed", 10, 200, 1, 50, "km/h")
        self.roues, self._maj_roues = self._curseur(p, "Wheel steering angle", -20, 20, 0.5, 3, "°",
                                                    self._roues_vers_volant)
        self.volant, self._maj_volant = self._curseur(p, "Steering wheel angle", -360, 360, 1, 54, "°",
                                                      self._volant_vers_roues)

    def _roues_vers_volant(self) -> None:
        if not self._lien:
            self._lien = True
            self.volant.set(round(self.roues.get() * RAPPORT_VOLANT)); self._maj_volant()
            self._lien = False

    def _volant_vers_roues(self) -> None:
        if not self._lien:
            self._lien = True
            self.roues.set(round(self.volant.get() / RAPPORT_VOLANT * 2) / 2); self._maj_roues()
            self._lien = False

    def _situation(self, p) -> None:
        self._titre(p, "Manoeuvre")
        self.manoeuvre = self._menu(p, list(MANOEUVRES), lambda _v: self._maj_carte())
        self.manoeuvre.pack(fill="x")
        self._titre(p, "Road")
        self.route = self._segments(p, list(ROUTES_NOMS), lambda _v: self._maj_carte())
        self.route.set("Dry")
        self.route.pack(fill="x")
        self.abs = ctk.BooleanVar(value=True)
        ctk.CTkSwitch(p, text="Driver aids (ABS, traction control, ESP)", variable=self.abs,
                      font=(F, 11.5), text_color=POUSSIERE, progress_color=AVANT, button_color=MARQUAGE,
                      button_hover_color="#FFFFFF", fg_color=GRAVIER, command=self._maj_carte).pack(
            anchor="w", pady=(12, 0))
        self.expert = ctk.BooleanVar(value=False)
        ctk.CTkSwitch(p, text="Expert driver (countersteers, modulates the pedals)", variable=self.expert,
                      font=(F, 11.5), text_color=POUSSIERE, progress_color=AVANT, button_color=MARQUAGE,
                      button_hover_color="#FFFFFF", fg_color=GRAVIER, command=self._maj_carte).pack(
            anchor="w", pady=(8, 0))

    def _avance(self, p) -> None:
        self.b_avance = ctk.CTkButton(p, text="Solver settings  ▸", font=(F, 11.5), fg_color="transparent",
                                      hover_color=PANNEAU, text_color=POUSSIERE, anchor="w", height=26,
                                      command=self._basculer_avance)
        self.b_avance.pack(fill="x", pady=(12, 0))
        self.f_avance = ctk.CTkFrame(p, fg_color="transparent")
        self.dt = ctk.StringVar(value="0.001")
        self.tf = ctk.StringVar(value="10")
        self.entrees = {}
        for col, (texte, var) in enumerate([("Time step (s)", self.dt), ("Duration (s)", self.tf)]):
            ctk.CTkLabel(self.f_avance, text=texte, font=(F, 11), text_color=POUSSIERE, anchor="w").grid(
                row=0, column=col, sticky="w", padx=(0, 8) if col == 0 else 0)
            e = ctk.CTkEntry(self.f_avance, textvariable=var, font=(F, 13), fg_color=PANNEAU, border_color=GRAVIER,
                             text_color=MARQUAGE, corner_radius=8, height=32, justify="right")
            e.grid(row=1, column=col, sticky="ew", padx=(0, 8) if col == 0 else 0)
            self.entrees[str(var)] = e
        self.f_avance.columnconfigure((0, 1), weight=1)

    def _basculer_avance(self) -> None:
        if self.f_avance.winfo_ismapped():
            self.f_avance.pack_forget()
            self.b_avance.configure(text="Solver settings  ▸")
        else:
            self.f_avance.pack(fill="x", after=self.b_avance)
            self.b_avance.configure(text="Solver settings  ▾")

    # ------------------------------------------------------------------ top bar
    def _boutons(self, p) -> None:
        b = ctk.CTkFrame(p, fg_color="transparent")
        b.pack(side="right", padx=10, pady=8)
        disq = Image.open(IMAGES / "pngegg.png").convert("RGBA")
        self._ico = ctk.CTkImage(light_image=disq, dark_image=disq, size=(18, 18))
        style = dict(font=(F_GRAS, 13), height=40, corner_radius=10)
        ctk.CTkButton(b, text="Clear", fg_color=PANNEAU, hover_color=GRAVIER, text_color=MARQUAGE,
                      border_width=1, border_color=GRAVIER, width=84, command=self.effacer, **style).pack(side="left")
        self.b_save = ctk.CTkButton(b, text="", image=self._ico, fg_color=PANNEAU, hover_color=GRAVIER,
                                    border_width=1, border_color=GRAVIER, width=46, command=self.menu_enregistrer,
                                    **style)
        self.b_save.pack(side="left", padx=8)
        ctk.CTkButton(b, text="Run", fg_color=LANCER, hover_color="#38B56B", text_color="#FFFFFF",
                      width=120, command=self.lancer, **style).pack(side="left")
        self.bind("<Return>", lambda _e: self.lancer())

    def _voyants(self, p) -> None:
        k = self.k
        self.toile = tk.Canvas(p, width=int(250 * k), height=int(50 * k), bg=PANNEAU, highlightthickness=0)
        self.toile.pack(side="left", padx=(14, 4), pady=8)
        self.toile.bind("<Configure>", lambda _e: self._dessiner_voyants())
        self.etat_voyant = set()

    def _dessiner_voyants(self) -> None:
        t, k = self.toile, self.k
        t.delete("all")
        for i, (cle, (nom, coul)) in enumerate(LAMPES.items()):
            x, cy = (10 + (i % 2) * 125) * k, (13 + (i // 2) * 24) * k
            on = cle in self.etat_voyant
            r = 6 * k
            if on:
                t.create_oval(x - 2 * r, cy - 2 * r, x + 2 * r, cy + 2 * r, fill=_melange(coul, PANNEAU, 0.28),
                              outline="")
            t.create_oval(x - r, cy - r, x + r, cy + r, fill=coul if on else ASPHALTE,
                          outline=coul if on else GRAVIER, width=2)
            t.create_text(x + 2.2 * r, cy, text=nom, anchor="w", fill=MARQUAGE if on else POUSSIERE,
                          font=(F_GRAS if on else F, 10))

    def _jauges(self, p) -> None:
        k = self.k
        self.c_jauges = tk.Canvas(p, width=int(300 * k), height=int(50 * k), bg=PANNEAU, highlightthickness=0)
        self.c_jauges.pack(side="left", padx=(16, 4), pady=8)
        self.jauges_val = (None, None)
        self.c_jauges.bind("<Configure>", lambda _e: self._dessiner_jauges(*self.jauges_val))

    def _dessiner_jauges(self, uf=None, ur=None) -> None:
        self.jauges_val = (uf, ur)
        c, k = self.c_jauges, self.k
        c.delete("all")
        W = c.winfo_width()
        x0, x1 = 64 * k, W - 46 * k
        c.create_text(0, 4 * k, text="Grip in use", anchor="nw", fill=POUSSIERE, font=(F, 9))
        for i, (nom, u, coul) in enumerate((("Front", uf, AVANT), ("Rear", ur, ARRIERE))):
            y = (27 + i * 15) * k
            c.create_text(0, y, text=nom, anchor="w", fill=MARQUAGE, font=(F, 10))
            c.create_rectangle(x0, y - 4 * k, x1, y + 4 * k, fill=ASPHALTE, outline="")
            c.create_line(x0 + 0.9 * (x1 - x0), y - 6 * k, x0 + 0.9 * (x1 - x0), y + 6 * k, fill=POUSSIERE)
            if u is not None and np.isfinite(u):
                limite = u >= 0.9
                c.create_rectangle(x0, y - 4 * k, x0 + min(u, 1) * (x1 - x0), y + 4 * k,
                                   fill=SUR if limite else coul, outline="")
                c.create_text(W, y, text=f"{u:.0%}", anchor="e",
                              fill=SUR if limite else MARQUAGE, font=(F_GRAS, 10))

    # ------------------------------------------------------------------ plot area
    def _graphiques(self, cadre) -> None:
        ligne = ctk.CTkFrame(cadre, fg_color="transparent")
        ligne.pack(fill="x", pady=(8, 0))
        self.onglet = self._segments(ligne, ["Simulation", ONGLET_CARTE], lambda _v: self._changer_onglet())
        self.onglet.configure(height=30)
        self.onglet.set("Simulation")
        self.onglet.pack(side="left")
        self.l_temps = ctk.CTkLabel(ligne, text="", font=(F, 12), text_color=POUSSIERE, width=70, anchor="e")
        self.l_temps.pack(side="right")
        self.curseur_t = ctk.CTkSlider(ligne, from_=0, to=1, width=260, height=16, command=self._glisser_temps,
                                       button_color=MARQUAGE, button_hover_color="#FFFFFF",
                                       progress_color=POUSSIERE, fg_color=GRAVIER)
        self.curseur_t.set(0)
        self.curseur_t.pack(side="right", padx=8)
        self.b_play = ctk.CTkButton(ligne, text="▶", width=36, height=30, font=(F_GRAS, 13), fg_color=PANNEAU,
                                    hover_color=GRAVIER, text_color=MARQUAGE, corner_radius=8,
                                    command=self.basculer_animation)
        self.b_play.pack(side="right")
        self.controles_anim = (self.b_play, self.curseur_t, self.l_temps)

        zone = ctk.CTkFrame(cadre, fg_color=ASPHALTE, corner_radius=0)
        zone.pack(fill="both", expand=True)
        self.fig = Figure(figsize=(12, 9), dpi=100, layout="constrained")
        self.fig.get_layout_engine().set(h_pad=0.07, w_pad=0.1, hspace=0.03, wspace=0.05)
        g = self.fig.add_gridspec(1, 2, width_ratios=[1.25, 1])
        gl = g[0].subgridspec(2, 1, height_ratios=[2.3, 1])
        gr = g[1].subgridspec(3, 1)
        f = self.fig.add_subplot
        self.axes = {"position": f(gl[0]), "vitesse": f(gl[1]), "adherence": f(gr[0]), "forces": f(gr[1]),
                     "difference": f(gr[2])}
        self.ax_braq = self.axes["vitesse"].twinx()
        self.canvas = FigureCanvasTkAgg(self.fig, master=zone)
        self.canvas.get_tk_widget().configure(bg=ASPHALTE, highlightthickness=0)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, pady=(6, 0))
        self._fond, self._animes = None, []
        self.canvas.mpl_connect("draw_event", self._apres_dessin)
        self.fig_carte = Figure(figsize=(12, 9), dpi=100, layout="constrained")
        self.fig_carte.get_layout_engine().set(h_pad=0.1, w_pad=0.12, wspace=0.08)
        self.canvas_carte = FigureCanvasTkAgg(self.fig_carte, master=zone)
        self.canvas_carte.get_tk_widget().configure(bg=ASPHALTE, highlightthickness=0)
        if self.k > 1.05 and abs(getattr(self.canvas, "device_pixel_ratio", 1) - 1) < 0.05:
            self.fig.set_dpi(100 * self.k)        # scaled display (125 %, 150 %…): plots at the right size
            self.fig_carte.set_dpi(100 * self.k)
        self.effacer()

    def _axes_vides(self) -> None:
        for cle, ax in self.axes.items():
            ax.clear()
            ax.set_title(TITRES[cle])
            ax.tick_params(labelbottom=True, labelleft=True, length=3)
        b = self.ax_braq
        b.clear()
        b.grid(False)
        for s in ("top", "left", "bottom"):
            b.spines[s].set_visible(False)
        b.spines["right"].set_visible(True)
        b.yaxis.tick_right()
        b.yaxis.set_label_position("right")
        b.tick_params(axis="y", colors=SABLE, labelright=True, length=3)
        b.set_ylabel("steering (°)", color=SABLE)
        a = self.axes
        a["position"].set(xlabel="x (m)", ylabel="y (m)")
        a["vitesse"].set(xlabel="Time (s)")
        a["vitesse"].set_ylabel("speed (km/h)", color=MARQUAGE)
        a["adherence"].set(ylabel="%")
        a["forces"].set(xlabel="Slip angle (°)", ylabel="N")
        a["difference"].set(xlabel="Time (s)", ylabel="°")

    # ------------------------------------------------------------------ simulation
    def _lire(self, var, nom) -> float | None:
        try:
            v = float(var.get().replace(",", "."))
        except ValueError:
            v = 0.0
        e = self.entrees[str(var)]
        if v <= 0:
            e.configure(border_color=SUR)
            if not self.f_avance.winfo_ismapped():
                self._basculer_avance()
            self._afficher_message(f"Enter a positive value for the {nom}.", SUR)
            return None
        e.configure(border_color=GRAVIER)
        return v

    def _ajuster_message(self) -> None:
        largeur = (self.winfo_width() - self.cote.winfo_width()) / self.k - 60
        if abs(largeur - getattr(self, "_largeur_msg", 0)) > 4:
            self._largeur_msg = largeur
            self.message.configure(wraplength=max(300, largeur))

    def _afficher_message(self, texte, couleur=POUSSIERE) -> None:
        self._ajuster_message()
        self.message.configure(text=texte, text_color=couleur)

    def lancer(self) -> None:
        dt = self._lire(self.dt, "time step")
        tf = self._lire(self.tf, "simulation duration") if dt else None
        if dt is None or tf is None:
            return
        if tf / dt > 1_000_000:
            self._afficher_message(f"{tf / dt:,.0f} time steps is too many: increase the time step "
                                   "or shorten the duration.", SUR)
            return
        self.arreter_animation()
        veh, route = self.veh, ROUTES_NOMS[self.route.get()]
        scen, beta, abs_actif = MANOEUVRES[self.manoeuvre.get()], self.roues.get(), self.abs.get()
        expert = self.expert.get()
        self._afficher_message("Simulating…")
        self.configure(cursor="watch"); self.update_idletasks()
        try:
            r = simuler(veh, route, scen, self.vitesse.get(), beta, dt=dt, tf=tf, abs_actif=abs_actif,
                        contre_braquage=expert)
        finally:
            self.configure(cursor="")
        self.resultat, self.veh_sim = r, veh
        self.diag = d = analyser(r)
        self.voyants_final = {LAMPE_CAT[d["categorie"]]} - {None}
        self._texte_verdict = PHRASE[d["categorie"]]
        if d.get("fin_survirage"):
            self.voyants_final.add("SUR")
            self._texte_verdict = ("The rear lets go (oversteer) and the car spins."
                                   + (" Just before, it was the front that was sliding." if d["glisse"] == "avant" else ""))
        if d["bloque"]:
            self._texte_verdict += " Wheels locked under braking: without ABS, the car can no longer be steered."
        if d.get("patine"):
            self._texte_verdict += " The driven wheels spin: without traction control, they lose their grip on the road."
        self._afficher_message(self._texte_verdict, MARQUAGE)
        self._tracer(r, veh)
        self._maj_carte()
        self.animer(depuis=0.0)
        if abs(beta) > 0:                         # speed at which grip is lost, computed in the background
            res = {}
            fil = threading.Thread(target=lambda: res.update(s=seuils(veh, route, scen, beta, tf=tf,
                                                                       abs_actif=abs_actif,
                                                                       contre_braquage=expert)), daemon=True)
            fil.start()

            def attendre():
                if fil.is_alive():
                    self.after(100, attendre)
                elif self.resultat is r and "s" in res:
                    s = res["s"]
                    suite = (f" At {abs(beta):g}° on a {self.route.get().lower()} road, it loses grip from "
                             f"{s['part']:.0f} km/h ({NOM_CAT[s['comment']]})." if math.isfinite(s["part"]) else
                             f" At {abs(beta):g}°, it holds up to 200 km/h.")
                    self._afficher_message(self._texte_verdict + suite, MARQUAGE)
                    self._ligne_seuil(s["part"])
            self.after(100, attendre)

    def _tracer(self, r, veh: Vehicule) -> None:
        self._axes_vides()
        ok = np.isfinite(r["Gx"])
        self.i_fin = int(np.flatnonzero(ok)[-1]) if ok.any() else 0
        pas = max(1, len(r["t"]) // 1500)
        r = {k: (v[::pas] if isinstance(v, np.ndarray) else v) for k, v in r.items()}
        a, t = self.axes, r["t"]
        ok = np.isfinite(r["Gx"])

        # path: colour from the slip-angle difference, animated car
        p = a["position"]
        p.set_aspect("equal", adjustable="datalim")
        x, y, da = r["Gx"][ok], r["Gy"][ok], r["DA"][ok]
        cols = np.where(da > 0, SOUS, np.where(da < 0, SUR, POUSSIERE)).astype(object)
        cols[r["u_kmh"][ok] <= 5] = POUSSIERE
        p.plot(r["Ax"][ok], r["Ay"][ok], color=AVANT, lw=0.8, alpha=0.5)
        p.plot(r["Bx"][ok], r["By"][ok], color=ARRIERE, lw=0.8, alpha=0.5)
        seg = np.stack([np.column_stack([x[:-1], y[:-1]]), np.column_stack([x[1:], y[1:]])], axis=1)
        p.add_collection(LineCollection(seg, colors=list(cols[1:]), linewidths=3, capstyle="round"))
        p.plot(x[0], y[0], "o", color=MARQUAGE, ms=4, zorder=5)
        p.annotate("start", (x[0], y[0]), xytext=(5, -11), textcoords="offset points", color=POUSSIERE,
                   fontsize=7.5)
        self._art_voiture = [p.add_patch(Polygon(np.zeros((5, 2)) + [x[0], y[0]], closed=True, facecolor=MARQUAGE,
                                                 edgecolor=ASPHALTE, lw=1, zorder=6, animated=True))]
        self._art_voiture += [p.add_patch(Polygon(np.zeros((4, 2)) + [x[0], y[0]], closed=True, facecolor=ASPHALTE,
                                                  edgecolor=MARQUAGE, lw=0.6, zorder=7, animated=True))
                              for _ in range(4)]
        p.legend(handles=[Line2D([], [], color=SOUS, lw=3, label="understeer"),
                          Line2D([], [], color=SUR, lw=3, label="oversteer"),
                          Line2D([], [], color=AVANT, lw=0.8, label="front wheels"),
                          Line2D([], [], color=ARRIERE, lw=0.8, label="rear wheels"),
                          Patch(facecolor=MARQUAGE, label=f"car (×{ECHELLE_VOITURE:g})")],
                 loc="best", fontsize=7)
        pad = ECHELLE_VOITURE * veh.L
        p.update_datalim([(np.nanmin(x) - pad, np.nanmin(y) - pad), (np.nanmax(x) + pad, np.nanmax(y) + pad)])
        p.autoscale_view()

        # speed and steering
        v = a["vitesse"]
        v.plot(t, r["u_consigne_kmh"], color=POUSSIERE, lw=1, ls=(0, (3, 2)), label="target speed")
        v.plot(t, r["u_kmh"], color=MARQUAGE, label="speed")
        v.set_ylim(0, max(np.nanmax(r["u_consigne_kmh"]), 10) * 1.15)
        if self.expert.get():
            self.ax_braq.plot(t, r["beta_consigne_deg"], color=SABLE, lw=0.9, ls=(0, (3, 2)), alpha=0.7,
                              label="target steering")
        self.ax_braq.plot(t, r["beta_deg"], color=SABLE, lw=1.2, label="steering")
        hs = v.get_legend_handles_labels()[0] + self.ax_braq.get_legend_handles_labels()[0]
        if len(hs) <= 3:          # above the plot, right of the title
            v.legend(hs, [h.get_label() for h in hs], loc="lower right", bbox_to_anchor=(1, 1), ncol=len(hs),
                     borderaxespad=0.2, handlelength=1.2, columnspacing=0.7)
        else:                     # 4 curves: in the empty area between speed and steering
            v.legend(hs, [h.get_label() for h in hs], loc="center left", bbox_to_anchor=(0.01, 0.62), ncol=2,
                     handlelength=1.2, columnspacing=0.9, fontsize=7)

        # grip in use
        u = a["adherence"]
        u.axhspan(90, 105, color=SUR, alpha=0.1, lw=0)
        u.axhline(90, color=SUR, lw=0.8, ls=(0, (3, 2)))
        u.text(0.005, 91.5, "limit", transform=u.get_yaxis_transform(), color=SUR, fontsize=7.5, va="bottom")
        u.plot(t, 100 * r["util_f"], color=AVANT, label="front")
        u.plot(t, 100 * r["util_r"], color=ARRIERE, label="rear")
        u.set_ylim(0, 105)
        u.legend(loc="lower right", bbox_to_anchor=(1, 1), ncol=2, borderaxespad=0.2, handlelength=1.3)
        u.tick_params(labelbottom=False)

        # tyres: curve at static load and operating point
        f = a["forces"]
        f.set_title(f"Tyres: lateral force (grip μ = {r['mu']:g})")
        Fzf, Fzr = veh.Fz
        mu = r["mu"]
        lim = max(math.degrees(math.atan(3 * mu * Fzf / veh.Cf)), math.degrees(math.atan(3 * mu * Fzr / veh.Cr)))
        amax = min(max(np.nanmax(np.abs(r["delta_f"])), np.nanmax(np.abs(r["delta_r"])), 0.5), 45)
        al = np.linspace(-1.15 * max(lim, amax), 1.15 * max(lim, amax), 400)
        f.plot(al, force_pneu(np.radians(al), veh.Cf, mu * Fzf), color=AVANT, lw=0.9, ls=(0, (3, 2)), alpha=0.6,
               label="at static load")
        f.plot(al, force_pneu(np.radians(al), veh.Cr, mu * Fzr), color=ARRIERE, lw=0.9, ls=(0, (3, 2)), alpha=0.6)
        f.plot(r["delta_f"], r["Ff"], color=AVANT, lw=2.2, label="front")
        f.plot(r["delta_r"], r["Fr"], color=ARRIERE, lw=2.2, label="rear")
        f.axhline(0, color=GRAVIER, lw=0.6)
        f.set_xlim(al[0], al[-1])
        f.legend(loc="upper right", labelspacing=0.3, handlelength=1.4)
        self._pts_pneus = [f.plot([], [], "o", ms=7, color=c, mec=ASPHALTE, mew=1.5, zorder=5, animated=True)[0]
                           for c in (AVANT, ARRIERE)]

        # slip-angle difference
        e = a["difference"]
        dd = np.nan_to_num(r["DA"])
        e.fill_between(t, dd, 0, where=dd >= 0, color=SOUS, alpha=0.4, lw=0, interpolate=True)
        e.fill_between(t, dd, 0, where=dd < 0, color=SUR, alpha=0.4, lw=0, interpolate=True)
        e.plot(t, r["DA"], color=MARQUAGE, lw=1.1)
        e.axhline(0, color=POUSSIERE, lw=0.7)
        e.text(1.0, 1.02, "< 0 oversteer", transform=e.transAxes, color=SUR, ha="right", va="bottom", fontsize=8)
        e.text(0.78, 1.02, "> 0 understeer", transform=e.transAxes, color=SOUS, ha="right", va="bottom",
               fontsize=8)

        self._curseurs = [ax.axvline(0, color=MARQUAGE, lw=0.8, alpha=0.7, animated=True) for ax in
                          (a["vitesse"], a["adherence"], a["difference"])]
        self._animes = self._art_voiture + self._pts_pneus + self._curseurs
        self._fond = None
        t_fin = float(self.resultat["t"][self.i_fin])
        self.curseur_t.configure(to=t_fin or 1.0)
        self._placer(t_fin)

    def _ligne_seuil(self, v_part: float) -> None:
        if self.resultat is None or not math.isfinite(v_part):
            return
        v = self.axes["vitesse"]
        if v_part < v.get_ylim()[1]:
            v.axhline(v_part, color=QUEUE, lw=1, ls="--")
            v.text(0.005, v_part, f" loses grip from {v_part:.0f} km/h", color=QUEUE, va="bottom",
                   transform=v.get_yaxis_transform(), fontsize=7.5)
            self.canvas.draw_idle()

    # ------------------------------------------------------------------ animation
    def _placer(self, t_sim: float) -> None:
        """Puts the car, the cursors and the gauges at time t_sim."""
        r = self.resultat
        if r is None:
            return
        i = min(int(np.searchsorted(r["t"], t_sim)), self.i_fin)
        for art, pts in zip(self._art_voiture, _points_voiture(r["Gx"][i], r["Gy"][i], math.radians(r["theta"][i]),
                                                               math.radians(r["beta_deg"][i]), self.veh_sim)):
            art.set_xy(pts)
        coul = MARQUAGE
        if r["util_f"][i] >= 0.9 and r["DA"][i] > 0:
            coul = SOUS
        elif r["util_r"][i] >= 0.9 and r["DA"][i] < 0:
            coul = SUR
        if abs(r["delta"][i]) > 60:
            coul = QUEUE
        self._art_voiture[0].set_facecolor(coul)
        for c in self._curseurs:
            c.set_xdata([r["t"][i], r["t"][i]])
        self._pts_pneus[0].set_data([r["delta_f"][i]], [r["Ff"][i]])
        self._pts_pneus[1].set_data([r["delta_r"][i]], [r["Fr"][i]])
        self._dessiner_jauges(r["util_f"][i], r["util_r"][i])
        self._voyants_instant(i)
        self.l_temps.configure(text=f"t = {r['t'][i]:.1f} s")
        self.curseur_t.set(float(r["t"][i]))
        if self._fond is None:                 # first display: full draw (the background is saved)
            self.canvas.draw_idle()
        else:                                  # afterwards, only what moves is redrawn
            self.canvas.restore_region(self._fond)
            self._dessiner_animes()
            self.canvas.blit(self.fig.bbox)

    def _apres_dessin(self, _evt=None) -> None:
        if self.resultat is None or not self._animes:
            self._fond = None
            return
        self._fond = self.canvas.copy_from_bbox(self.fig.bbox)
        self._dessiner_animes()

    def _dessiner_animes(self) -> None:
        for art in self._animes:
            art.axes.draw_artist(art)

    def _voyants_instant(self, i: int) -> None:
        """Warning lights at step i; at the end of the simulation, the full verdict."""
        r = self.resultat
        if i >= self.i_fin:
            etat = set(self.voyants_final)
        elif abs(r["delta"][i]) > 60:
            etat = {"TAQ"}
        elif r["decolle"][i] >= 0.999:
            etat = {"REN"}
        elif r["DA"][i] < -0.05 and r["u_kmh"][i] > 5:
            etat = {"SUR"}
        elif r["DA"][i] > 0.05 and r["u_kmh"][i] > 5:
            etat = {"SOUS"}
        else:
            etat = set()
        if etat != self.etat_voyant:
            self.etat_voyant = etat
            self._dessiner_voyants()

    def animer(self, depuis: float = 0.0) -> None:
        if self.resultat is None:
            return
        self._anim = True
        self._anim_t0 = time.perf_counter() - depuis
        self.b_play.configure(text="❚❚")
        self._image_suivante()

    def _image_suivante(self) -> None:
        if not self._anim or self.resultat is None:
            return
        t_fin = float(self.resultat["t"][self.i_fin])
        t_sim = time.perf_counter() - self._anim_t0
        if t_sim >= t_fin:
            self._placer(t_fin)
            self.arreter_animation()
            return
        self._placer(t_sim)
        self.after(33, self._image_suivante)

    def arreter_animation(self) -> None:
        self._anim = False
        self.b_play.configure(text="▶")

    def basculer_animation(self) -> None:
        if self.resultat is None:
            return
        if self._anim:
            self.arreter_animation()
        else:
            t = float(self.curseur_t.get())
            self.animer(0.0 if t >= float(self.resultat["t"][self.i_fin]) - 1e-6 else t)

    def _glisser_temps(self, valeur) -> None:
        if self.resultat is not None:
            self.arreter_animation()
            self._placer(float(valeur))

    # ------------------------------------------------------------------ behaviour map
    def _changer_onglet(self) -> None:
        carte_visible = self.onglet.get() == ONGLET_CARTE
        self.arreter_animation()
        (self.canvas if carte_visible else self.canvas_carte).get_tk_widget().pack_forget()
        (self.canvas_carte if carte_visible else self.canvas).get_tk_widget().pack(fill="both", expand=True,
                                                                                   pady=(6, 0))
        if carte_visible:
            for w in self.controles_anim:
                w.pack_forget()
        else:
            self.l_temps.pack(side="right")
            self.curseur_t.pack(side="right", padx=8)
            self.b_play.pack(side="right")
        self._maj_carte()

    def _maj_carte(self) -> None:
        """Computes the map in the background (2 to 5 s) when the vehicle, manoeuvre, aids or duration change."""
        if not hasattr(self, "onglet") or self.onglet.get() != ONGLET_CARTE:
            return
        try:
            tf = min(max(float(self.tf.get().replace(",", ".")), 1.0), 20.0)
        except ValueError:
            tf = 10.0
        cle = (self.veh, MANOEUVRES[self.manoeuvre.get()], tf, self.abs.get(), self.expert.get())
        if cle == self.carte_cle:
            self._dessiner_carte()
            return
        self.carte_cle, self.carte = cle, None
        self._dessiner_carte()
        res = {}
        fil = threading.Thread(target=lambda: res.update(
            c=carte(cle[0], list(ROUTES), cle[1], V_CARTE, B_CARTE, tf=tf, abs_actif=cle[3],
                    contre_braquage=cle[4])), daemon=True)
        fil.start()

        def attendre():
            if fil.is_alive():
                self.after(100, attendre)
            elif self.carte_cle == cle:
                self.carte = res.get("c")
                self._dessiner_carte()
        self.after(100, attendre)

    def _dessiner_carte(self) -> None:
        fig = self.fig_carte
        fig.clear()
        g = fig.add_gridspec(1, 2, width_ratios=[1.45, 1])
        ax, ax2 = fig.add_subplot(g[0]), fig.add_subplot(g[1])
        route = ROUTES_NOMS[self.route.get()]
        ax.set_title(f"{self.veh.nom}, {self.manoeuvre.get().lower()}, {self.route.get().lower()} road"
                     + ("" if self.abs.get() else ", no aids") + (", expert driver" if self.expert.get() else ""))
        ax2.set_title("Entry speed at which the car loses grip")
        if self.carte is None:
            for a in (ax, ax2):
                a.tick_params(labelbottom=False, labelleft=False, length=0)
            ax.text(0.5, 0.5, "Computing the map…", transform=ax.transAxes, ha="center", va="center",
                    color=POUSSIERE, fontsize=11)
            self.canvas_carte.draw_idle()
            return
        cats = self.carte[route]
        idx = np.vectorize(CATEGORIES.index)(cats)
        dv, db = V_CARTE[1] - V_CARTE[0], B_CARTE[1] - B_CARTE[0]
        ax.imshow(idx, origin="lower", aspect="auto", interpolation="nearest",
                  cmap=ListedColormap([COUL_CAT[c] for c in CATEGORIES]), vmin=-0.5, vmax=len(CATEGORIES) - 0.5,
                  extent=[V_CARTE[0] - dv / 2, V_CARTE[-1] + dv / 2, B_CARTE[0] - db / 2, B_CARTE[-1] + db / 2])
        ax.grid(False)
        ax.set(xlabel="Entry speed (km/h)", ylabel="Wheel steering angle (°)")
        presentes = [c for c in CATEGORIES if np.any(cats == c)]
        ax.legend(handles=[Patch(facecolor=COUL_CAT[c], label=NOM_CAT[c]) for c in presentes],
                  loc="upper center", bbox_to_anchor=(0.5, -0.11), ncol=len(presentes), handlelength=1.1,
                  columnspacing=1.2)
        for nom, cle in ROUTES_NOMS.items():
            part = np.isin(self.carte[cle], PART)
            vlim = np.array([V_CARTE[np.flatnonzero(l)[0]] if l.any() else np.nan for l in part])
            ax2.plot(vlim, B_CARTE, color=COUL_ROUTE[cle], lw=2.6 if cle == route else 1.3,
                     alpha=1 if cle == route else 0.75, label=nom, marker="o" if cle == route else None, ms=3)
        ax2.set(xlabel="Entry speed (km/h)", ylabel="Wheel steering angle (°)",
                xlim=(0, V_CARTE[-1] + dv / 2), ylim=(B_CARTE[0] - db / 2, B_CARTE[-1] + db / 2))
        ax2.legend(loc="upper right", title="road", title_fontsize=7.5).get_title().set_color(POUSSIERE)
        ax2.text(0.02, 0.02, "left of the curve, the car keeps its grip", transform=ax2.transAxes,
                 color=POUSSIERE, fontsize=7.5)
        v, b = self.vitesse.get(), abs(self.roues.get())
        for a in (ax, ax2):
            a.plot(v, b, "o", ms=12, mfc="none", mec=MARQUAGE, mew=2, zorder=5)
            a.plot(v, b, "o", ms=3, color=MARQUAGE, zorder=5)
        ax.annotate("your settings", (v, b), xytext=(9, 9), textcoords="offset points", color=MARQUAGE, fontsize=8)
        self.canvas_carte.draw_idle()

    # ------------------------------------------------------------------ vehicle editor
    def ouvrir_editeur(self) -> None:
        if self._editeur is not None and self._editeur.winfo_exists():
            self._editeur.focus()
            return
        v = self.veh
        win = self._editeur = ctk.CTkToplevel(self, fg_color=ASPHALTE)
        win.title("Edit the vehicle")
        win.geometry("430x560+40+10")
        win.transient(self)
        ctk.CTkLabel(win, text=f"Based on: {v.nom}", font=(F_GRAS, 16), text_color=MARQUAGE,
                     anchor="w").pack(fill="x", padx=16, pady=(14, 0))
        bas = ctk.CTkFrame(win, fg_color="transparent")
        bas.pack(side="bottom", fill="x", padx=16, pady=(4, 14))
        resume = ctk.CTkLabel(win, text="", font=(F, 12), text_color=MARQUAGE, anchor="w", justify="left",
                              wraplength=390)
        resume.pack(side="bottom", fill="x", padx=16, pady=(4, 4))
        zone = ctk.CTkScrollableFrame(win, fg_color=ASPHALTE, scrollbar_button_color=GRAVIER)
        zone.pack(fill="both", expand=True, padx=8, pady=6)
        champs = {}
        trans = None

        def construire() -> Vehicule:
            L, rep = champs["L"].get(), champs["rep"].get() / 100
            m = champs["m"].get()
            return v.modifier(nom="Custom vehicle", m=m, Lf=L * (1 - rep), Lr=L * rep,
                              Iz=v.Iz * (m / v.m) * (L / v.L) ** 2, h=champs["h"].get(), voie=champs["voie"].get(),
                              Cf=champs["Cf"].get(), Cr=champs["Cr"].get(), roulis_av=champs["roulis"].get() / 100,
                              freinage_av=champs["frein"].get() / 100, acc_max=champs["acc"].get(),
                              puissance=champs["P"].get(),
                              transmission=TRANSMISSIONS[trans.get()] if trans else v.transmission, image=None,
                              description="Set up in the editor.")

        def maj_resume():
            if len(champs) < 11:
                return
            w = construire()
            tend = ("understeers (ξ1 > 0)" if w.xi1 > 0 else
                    f"oversteers (ξ1 < 0), unstable above {w.u_crit() * 3.6:.0f} km/h")
            resume.configure(text=f"Tendency in the linear range: {tend}.\n"
                                  f"The inner wheel lifts at {w.ay_renversement / 9.81:.2f} g.")

        for cle, titre, de, a, pas, val, unite, fmt in (
                ("m", "Mass", 100, 4000, 10, v.m, "kg", "{:.0f}"),
                ("rep", "Weight on the front", 30, 70, 1, 100 * v.repartition_av, "%", "{:.0f}"),
                ("L", "Wheelbase", 1.0, 4.5, 0.01, v.L, "m", "{:.2f}"),
                ("h", "Centre of gravity height", 0.3, 1.0, 0.01, v.h, "m", "{:.2f}"),
                ("voie", "Track width", 0.8, 2.0, 0.01, v.voie, "m", "{:.2f}"),
                ("Cf", "Front cornering stiffness", 20000, 300000, 1000, v.Cf, "N/rad", "{:,.0f}"),
                ("Cr", "Rear cornering stiffness", 20000, 300000, 1000, v.Cr, "N/rad", "{:,.0f}"),
                ("roulis", "Lateral load transfer taken by the front", 25, 75, 1, 100 * v.roulis_av, "%", "{:.0f}"),
                ("frein", "Braking on the front", 40, 80, 1, 100 * v.freinage_av, "%", "{:.0f}"),
                ("acc", "Maximum acceleration (torque)", 1, 12, 0.1, v.acc_max, "m/s²", "{:.1f}"),
                ("P", "Engine power", 10, 500, 1, min(v.puissance, 500), "kW", "{:.0f}")):
            champs[cle], _maj = self._curseur(zone, titre, de, a, pas, val, unite, maj_resume, fmt)
        self._titre(zone, "Driven wheels")
        trans = self._segments(zone, list(TRANSMISSIONS), lambda _v: maj_resume())
        trans.set(next(k for k, t in TRANSMISSIONS.items() if t == v.transmission))
        trans.pack(fill="x")

        def appliquer():
            w = construire()
            self.vehicules[w.nom] = w
            self.menu_veh.configure(values=list(self.vehicules))
            self.choisir_vehicule(w.nom)
            win.destroy()

        ctk.CTkButton(bas, text="Cancel", width=100, height=36, font=(F_GRAS, 13), fg_color=PANNEAU,
                      hover_color=GRAVIER, border_width=1, border_color=GRAVIER, text_color=MARQUAGE,
                      command=win.destroy).pack(side="left")
        ctk.CTkButton(bas, text="Use this vehicle", height=36, font=(F_GRAS, 13), fg_color=LANCER,
                      hover_color="#38B56B", command=appliquer).pack(side="right")
        self._appliquer_editeur = appliquer
        maj_resume()
        win.after(200, win.lift)

    # ------------------------------------------------------------------ clear, save
    def effacer(self) -> None:
        self.arreter_animation()
        self.resultat = None
        self._animes, self._fond = [], None
        self._axes_vides()
        for ax in list(self.axes.values()) + [self.ax_braq]:
            ax.tick_params(labelbottom=False, labelleft=False, labelright=False, length=0)
        self.ax_braq.set_ylabel("")
        self.axes["position"].text(0.5, 0.5, "Set up the car and the road,\nthen press Run.",
                                   transform=self.axes["position"].transAxes, ha="center", va="center",
                                   color=POUSSIERE, fontsize=11)
        self.etat_voyant = set()
        if hasattr(self, "toile"):
            self._dessiner_voyants()
            self._dessiner_jauges()
            self._afficher_message("Ready. Press Run.")
        self.l_temps.configure(text="")
        self.curseur_t.set(0)
        self.canvas.draw_idle()

    def menu_enregistrer(self) -> None:
        m = tk.Menu(self, tearoff=0, bg=PANNEAU, fg=MARQUAGE, activebackground=GRAVIER, activeforeground=MARQUAGE,
                    font=(F, 11), bd=0)
        if self.resultat is not None:
            for cle, titre in TITRES.items():
                m.add_command(label=titre, command=lambda c=cle: self.enregistrer([c]))
            m.add_separator()
            m.add_command(label="All plots", command=lambda: self.enregistrer(list(TITRES)))
            m.add_command(label="Full view", command=lambda: self.enregistrer([]))
        if self.carte is not None:
            m.add_command(label=ONGLET_CARTE, command=lambda: self.enregistrer(["carte"]))
        if m.index("end") is None:
            self._afficher_message("Run a simulation first to be able to save the plots.", QUEUE)
            return
        m.tk_popup(self.b_save.winfo_rootx(), self.b_save.winfo_rooty() + self.b_save.winfo_height())

    def enregistrer(self, cles: list[str]) -> None:
        SORTIE.mkdir(exist_ok=True)
        veh = "".join(ch for ch in self.veh.nom.lower().replace(" ", "_") if ch.isalnum() or ch == "_")
        scen = MANOEUVRES[self.manoeuvre.get()]
        if cles == ["carte"]:
            p = SORTIE / f"{veh}_{scen}_map.png"
            self.fig_carte.savefig(p, dpi=170)
            self._afficher_message("Saved in resultats/: " + p.name, MARQUAGE)
            return
        base = f"{veh}_{ROUTES_NOMS[self.route.get()]}_{scen}_{self.vitesse.get():g}kmh_{self.roues.get():g}deg"
        rendu = self.canvas.get_renderer()
        noms = []
        if not cles:
            p = SORTIE / f"{base}_full.png"
            self.fig.savefig(p, dpi=170)
            noms.append(p.name)
        for c in cles:
            box = self.axes[c].get_tightbbox(rendu)
            if c == "vitesse":
                box = Bbox.union([box, self.ax_braq.get_tightbbox(rendu)])
            box = box.transformed(self.fig.dpi_scale_trans.inverted()).padded(0.08)
            p = SORTIE / f"{base}_{c}.png"
            self.fig.savefig(p, dpi=170, bbox_inches=box)
            noms.append(p.name)
        self._afficher_message("Saved in resultats/: " + (noms[0] if len(noms) == 1 else f"{len(noms)} images"),
                               MARQUAGE)

    def quitter(self) -> None:
        self._anim = False
        self.quit()
        self.destroy()


if __name__ == "__main__":
    Simulateur().mainloop()

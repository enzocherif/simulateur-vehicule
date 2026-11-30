# Simulateur de dynamique du véhicule : sous-virage, survirage, tête-à-queue

Projet SYSMER 2A / 3A, Camille Berta et Enzo Cherif.

Le projet part du compte rendu de dynamique du véhicule ([`rapport/`](rapport/)) et de l'application MATLAB écrite en
2A. La version actuelle est un simulateur en Python ([`python/`](python/)). Il reprend le modèle bicyclette du
rapport et ajoute ce qu'il faut pour suivre une voiture jusqu'à la perte de contrôle : des pneus non linéaires,
les transferts de charge, le freinage et l'accélération, les aides à la conduite et un conducteur qui contre-braque.

Ce document présente le modèle, ses équations et les résultats. Le mode d'emploi détaillé est dans
[`python/README.md`](python/README.md).

![Interface du simulateur : BMW M4 CS sans aides, conducteur expert en glissade](docs/figures/10_appli_m4cs.png)

*L'interface pendant une accélération en sortie de virage avec la BMW M4 CS, sans aides. L'arrière décroche vers
7,5 s. Le conducteur expert contre-braque jusqu'à −30° et rattrape la voiture.*

## Sommaire

1. [Modèle bicyclette](#1-modèle-bicyclette)
2. [Équations du mouvement](#2-équations-du-mouvement)
3. [Stabilité en régime linéaire](#3-stabilité-en-régime-linéaire)
4. [Pneumatiques](#4-pneumatiques)
5. [Charges sur les roues et renversement](#5-charges-sur-les-roues-et-renversement)
6. [Freinage, moteur et aides à la conduite](#6-freinage-moteur-et-aides-à-la-conduite)
7. [Conducteur expert](#7-conducteur-expert)
8. [Manœuvres et critères](#8-manœuvres-et-critères)
9. [Véhicules](#9-véhicules)
10. [Vérification du modèle](#10-vérification-du-modèle)
11. [Résultats](#11-résultats)
12. [Limites](#12-limites)
13. [Organisation du dépôt](#13-organisation-du-dépôt)

## 1. Modèle bicyclette

Les deux roues de chaque essieu sont regroupées en une seule, au milieu de l'essieu. Le véhicule est un corps
rigide qui se déplace dans le plan, avec trois degrés de liberté : avancer, déraper, tourner sur lui-même.

![Modèle bicyclette vu de dessus](docs/figures/01_schema_bicyclette.png)

| Symbole | Signification |
|---|---|
| $u$ | vitesse du centre de gravité G |
| $\delta$ | dérive du véhicule : angle entre la vitesse de G et l'axe du véhicule |
| $\delta_f$, $\delta_r$ | angles de dérive des pneus avant (en A) et arrière (en B) |
| $\beta$ | braquage des roues avant |
| $\theta$, $\dot\theta$ | cap et vitesse de lacet |
| $L_f$, $L_r$, $L = L_f + L_r$ | distances de G à l'essieu avant et à l'essieu arrière ; empattement |
| $m$, $I_z$ | masse et moment d'inertie autour de l'axe vertical passant par G |
| $C_f$, $C_r$ | rigidités de dérive des essieux avant et arrière |
| $F_f$, $F_r$ | forces latérales des pneus avant et arrière |
| $F_{xf}$, $F_{xr}$ | forces longitudinales (freinage ou traction) |
| $h$, $v$ | hauteur du centre de gravité, voie (écartement des roues) |
| $\mu$ | adhérence de la route : 1 sur sec, 0,7 mouillé, 0,3 neige, 0,1 verglas |

## 2. Équations du mouvement

### Ce que fait le rapport

Le rapport applique le principe fondamental de la dynamique et suppose les angles petits. Il obtient :

$$
\ddot\theta = \frac{L_f F_f - L_r F_r}{I_z}, \qquad
\dot\delta = \frac{F_r + F_f}{m u} - \dot\theta \qquad (8)
$$

$$
\delta_f = \delta + \frac{L_f\dot\theta}{u} - \beta, \qquad
\delta_r = \delta - \frac{L_r\dot\theta}{u} \qquad (11,\ 12)
$$

Avec des pneus linéaires, $F_f = -C_f\,\delta_f$ et $F_r = -C_r\,\delta_r$ (13), le système devient linéaire :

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

### Ce que calcule le simulateur

Pour aller jusqu'au tête-à-queue, la dérive dépasse largement 10° : l'hypothèse des petits angles ne tient plus.
Le simulateur garde donc les sinus et les cosinus. La vitesse $u$ devient une variable, car la voiture freine et
accélère.

Les angles de dérive des pneus viennent directement de la vitesse de chaque essieu :

$$
\delta_f = \operatorname{atan2}\left(u\sin\delta + L_f\dot\theta,\ u\cos\delta\right) - \beta,
\qquad
\delta_r = \operatorname{atan2}\left(u\sin\delta - L_r\dot\theta,\ u\cos\delta\right)
$$

Les forces des pneus sont projetées dans le repère du véhicule. La roue avant est tournée de $\beta$, et l'air
freine la voiture ($F_{aero}$, partie 6) :

$$
F_X = F_{xf}\cos\beta - F_f\sin\beta + F_{xr} - F_{aero},
\qquad
F_Y = F_{xf}\sin\beta + F_f\cos\beta + F_r
$$

$$
M_z = L_f\left(F_f\cos\beta + F_{xf}\sin\beta\right) - L_r F_r
$$

Le principe fondamental, écrit dans le repère de la vitesse, donne les trois équations intégrées par le simulateur :

$$
\boxed{\
\dot u = \frac{F_X\cos\delta + F_Y\sin\delta}{m},
\qquad
\dot\delta = \frac{-F_X\sin\delta + F_Y\cos\delta}{m u} - \dot\theta,
\qquad
\ddot\theta = \frac{M_z}{I_z}
\ }
$$

Avec $F_X = 0$, la deuxième équation redonne l'équation (7) du rapport :

$$
\dot\delta = \frac{F_r\cos\delta + F_f\cos(\beta+\delta)}{m u} - \dot\theta \qquad (7)
$$

Linéarisées, ces équations redonnent le système (15).

La position s'obtient en intégrant la vitesse dans le repère de la route :

$$
\dot x_G = u\cos(\theta + \delta), \qquad \dot y_G = u\sin(\theta + \delta)
$$

L'intégration utilise un schéma d'Euler explicite, avec un pas de 1 ms par défaut. En dessous de 5 km/h, la
voiture suit un modèle cinématique (roulement sans glissement), car le terme en $1/u$ diverge à l'arrêt.

## 3. Stabilité en régime linéaire

C'est l'analyse de la partie 4 du rapport. La voiture est stable si les deux valeurs propres de $A$ ont une
partie réelle négative, donc si :

$$
\lambda_1 + \lambda_2 = -\frac{C_f L_f^2 + C_r L_r^2}{u I_z} - \frac{C_f + C_r}{m u} < 0
\qquad (19)
$$

$$
\lambda_1\lambda_2 = \frac{L^2 C_f C_r + m u^2\,(L_r C_r - L_f C_f)}{m u^2 I_z} > 0
\qquad (20)
$$

La somme est toujours négative. Le signe du produit dépend de :

$$
\xi_1 = L_r C_r - L_f C_f
$$

- Si $\xi_1 > 0$, la voiture est sous-vireuse et toujours stable en régime linéaire.
- Si $\xi_1 < 0$, la voiture est survireuse et devient instable au-delà de :

$$
u_{crit} = \sqrt{\frac{L^2 C_f C_r}{m\,(L_f C_f - L_r C_r)}} \qquad (21)
$$

En régime établi, la vitesse de lacet obtenue pour un braquage $\beta$ vaut :

$$
\frac{\dot\theta}{\beta} = \frac{u}{L + K u^2},
\qquad
K = \frac{m\,(L_r C_r - L_f C_f)}{C_f C_r L}
$$

$K$ est le gradient de sous-virage. Une voiture sous-vireuse ($K > 0$) tourne de moins en moins quand la vitesse
augmente. Pour une voiture survireuse ($K < 0$), le dénominateur s'annule à $u_{crit}$.

Cette analyse ne vaut que tant que les pneus restent dans leur zone linéaire. Une voiture avec $\xi_1 > 0$ peut
quand même partir en survirage si l'arrière perd son adhérence au freinage ou à l'accélération. Les parties
suivantes ajoutent ces effets.

## 4. Pneumatiques

### Force latérale : modèle de Fiala

Le rapport utilise un pneu linéaire, $F = -C\,\delta$, sans limite. Un vrai pneu sature : sa force plafonne à
$\mu F_z$. Le simulateur utilise le modèle de la brosse de Fiala, avec $x = \tan\delta_i$ et
$x_{max} = 3F_{y,max}/C$ :

$$
F_y =
\begin{cases}
-C\,x + \dfrac{C^2}{3F_{y,max}}\,|x|\,x - \dfrac{C^3}{27F_{y,max}^2}\,x^3 & \text{si } |x| < x_{max}\\[2ex]
-F_{y,max}\,\operatorname{sign}(x) & \text{sinon}
\end{cases}
$$

Pour les petits angles, la pente vaut $C$, comme dans le rapport. La force atteint ensuite son maximum
$F_{y,max}$, qui dépend de la route.

### Cercle de friction

Un pneu ne peut pas à la fois freiner fort et tenir le virage. La force totale reste dans un cercle de rayon
$\mu F_z$ :

$$
F_{y,max} = \sqrt{(\mu F_z)^2 - F_x^2}
$$

![Courbe de Fiala et cercle de friction](docs/figures/02_pneu_fiala_cercle.png)

### Sensibilité à la charge

Un pneu plus chargé adhère un peu moins par kilo. Pour une roue de charge $F_{z,i}$ et de charge statique
$F_{z0,i}$, l'adhérence vaut $\mu F_{z,i}\left(1 + e - e\,F_{z,i}/F_{z0,i}\right)$, avec $e = 0{,}15$. La rigidité
de dérive suit la charge de l'essieu : $C = C_0\,(F_z/F_{z0})^{0,7}$.

Les deux roues d'un essieu, chargées $F_z/2 \pm \Delta F$, donnent ensemble :

$$
\text{capacité} = \mu\left[F_z(1+e) - e\,\frac{F_z^2/2 + 2\,\Delta F^2}{F_{z0}/2}\right]
$$

Le transfert latéral $\Delta F$ fait donc perdre de l'adhérence à l'essieu. C'est pour cela que l'essieu qui
reprend le plus de roulis décroche en premier.

## 5. Charges sur les roues et renversement

**Transfert longitudinal.** Au freinage, la charge passe de l'arrière vers l'avant :

$$
F_{zf} = F_{z0f} - \frac{m\,a_x h}{L}, \qquad F_{zr} = F_{z0r} + \frac{m\,a_x h}{L}
$$

Freiner allège l'arrière, qui peut alors décrocher : c'est le survirage au freinage.

**Transfert latéral.** En virage, la charge passe des roues intérieures vers les roues extérieures. La part
reprise par l'avant, $r_f$, dépend des barres antiroulis :

$$
\Delta F_f = \frac{m\,|a_y|\,h\,r_f}{v}, \qquad \Delta F_r = \frac{m\,|a_y|\,h\,(1-r_f)}{v}
$$

**Renversement.** La roue intérieure d'un essieu décolle quand $\Delta F$ atteint la moitié de la charge de cet
essieu. Pour la voiture entière, ce serait à $a_y = g\,v/(2h)$. Ici, chaque essieu reçoit sa part du transfert
pour sa part du poids, donc l'essieu le moins favorisé décolle en premier :

$$
a_{y,renv} = \frac{g\,v}{2h}\,\min\left(\frac{F_{z0f}/mg}{r_f},\ \frac{F_{z0r}/mg}{1 - r_f}\right)
$$

Le simulateur déclare un renversement quand une roue reste décollée au moins 0,3 s.

## 6. Freinage, moteur et aides à la conduite

**Conducteur.** Un régulateur suit la vitesse demandée $u_c$ :

$$
a_{x,d} = \max\big(k_v\,(u_c - u) + \dot u_c,\ -g\big), \qquad k_v = 2\ \text{s}^{-1}
$$

**Moteur et air.** La force demandée est limitée par le couple (accélération maximale $a_{max}$ du véhicule) et
par la puissance $P$, avec 15 % de pertes dans la transmission. Le conducteur compense la résistance de l'air :

$$
F_{aero} = \tfrac12\,\rho\,S C_x\,u^2,
\qquad
F_x = \min\left(m\,a_{x,d} + F_{aero},\ m\,a_{max},\ \frac{0{,}85\,P}{u}\right)
$$

$F_x$ est réparti entre les essieux. Au freinage, la répartition dépend du véhicule (55 à 70 % sur l'avant). À
l'accélération, elle dépend de la transmission : traction, propulsion, ou 4x4 à 40/60.

**Avec les aides (ABS, antipatinage, ESP).**

- L'ABS limite le freinage à 90 % de la capacité de l'essieu avant et à 60 % de celle de l'arrière, pour garder du
  guidage à l'arrière.
- L'antipatinage et l'ESP limitent la traction pour laisser au pneu la force latérale dont le virage a besoin :

$$
F_{x,max} = \sqrt{(0{,}9\,\text{cap})^2 - F_{y,besoin}^2}, \qquad
F_{y,besoin,f} = m\,|a_y|\,\frac{L_r}{L}, \qquad F_{y,besoin,r} = m\,|a_y|\,\frac{L_f}{L}
$$

**Sans les aides.**

| Situation | Force longitudinale | Force latérale restante |
|---|---|---|
| Roue bloquée (freinage trop fort) | $-0{,}85\ \text{cap}$ | $0{,}05\ \text{cap}$ |
| Roue qui patine (accélération trop forte) | $+0{,}85\ \text{cap}$ | $0{,}3\ \text{cap}$ |

Dans les deux cas, le pneu ne guide presque plus. Si cela arrive à l'arrière, la voiture part en tête-à-queue.

## 7. Conducteur expert

Avec l'option « conducteur expert », le braquage n'est plus imposé. Le conducteur réagit comme un pilote.

**Il contre-braque.** Il garde les roues avant dans la direction où va l'avant de la voiture,
$\varphi_f = \operatorname{atan2}(u\sin\delta + L_f\dot\theta,\ u\cos\delta)$, à l'angle près où le pneu
donne 90 % de sa force :

$$
\beta_d = \operatorname{clip}\left(\beta_{consigne},\ \varphi_f - \alpha_{lim},\ \varphi_f + \alpha_{lim}\right),
\qquad \alpha_{lim} = \arctan\frac{1{,}6\,F_{y,max}}{C_f}
$$

Le braquage est limité à ±35° aux roues. Les mains tournent au plus à 40°/s aux roues, soit environ 720°/s au
volant.

**Il dose les pédales.** Il relâche l'accélérateur ou le frein quand la dérive dépasse 10°, et lâche complètement
à 20° :

$$
F_x \leftarrow F_x \cdot \operatorname{clip}\left(2 - \frac{|\delta|}{10^\circ},\ 0,\ 1\right)
$$

## 8. Manœuvres et critères

Chaque manœuvre commence par un virage. Le braquage monte progressivement :

$$
\beta(t) = \beta_0\,\frac{t/4}{\sqrt{1 + (t/4)^2}}
$$

| Manœuvre | Ce qui se passe |
|---|---|
| Virage normal | vitesse et braquage constants |
| Freinage d'urgence en virage | à partir de 6 s, le conducteur demande 0,8 g de décélération |
| Accélération en sortie de virage | à partir de 6 s, il accélère à fond ; la demande monte en 2 s |
| Évitement | à partir de 6 s, le braquage double |
| Guidonnage | à partir de 5 s, le braquage oscille à 0,5 Hz |
| Vitesse constante | ligne droite, avec un coup de volant entre 5 et 13 s |

**Sous-virage ou survirage.** Le rapport compare les angles de dérive des deux essieux :

$$
DA = |\delta_f| - |\delta_r|
$$

Si $DA > 0$, l'avant dérive plus et la voiture sous-vire. Si $DA < 0$, l'arrière dérive plus et elle survire. Le
verdict utilise la moyenne de $DA$ sur la seconde moitié du virage.

**Glisse d'un essieu.** Un essieu glisse quand il utilise au moins 90 % de sa force latérale disponible pendant
au moins 0,3 s.

| Catégorie | Critère |
|---|---|
| sous-virage, survirage | signe de $DA$, aucun essieu ne glisse |
| l'avant glisse, l'arrière glisse | l'essieu sature pendant au moins 0,3 s |
| tête-à-queue | $\lvert\delta\rvert > 80^\circ$ : la voiture est en travers |
| renversement | une roue intérieure décolle pendant au moins 0,3 s |

## 9. Véhicules

Les masses, les dimensions, les puissances et les SCx viennent des fiches techniques. Les rigidités de dérive,
l'inertie et la hauteur du centre de gravité ne sont pas publiées par les constructeurs. Elles sont estimées
d'après la taille des pneus et les ordres de grandeur de la littérature.

| Véhicule | m (kg) | L (m) | poids sur l'avant | h (m) | $C_f$ / $C_r$ (kN/rad) | P (kW) | transmission | $\xi_1$ | décolle à |
|---|---|---|---|---|---|---|---|---|---|
| Quad MF400H (rapport) | 414 | 1,28 | 55 % | 0,60 | 70 / 63 | 21 | propulsion | +3 973 | 0,72 g |
| Mercedes Classe S | 2 000 | 3,04 | 52 % | 0,58 | 140 / 150 | 235 | propulsion | +35 500 | 1,20 g |
| Renault Twingo I | 865 | 2,35 | 62 % | 0,56 | 63 / 46 | 40 | traction | +10 749 | 1,20 g |
| VW Coccinelle 1303 | 950 | 2,42 | 42 % | 0,55 | 55 / 69 | 37 | propulsion, moteur arrière | −7 066 | 1,02 g |
| Ford Mustang GT V8 | 1 820 | 2,72 | 53 % | 0,53 | 142 / 145 | 330 | propulsion | +27 499 | 1,46 g |
| BMW M4 CS (F82) | 1 655 | 2,81 | 52 % | 0,48 | 144 / 152 | 338 | propulsion | +28 570 | 1,57 g |
| Porsche 911 Carrera (992) | 1 580 | 2,45 | 39 % | 0,47 | 103 / 185 | 283 | propulsion, moteur arrière | +22 834 | 1,45 g |
| Dacia Duster 4x4 | 1 400 | 2,67 | 58 % | 0,65 | 104 / 90 | 84 | 4x4 | +22 782 | 1,16 g |
| Renault Master L2H2 chargé | 3 500 | 3,68 | 45 % | 0,95 | 185 / 260 | 120 | traction | +56 150 | 0,83 g |

Seule la Coccinelle a $\xi_1 < 0$. En régime linéaire, elle devient instable au-delà de 207 km/h.

**La Mercedes du rapport.** Le rapport utilisait $C_f = 75\,000$ N/rad, $C_r = 65\,000$ N/rad,
$I_z = 1\,750$ kg·m² et $L = 2{,}85$ m. Avec ces valeurs, $\xi_1 < 0$ : la Mercedes serait survireuse et instable
au-delà de 154 km/h. Une berline de deux tonnes en pneus larges a plutôt $C \approx 140\,000$ N/rad à l'avant, un
peu plus à l'arrière, et $I_z \approx 4\,000$ kg·m². Avec ces valeurs, elle est sous-vireuse, comme toutes les
berlines de série. Les valeurs du rapport servent encore dans la partie 10, pour vérifier l'équation (21).

## 10. Vérification du modèle

### Régime linéaire et vitesse critique

![Validation du régime linéaire](docs/figures/03_validation_lineaire.png)

**À gauche : gain en lacet en régime établi, pour 0,3° de braquage.** Les points sont les simulations, les traits
la formule $u/(L + K u^2)$.

- L'écart est inférieur à 1 % jusqu'à 100 km/h.
- Il atteint 4 % à 180 km/h. Ce n'est pas une erreur : à 0,2 g, la courbe de Fiala commence déjà à s'incliner,
  ce que le pneu linéaire du rapport ignore.
- Le gain de la Coccinelle, survireuse, monte beaucoup plus vite, comme prévu.

**À droite : valeurs propres de la Mercedes avec les valeurs du rapport.** Elles sont calculées sur le modèle
complet, linéarisé numériquement autour de la ligne droite. La plus grande change de signe à 154 km/h.
L'équation (21) donne 154,5 km/h.

### Renversement

![Transfert de charge en virage stabilisé](docs/figures/09_renversement.png)

En virage stabilisé, le transfert de charge simulé suit la formule de la partie 5 à 1 % près, pour tous les
véhicules.

### Autres contrôles

| Contrôle | Résultat |
|---|---|
| Freinage d'urgence, 0,8 g demandés | 0,78 g, avec un pas de calcul de 1 ms comme de 4 ms |
| Accélération latérale maximale | $\mu g$ à quelques % près, sur les 4 routes |
| 10 → 100 km/h, Twingo | 13,0 s simulées ; la fiche donne 14,6 s de 0 à 100 km/h |
| Vitesse maximale, Twingo | 159 km/h simulés pour 150 km/h annoncés |
| Carte des comportements comparée aux simulations une à une | même catégorie dans 479 cas sur 480 |

## 11. Résultats

### Trajectoires en virage

![Trajectoires de cinq véhicules](docs/figures/04_trajectoires.png)

Même virage, 3° de braquage, pour cinq véhicules.

- **Sur route sèche à 80 km/h.**
  - La Twingo, la M4 CS et le Master sous-virent et élargissent leur trajectoire.
  - La Coccinelle, avec son moteur en porte-à-faux arrière, survire puis part en tête-à-queue.
  - Le quad, léger et haut, part aussi en tête-à-queue.
- **Sur route mouillée à 70 km/h.** La Coccinelle glisse de l'arrière, mais sans partir en travers.

### Vitesse de décrochage

![Vitesse à laquelle chaque véhicule décroche](docs/figures/05_vitesse_decrochage.png)

Vitesse d'entrée à partir de laquelle un essieu glisse, pour un virage à 3° de braquage.

- La vitesse de décrochage baisse à peu près comme $\sqrt{\mu}$. La force latérale disponible est proportionnelle
  à $\mu$, et la force centrifuge à $u^2$.
- Presque tous les véhicules décrochent par l'avant : ils sont sous-vireurs.
- La Coccinelle décroche par l'arrière.
- Sur route sèche, le quad se renverse avant que ses pneus ne glissent.

### Cartes des comportements

![Cartes des comportements](docs/figures/06_cartes_comportement.png)

Chaque carte rassemble 570 simulations sur route sèche : 38 vitesses × 15 braquages.

- **Mercedes en virage.** Elle reste sous-vireuse partout. Au-delà de la limite, c'est l'avant qui glisse et la
  voiture tire tout droit.
- **Coccinelle en virage.** Elle survire dès les basses vitesses, puis part en tête-à-queue au-delà de 55 à
  115 km/h selon le braquage.
- **Mercedes, freinage d'urgence en virage.** Le freinage reporte la charge sur l'avant. L'arrière, allégé,
  décroche : la même voiture part en tête-à-queue au-delà de 55 à 120 km/h selon le braquage. Une voiture
  sous-vireuse en régime linéaire peut donc survirer. C'est ce que la théorie de la partie 3 ne peut pas prévoir.

### Freinage d'urgence en virage : rôle de l'ABS

![Mercedes, freinage en virage avec et sans ABS](docs/figures/07_freinage_en_virage.png)

Mercedes à 70 km/h sur route mouillée ($\mu = 0{,}7$), freinage de 0,8 g à partir de 6 s.

- **Avec l'ABS**, les roues ne bloquent pas. La voiture ralentit en gardant sa direction.
- **Sans ABS**, les roues bloquent. Les pneus arrière ne guident plus, et la dérive part jusqu'au tête-à-queue en
  3 s.

### BMW M4 CS sans aides : survirage de puissance

![M4 CS en accélération en sortie de virage](docs/figures/08_m4cs_sans_aides.png)

Accélération à fond en sortie de virage, à 60 km/h et 4° de braquage, sur route sèche. Les 338 kW passent par les
seules roues arrière.

- **Avec les aides**, l'antipatinage coupe la puissance. La voiture reste sous-vireuse.
- **Sans les aides**, les roues arrière patinent vers 7,5 s. L'arrière décroche et la voiture part en
  tête-à-queue en une seconde.
- **Avec le conducteur expert**, il contre-braque jusqu'à −30° et lâche l'accélérateur. La dérive culmine à 36°
  puis revient : la glissade est rattrapée.

## 12. Limites

- **Paramètres estimés.** Les rigidités de dérive, l'inertie et la hauteur du centre de gravité sont estimées. Les
  résultats sont des ordres de grandeur, pas des mesures.
- **Même adhérence pour tous les pneus.** Sur route sèche, tous les pneus ont $\mu = 1$, alors que les pneus sport
  accrochent davantage. Les grosses propulsions (M4 CS, Mustang, 911) sont donc 30 à 40 % plus lentes que leur
  fiche au 0-100 km/h, car leur traction est limitée par l'adhérence.
- **Modèle bicyclette.** Il n'y a ni roulis dynamique ni suspension : le transfert de charge est instantané. Il n'y
  a pas de différentiel, et les deux roues d'un essieu ont le même angle de dérive.
- **Aides simplifiées.** L'ESP se résume à une limitation de la traction. Il ne freine pas une roue pour redresser
  la voiture.
- **Conducteur expert limité.** Il contre-braque et dose les pédales, mais il ne suit pas une trajectoire.

## 13. Organisation du dépôt

| Dossier | Contenu |
|---|---|
| [`python/`](python/) | Simulateur Python : modèle (`vehicule.py`), interface (`app_virage.py`), étude de tous les véhicules (`etude_virage.py`), figures de ce document (`figures_rapport.py`) |
| [`docs/figures/`](docs/figures/) | Figures de ce document |
| [`rapport/`](rapport/) | Compte rendu de dynamique du véhicule et présentation « Stratégie d'évitement » |
| [`app-finale/`](app-finale/) | Application MATLAB finale (`Simu.mlapp`) |
| [`versions-2A/`](versions-2A/) | Versions MATLAB successives écrites en 2A |

### Lancer le simulateur

Sous Windows :

```powershell
cd python
python -m venv .venv
.\.venv\Scripts\pip install numpy matplotlib pillow customtkinter
.\.venv\Scripts\python app_virage.py                 # interface
.\.venv\Scripts\python etude_virage.py --braquage 3  # étude de tous les véhicules
.\.venv\Scripts\python figures_rapport.py            # régénère les figures de ce document
```

Les photos des véhicules viennent de Wikimedia Commons, sous licence CC BY ou CC BY-SA. Leurs auteurs sont cités
dans [`python/README.md`](python/README.md#crédits-photos).

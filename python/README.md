# Simulateur survirage / sous-virage — version Python

Modèle bicyclette du rapport `rapport/CR_CHERIF_BERTA_DYNAMIQUE_VEHICULE.pdf` (équations 1 à 21), étendu pour
rester juste quand la voiture décroche. Il ne demande pas de licence MATLAB.

## Installation

```powershell
cd python
python -m venv .venv
.\.venv\Scripts\pip install numpy matplotlib pillow customtkinter
```

## Utilisation

```powershell
.\.venv\Scripts\python app_virage.py                               # interface : simulation animée et carte des comportements
.\.venv\Scripts\python etude_virage.py                             # balayage véhicule × route × vitesse
.\.venv\Scripts\python etude_virage.py --scenario freinage --braquage 8
.\.venv\Scripts\python etude_virage.py --cas mercedes neige 100    # un cas détaillé (6 graphes)
.\.venv\Scripts\python etude_virage.py --scenario acceleration --braquage 4 --cas m4cs sec 60 --sans-aides --expert
```

Scénarios : `virage`, `freinage`, `acceleration`, `evitement`, `guidonnage`, `vitesse_constante`.
Routes : `sec`, `mouille`, `neige`, `verglas`. Les sorties (CSV et PNG) vont dans `resultats/`.

## L'interface

- **Véhicule** : le quad et la Mercedes du projet, plus 7 modèles réels très différents : Renault Twingo I
  (petite traction), Volkswagen Coccinelle 1303 (moteur arrière, survireuse), Ford Mustang GT V8 et BMW M4 CS
  (propulsions puissantes), Porsche 911 992 (moteur arrière moderne), Dacia Duster 4x4, Renault Master chargé.
  Masse, empattement, voie, répartition, transmission et puissance viennent des fiches techniques ; Cf, Cr, Iz et
  la hauteur du centre de gravité ne sont pas publiés et sont estimés. Le bouton **Modifier** ouvre un éditeur :
  masse, répartition, empattement, hauteur du centre de gravité, voie, Cf, Cr, roulis, freinage, accélération,
  roues motrices. Il affiche en direct la tendance (ξ1) et le seuil de renversement.
- **Conducteur expert** (option) : il contre-braque et dose l'accélérateur ou le frein quand la voiture glisse.
  Sans lui, le volant suit la consigne et les pédales restent enfoncées.
- **Aides à la conduite** (ABS, antipatinage, ESP) : on peut les couper. Sans elles, un freinage fort bloque les
  roues et une accélération forte fait patiner les roues motrices.
- **Lancer** simule puis anime la voiture sur sa trajectoire, en temps réel. On peut la mettre en pause ou se
  déplacer dans le temps avec le curseur.
- **Barre du haut** : quatre voyants (sous-virage, survirage, tête-à-queue, renversement) qui suivent
  l'animation en direct, puis affichent le verdict à la fin, et deux jauges qui montrent l'adhérence utilisée à
  l'avant et à l'arrière à chaque instant.
- **5 graphiques** : trajectoire (colorée selon sous- ou survirage), vitesse et braquage, adhérence utilisée,
  pneus (point de fonctionnement sur la courbe du pneu), écart de dérive.
- **Carte des comportements** : environ 2 300 cas (38 vitesses × 15 braquages × 4 routes) calculés en 2 à 5 s, en arrière-plan.

## Modèle

- **Pneus non linéaires (brosse, Fiala).** Pour un petit angle, F = −C·α comme l'équation (13). Ensuite la force
  plafonne à la limite d'adhérence.
- **Route = adhérence μ** : 1 (sec), 0,7 (mouillé), 0,3 (neige), 0,1 (verglas).
- **Transfert de charge.** Au freinage, l'avant se charge (m·ax·h/L). En virage, les roues extérieures se chargent
  (m·ay·h/voie), réparti entre essieux par la raideur de roulis. Un pneu plus chargé adhère moins que
  proportionnellement (sensibilité à la charge), donc le transfert latéral réduit l'adhérence de l'essieu. La
  rigidité de dérive suit aussi la charge.
- **Cercle de friction.** Un pneu qui freine ou accélère a moins de force latérale disponible :
  Fy_max = √((μFz)² − Fx²).
- **Freinage et vitesse.** Un régulateur suit la vitesse demandée. Le freinage d'urgence demande 0,8 g à partir de
  6 s, réparti avant/arrière selon le véhicule. La décélération ne dépend plus du pas de temps.
- **Moteur et air.** La traction est limitée par l'adhérence, par le couple (acc_max) et par la puissance
  (F = 0,85 × P / V : 15 % de pertes dans la transmission). La résistance de l'air vaut ½ ρ SCx V². Dans la manœuvre
  « accélération en sortie de virage », le conducteur accélère à partir de 6 s, jusqu'au plancher en 2 s.
  Une roue qui patine garde 30 % de son guidage, une roue bloquée 5 %.
- **Aides.** Avec l'ABS, le freinage reste sous la limite. L'antipatinage et l'ESP coupent la puissance pour
  garder l'adhérence dont le virage a besoin. Sans aides, un freinage trop fort bloque les roues et une
  accélération trop forte fait patiner les roues motrices : dans les deux cas le pneu ne guide presque plus.
- **Renversement.** Une roue intérieure décolle quand le transfert latéral de son essieu atteint toute la charge
  de cet essieu. Pour la voiture entière ce serait g·voie / (2h) ; ici chaque essieu reçoit sa part du transfert
  (roulis) pour sa part du poids, donc l'essieu le moins favorisé décolle en premier. Quad : 0,72 g ; Master
  chargé : 0,83 g ; voitures : 1,0 à 1,6 g.
- Équations écrites sans hypothèse de petits angles, pour suivre la voiture jusqu'au tête-à-queue. Linéarisées,
  elles redonnent les équations (11) à (15) du rapport (écart < 0,001°).

## Critères

- **DA = |αf| − |αr|** : DA > 0 sous-virage, DA < 0 survirage. Moyenne sur la 2e moitié de la phase où la voiture
  roule et braque.
- **Un essieu décroche** quand sa force latérale atteint 90 % de ce que le pneu peut encore donner (après freinage),
  pendant au moins 0,3 s.
  - L'avant en premier : *l'avant glisse*, la voiture tire tout droit.
  - L'arrière en premier : *l'arrière glisse*, la voiture survire fort.
  - Les deux en même temps : le signe de DA tranche.
- **Tête-à-queue** quand la dérive |δ| dépasse 80° : la voiture est en travers. Au-delà de 90°, le calcul
  s'arrête.
- **Renversement** quand les roues intérieures décollent pendant au moins 0,3 s.
- **Théorie linéaire (rapport §4.2)** : ξ1 = Lr·Cr − Lf·Cf. Si ξ1 < 0, instable au-delà de
  u_crit = √(L²·Cf·Cr / (m·(Lf·Cf − Lr·Cr))), tant qu'aucun pneu ne glisse.

## Ce que montre le simulateur

- En virage stabilisé, la plupart des voitures finissent par **glisser de l'avant** à la limite. C'est voulu par
  les constructeurs, et le transfert de charge y contribue.
- La **Coccinelle** survire même en virage normal : à 3° sur route sèche, l'arrière glisse dès 70 km/h.
- Le **freinage en virage** fait partir l'arrière : il se décharge et perd de l'adhérence. La Mercedes, qui
  sous-vire en virage normal, survire si on freine (l'arrière glisse dès 74 km/h à 3° sur route sèche).
- **Accélérer en sortie de virage** avec une grosse propulsion (M4 CS, Mustang, 911) **sans aides** fait patiner
  les roues arrière : l'arrière décroche (survirage) puis la voiture part en tête-à-queue, dès 10 km/h pour la
  M4 CS. Avec les aides, la même manœuvre reste sous-vireuse.
- **Conducteur expert.** Il garde les roues avant dans la direction où va l'avant de la voiture, à l'angle où le
  pneu donne 90 % de sa force : quand l'arrière part, les roues suivent l'avant vers l'extérieur, c'est le
  contre-braquage (braquage limité à 35°, mains à 720°/s au volant). Au-delà de 10° de dérive, il relâche
  l'accélérateur ou le frein, plus rien à 20°. La M4 CS sans aides tient alors une glissade d'environ 2 s
  (dérive jusqu'à 36°, contre-braquage de 30°) au lieu de partir en tête-à-queue.
- **Mercedes** : le rapport utilisait Cf = 75 000, Cr = 65 000 N/rad, Iz = 1 750 kg·m², L = 2,85 m, ce qui la
  rendait survireuse (ξ1 < 0, instable au-delà de 154 km/h). Le simulateur utilise des valeurs plus réalistes pour
  une Classe S : Cf = 140 000, Cr = 150 000 N/rad, Iz = 4 000 kg·m², L = 3,04 m, h = 0,58 m. Elle est alors
  sous-vireuse (ξ1 = +35 500), comme la plupart des voitures de série.
- Sans ABS, un freinage fort bloque l'avant et la voiture va tout droit.
- Le **quad** se renverse avant de glisser sur route sèche (dès 52 km/h à 3° de braquage).

## Vérifications

Le rapport complet, avec les équations et les figures, est le [README à la racine du dépôt](../README.md).


- Régime linéaire : vitesse de lacet stabilisée conforme à la formule du rapport à moins de 1 % jusqu'à 100 km/h
  pour les 9 véhicules. L'écart monte à 4 % à 180 km/h, où la courbe du pneu de Fiala s'incline déjà.
- Vitesse critique : pour la Mercedes du rapport, les valeurs propres du modèle linéarisé changent de signe entre
  150 et 158 km/h ; l'équation (21) donne 154,5 km/h.
- Freinage : 0,78 g mesurés pour 0,8 g demandés, identique avec un pas de 1 ms ou 4 ms.
- Accélération latérale maximale : μ·g à quelques pour cent près sur les 4 routes.
- Décollage du quad en simulation à 0,72 g, comme prévu.
- La carte (calcul groupé, simple précision, pas adaptatif) et la simulation seule donnent la même catégorie dans
  479 cas sur 480.

**Limites connues.** Les grosses propulsions (M4 CS, Mustang, 911) sont 30 à 40 % plus lentes que leur fiche au
0-100 km/h : sur route sèche, tous les pneus ont μ = 1, alors que les pneus sport accrochent davantage. Le
conducteur expert ne fait que contre-braquer et doser : il ne suit pas une trajectoire. Cf, Cr, Iz et h sont
estimés.

## Différences avec Simulateur.m

Le code MATLAB d'origine contenait une faute de frappe dans `Coefficient()` : a21 = ((Cr·Lr − Cf·Lf)/(m·u²))**^-1**
au lieu de **− 1** (équation 15). Le « − 1 » vient de l'effet centripète. Avec l'inverse, le modèle divergeait dès
environ 40 à 50 km/h. Le script réduisait aussi Cf et Cr pendant le calcul (compteur `cpt`), ce qui n'est pas dans
le rapport.

## Crédits photos

Photos de Wikimedia Commons :
- `images/twingo.jpg` : Renault Twingo 1.2 (1993), Rutger van der Maar, CC BY 2.0
- `images/coccinelle.jpg` : VW 1303, Dietmar Rabich, CC BY-SA 4.0
- `images/mustang.jpg` : Ford Mustang GT (2018), Carfanatic2019, CC BY-SA 4.0
- `images/m4cs.jpg` : BMW M4 CS (2018), MrWalkr, CC BY-SA 4.0
- `images/porsche911.jpg` : Porsche 992 Carrera S, Alexander Migl, CC BY-SA 4.0
- `images/duster.jpg` : Dacia Duster 4x4 2018, RicardoKnows, CC BY-SA 4.0
- `images/master.jpg` : Renault Master III, Vauxford, CC BY-SA 4.0

Sans fichier, l'appli affiche un schéma vu de dessus du véhicule.

% Paramètres du véhicule
m = 414; % Masse (kg)
L = 1.28; % Empattement (m)
Lf = 0.58; % Distance du centre de gravité à l'avant (m)
Lr = 0.7; % Distance du centre de gravité à l'arrière (m)
Cr = 63460; % Coefficient de frottement à l'arrière (N/rad/s)
Cf = 69740; % Coefficient de frottement à l'avant (N/rad/s)
Iz = 176; % Moment d'inertie autour de l'axe vertical passant par le centre de gravité (kg.m^2)

% Préparation des données de simulation
dt = 0.001; % Pas de temps (s)
Tf = 10; % Durée de la simulation (s)
T_ = 0:dt:Tf; % Vecteur temps
NbrPoint=length(T_); % Nombre de points
Tc_beta = 2; % Temps pour atteindre l'angle de braquage maximum en secondes
Tc_u = 4; % Temps pour atteindre la vitesse maximale en secondes
Temps=T_;

%Paramètre d'entrées
% Demande à l'utilisateur de spécifier la vitesse linéaire et l'angle de braquage
vitesse = input('Entrez la vitesse linéaire du véhicule (en km/h) : ');
angleBraquage = input('Entrez l''angle de braquage du véhicule (en degrés) : ');
% Convertit la vitesse linéaire de km/h à m/s
vitesse = vitesse * (1000 / 3600);
% Convertit l'angle de braquage de degrés à radian
angleBraquage = deg2rad(angleBraquage);
% Remplit les vecteurs d'entrée avec les valeurs spécifiées par l'utilisateur
u_ = vitesse * ones(size(T_));
Beta_ = angleBraquage * ones(size(T_));
%Défintion d'une vitesse limite 
Ulim = 5 ;
ulim = Ulim / 3.6; % Vitesselimitedecinmatique en m. s−1

% Initialisation des variables
Vbeta = zeros(NbrPoint, 1);
Vu = zeros(NbrPoint, 1);


% Initialisation des variables
VirageNormaleVitesseAngle = 1; % Supposez que c'est l'état initial du bouton
FreinageBrusque = 0; % Supposez que c'est l'état initial du bouton
EvitementGauche = 0; % Supposez que c'est l'état initial du bouton
EvitementDroite = 0; % Supposez que c'est l'état initial du bouton
VirageVitesseConstante = 0; % Supposez que c'est l'état initial du bouton

% Choix de la situation de conduite
if VirageNormaleVitesseAngle == 1
    % Construction des entrées de vitesse et d'angle de braquage
    for i = 1:NbrPoint
        Vbeta(i) = Beta_(i) * (Temps(i) / Tc_beta) / sqrt(1 + (Temps(i) / Tc_beta)^2);
        Vu(i) = u_(i) * (Temps(i) / Tc_u) / sqrt(1 + (Temps(i) / Tc_u)^2);
    end
elseif FreinageBrusque == 1
    % Construction des entrées avec freinage brusque
    for i = 1:int64(8 / dt)
        Vu(i) = u_(i) * (Temps(i) / Tc_u) / sqrt(1 + (Temps(i) / Tc_u)^2);
    end
    % Pause de 10 sec après le freinage
    for i = int64(18 / dt):NbrPoint
        Vu(i) = u_(i) * ((Temps(i) - 18) / Tc_u) / sqrt(1 + ((Temps(i) - 18) / Tc_u)^2);
    end
    for i = 1:NbrPoint
        Vbeta(i) = Beta_(i) * (Temps(i) / Tc_beta) / sqrt(1 + (Temps(i) / Tc_beta)^2);
    end
elseif EvitementGauche == 1
    % Construction des entrées pour un évitement par la gauche
    for i = 1:NbrPoint
        Vu(i) = u_(i);
        if Temps(i) <= 8
            Vbeta(i) = Beta_(i);
            t0 = Temps(i);
        elseif Temps(i) > 12
            Vbeta(i) = Beta_(i);
        elseif Temps(i) > 8 && Temps(i) <= 10
            Vbeta(i) = Beta_(i) + (3 * pi / 180) * ((Temps(i) - t0) / 0.85) / sqrt(1 + ((Temps(i) - t0) / 0.85)^2);
            t1 = Temps(i);
        elseif Temps(i) > 10 && Temps(i) <= 12
            Vbeta(i) = Beta_(i) - (3 * pi / 180) * ((Temps(i) - t1) / 0.85) / sqrt(1 + ((Temps(i) - t1) / 0.85)^2);
        end
    end
elseif EvitementDroite == 1
    % Même chose pour une évitement par la droite
    % ...
elseif VirageVitesseConstante == 1
    % Construction des entrées pour un virage à vitesse constante
    for i = 1:NbrPoint
        Vu(i) = u_(i);
        if Temps(i) >= 8 && Temps(i) <= 13
            Vbeta(i) = Beta_(i) * ((Temps(i) - t0) / 2) / sqrt(1 + ((Temps(i) - t0) / 2)^2);
        elseif Temps(i) < 8
            t0 = Temps(i);
        end
    end
end

% Initialisation des variables
Thetapp_0 = 0;
Thetap_0 = 0;
Theta_0 = 0;
Deltap_0 = 0;
Delta_0 = (Lr / (Lr + Lf)) * Vbeta(1);
Deltaf_0 = 0;
Deltar_0 = 0;
Deltaf_sat = 5;
Deltar_sat = 5;
da_0 = abs(Deltaf_0) - abs(Deltar_0);

% Initialisation des variables de position
Bx_0 = 0;
By_0 = 0;
Gx_0 = Bx_0 + Lr * cos(Theta_0 + Delta_0);
Gy_0 = By_0 + Lr * sin(Theta_0 + Delta_0);
Ax_0 = Bx_0 + (Lr + Lf) * cos(Theta_0 + Beta_(1) + Delta_0);
Ay_0 = By_0 + (Lr + Lf) * sin(Theta_0 + Beta_(1) + Delta_0);

% Initialisation des variables de vitesse en A, B et G selon x et y
VBx_0 = Vu(1);
VBy_0 = 0;
VB_0 = Vu(1); % Norme de la vitesse sur la roue arrière
VGx_0 = 0;
VGy_0 = 0;
VAx_0 = 0;
VAy_0 = 0;

% Initialisation des variables d'accélération en A, B et G selon x et y
ABx_0 = 0;
ABy_0 = 0;
AGx_0 = 0;
AGy_0 = 0;
AG_0 = 0;
AAx_0 = 0;
AAy_0 = 0;

% Initialisation des vecteurs de variables d'état
Thetapp = zeros(NbrPoint, 1);
Thetap = zeros(NbrPoint, 1);
Theta = zeros(NbrPoint, 1);
Thetapp(1) = Thetapp_0 * 180 / pi;
Thetap(1) = Thetap_0 * 180 / pi;
Theta(1) = Theta_0 * 180 / pi;

Deltap = zeros(NbrPoint, 1);
Delta = zeros(NbrPoint, 1);
Delta_r = zeros(NbrPoint, 1);
Delta_f = zeros(NbrPoint, 1);
DA = zeros(NbrPoint, 1);
Deltap(1) = Deltap_0 * 180 / pi;
Delta(1) = Delta_0 * 180 / pi;
DA(1) = da_0;

Ff = zeros(NbrPoint, 1);
Fr = zeros(NbrPoint, 1);
Ff_sat = zeros(NbrPoint, 1);
Fr_sat = zeros(NbrPoint, 1);

R = zeros(NbrPoint, 1);

Bx = zeros(NbrPoint, 1);
By = zeros(NbrPoint, 1);
Gx = zeros(NbrPoint, 1);
Gy = zeros(NbrPoint, 1);
Ax = zeros(NbrPoint, 1);
Ay = zeros(NbrPoint, 1);
Bx(1) = Bx_0;
By(1) = By_0;
Gx(1) = Gx_0;
Gy(1) = Gy_0;
Ax(1) = Ax_0;
Ay(1) = Ay_0;

VBx = zeros(NbrPoint, 1);
VBy = zeros(NbrPoint, 1);
VGx = zeros(NbrPoint, 1);
VGy = zeros(NbrPoint, 1);
VAx = zeros(NbrPoint, 1);
VAy = zeros(NbrPoint, 1);
VBx(1) = VBx_0 * 3.6; % Conversion en km/h
VBy(1) = VBy_0 * 3.6;
VGx(1) = VGx_0 * 3.6;
VGy(1) = VGy_0 * 3.6;
VAx(1) = VAx_0 * 3.6;
VAy(1) = VAy_0 * 3.6;

ABx = zeros(NbrPoint, 1);
ABy = zeros(NbrPoint, 1);
AGx = zeros(NbrPoint, 1);
AGy = zeros(NbrPoint, 1);
AAx = zeros(NbrPoint, 1);
AAy = zeros(NbrPoint, 1);

for i = 2:NbrPoint
    if Vu(i) <= ulim
        % Calcul des angles de lacet et de dérive globaux
        Thetap_1 = Vu(i) * tan(Vbeta(i)) / (Lr + Lf);
        Theta_1 = Theta_0 + dt * Thetap_1;
        Delta_1 = (Lr / (Lr + Lf)) * Vbeta(i);
        Thetap(i) = Thetap_1 * 180 / pi;
        Theta(i) = Theta_1 * 180 / pi;
        Delta(i) = Delta_1 * 180 / pi;
        % Calcul des vitesses
        VBx_1 = Vu(i);
        VBy_1 = 0;
        VGx_1 = VBx_1 / cos(Delta_1);
        VGy_1 = Lr * Thetap_1 / sin(Delta_1);
        VAx_1 = VBx_1 / cos(Vbeta(i));
        VAy_1 = (Lr + Lf) * Thetap_1 / sin(Vbeta(i));
        VBx(i) = VBx_1 * 3.6;
        VBy(i) = VBy_1 * 3.6;
        VGx(i) = VGx_1 * 3.6;
        VGy(i) = VGy_1 * 3.6;
        VAx(i) = VAx_1 * 3.6;
        VAy(i) = VAy_1 * 3.6;
        % Calcul du rayon de courbure
        [Deltar_1, Deltaf_1] = AngleDeriveAvantArriere(Delta_1, Thetap_1, ...
            Vbeta(i), Vu(i), Lf, Lr);
        R_1 = L/(Vbeta(i)+ Deltaf_1- Deltar_1);
        R(i) = R_1;
        R_0 = R_1;
        % Calcul des positions
        Bx_1 = Bx_0 + VBx_1 * cos(Theta_1 + Vbeta(i)) * dt;
        By_1 = By_0 + VBx_1 * sin(Theta_1 + Vbeta(i)) * dt;
        Gx_1 = Gx_0 + VGx_1 * cos(Theta_1 + Vbeta(i)) * dt;
        Gy_1 = Gy_0 + VGy_1 * sin(Theta_1 + Vbeta(i)) * dt;
        Ax_1 = Ax_0 + VAx_1 * cos(Theta_1 + Vbeta(i) + Deltaf_0) * dt;
        Ay_1 = Ay_0 + VAy_1 * sin(Theta_1 + Vbeta(i) + Deltaf_0) * dt;

        Bx(i) = Bx_1;
        By(i) = By_1;
        Gx(i) = Gx_1;
        Gy(i) = Gy_1;
        Ax(i) = Ax_1;
        Ay(i) = Ay_1;

        % Calcul des accélérations
        ABx_1 = (Vu(i) - Vu(i-1)) / dt;
        ABy_1 = Vu(i) * Thetap_1;
        AGx_1 = -Lr * Thetap_1^2 / sin(Delta_1);
        AGy_1 = Vu(i) * Thetap_1 / cos(Delta_1);
        AAx_1 = -(Lr + Lf) * Thetap_1^2 / sin(Vbeta(i));
        AAy_1 = Vu(i) * Thetap_1 / cos(Vbeta(i));

        ABx(i) = ABx_1 / 9.81;
        ABy(i) = ABy_1 / 9.81;
        AGx(i) = AGx_1 / 9.81;
        AGy(i) = AGy_1 / 9.81;
        AAx(i) = AAx_1 / 9.81;
        AAy(i) = AAy_1 / 9.81;

        % Mise à jour des variables
        Thetap_0 = Thetap_1;
        Theta_0 = Theta_1;

        Delta_0 = Delta_1;

        Bx_0 = Bx_1;
        By_0 = By_1;
        Gx_0 = Gx_1;
        Gy_0 = Gy_1;
        Ax_0 = Ax_1;
        Ay_0 = Ay_1;

        VBx_0 = VBx_1;
        VBy_0 = VBy_1;
        VGx_0 = VGx_1;
        VGy_0 = VGy_1;
        VAx_0 = VAx_1;
        VAy_0 = VAy_1;

        ABx_0 = ABx_1;
        ABy_0 = ABy_1;
        AGx_0 = AGx_1;
        AGy_0 = AGy_1;
        AAx_0 = AAx_1;
        AAy_0 = AAy_1;

    else
        % Calcul des coefficients de la matrice A et du vecteur B
        [A, B] = Coefficient(m, Iz, Vu(i), Lf, Lr, Cf, Cr);
        % Calcul des angles de dérive et de lacet
        [Thetapp_1, Thetap_1, Theta_1, Deltap_1, Delta_1] = ...
            AngleLacetDerive(Thetap_0, Theta_0, Delta_0, Vbeta(i), A, B, dt);
        [Deltar_1, Deltaf_1] = AngleDeriveAvantArriere(Delta_1, Thetap_1, ...
            Vbeta(i), Vu(i), Lf, Lr);
        % Calcul des forces Ff et Fr
        Ff_1 = -Cf * Deltaf_1;
        Fr_1 = -Cr * Deltar_1;
        % Saturation des forces
        if abs(Deltaf_1) > Deltaf_sat * pi / 180
            Ffsat_1 = -Cf * Deltaf_sat * sign(Deltaf_1) * pi / 180;
        else
            Ffsat_1 = -Cf * Deltaf_1;
        end
        if abs(Deltar_1) > Deltar_sat * pi / 180
            Frsat_1 = -Cr * Deltar_sat * sign(Deltar_1) * pi / 180;
        else
            Frsat_1 = -Cr * Deltar_1;
        end
        % Calcul des positions des roues Avant (A) et Arrière (B) et du Centre de gravité (G)
        Bx_1 = Bx_0 + Vu(i) * dt * cos(Theta_1 + Deltar_1);
        By_1 = By_0 + Vu(i) * dt * sin(Theta_1 + Deltar_1);
        [Gx_1, Gy_1, Ax_1, Ay_1] = Position(Bx_1, By_1, Theta_1, Deltaf_1, Delta_1, Lf, Lr);
        % Calcul des vitesses en A, B et G
        [VGx_1, VGy_1] = VitesseEnG(Vu(i), Delta_1);
        [VAx_1, VAy_1, VBx_1, VBy_1] = VitesseAvantArriere(Vu(i), Delta_1, ...
            Deltaf_1, Deltar_1, Vbeta(i), Thetap_1, Lf, Lr);
        % Calcul des accélérations en A, B et G
        AGx_1 = (-Ff_1 * sin(Vbeta(i))) / m;
        AGy_1 = (Fr_1 + Ff_1 * cos(Vbeta(i))) / m;
        AG_1 = sqrt(AGx_1^2 + AGy_1^2);
        AAx_1 = (VAx_1 - VAx_0) / dt;
        AAy_1 = (VAy_1 - VAy_0) / dt;
        ABx_1 = (VBx_1 - VBx_0) / dt;
        ABy_1 = (VBy_1 - VBy_0) / dt;
        % Calcul du rayon de courbure
        VB_1 = sqrt(VBx_1^2 + VBy_1^2);
        R_1 = L/(Vbeta(i)+ Deltaf_1- Deltar_1);
        % Calcul de la différence entre les angles de dérive avant et arrière
        da_1 = abs(Deltaf_1) - abs(Deltar_1);
        % Incorporation dans les vecteurs de sortie
        Thetapp(i) = Thetapp_1 * 180 / pi;
        Thetap(i) = Thetap_1 * 180 / pi;
        Theta(i) = Theta_1 * 180 / pi;
        Deltap(i) = Deltap_1 * 180 / pi;
        Delta(i) = Delta_1 * 180 / pi;
        Deltar(i) = Deltar_1 * 180 / pi;
        Deltaf(i) = Deltaf_1 * 180 / pi;
        DA(i) = da_1 * 180 / pi;
        Ff(i) = Ff_1;
        Fr(i) = Fr_1;
        Ff_sat(i) = Ffsat_1;
        Fr_sat(i) = Frsat_1;
        Bx(i) = Bx_1;
        By(i) = By_1;
        Gx(i) = Gx_1;
        Gy(i) = Gy_1;
        Ax(i) = Ax_1;
        Ay(i) = Ay_1;
        VBx(i) = VBx_1 * 3.6;
        VBy(i) = VBy_1 * 3.6;
        VGx(i) = VGx_1 * 3.6;
        VGy(i) = VGy_1 * 3.6;
        VAx(i) = VAx_1 * 3.6;
        VAy(i) = VAy_1 * 3.6;
        ABx(i) = ABx_1 / 9.81;
        ABy(i) = ABy_1 / 9.81;
        AGx(i) = AGx_1 / 9.81;
        AGy(i) = AGy_1 / 9.81;
        AG(i) = AG_1 / 9.81;
        AAx(i) = AAx_1 / 9.81;
        AAy(i) = AAy_1 / 9.81;
        R(i) = R_1;
        % Mise à jour des variables
        Thetapp_0 = Thetapp_1;
        Thetap_0 = Thetap_1;
        Theta_0 = Theta_1;
        Delta_0 = Delta_1;
        Deltaf_0 = Deltaf_1;
        Deltar_0 = Deltar_1;
        da_0 = da_1;
        Ff_0 = Ff_1;
        Fr_0 = Fr_1;
        Frsat_0 = Frsat_1;
        Ffsat_0 = Ffsat_1;
        Bx_0 = Bx_1 ;
        By_0 = By_1 ;
        Gx_0 = Gx_1;
        Gy_0 = Gy_1;
        Ax_0 = Ax_1 ;
        Ay_0 = Ay_1 ;
        R_0 = R_1;
        VBx_0 = VBx_1;
        VBy_0 = VBy_1;
        VB_0 = VB_1;
        VGx_0 = VGx_1;
        VGy_0 = VGy_1;
        VAx_0 = VAx_1;
        VAy_0 = VAy_1;
        ABx_0 = ABx_1;
        ABy_0 = ABy_1;
        AGx_0 = AGx_1;
        AGy_0 = AGy_1;
        AG_0 = AG_1;
        AAx_0 = AAx_1;
        AAy_0 = AAy_1;
    end
end

% Définition des sorties
% ValeurUenkmh1EditFieldValue = ConsignevitesseUSliderValue;
% ValeurBetaendegresEditFieldValue = ConsigneangledesliderValue;

% Sorties affichages
% Création du graphique avec les deux axes y
figure;
yyaxis left;
plot(Temps, Delta);
ylabel('Angle (deg)');
hold on;
yyaxis right;
plot(Temps, Thetap);
ylabel('Vitesse Angulaire Lacet (deg/s)');
xlabel('Temps (s)');
title('Angle de Drive global et vitesse angulaire Lacet');
legend('Angle de Drive global', 'Vitesse angulaire Lacet');
hold off;

figure; % Créez une nouvelle figure pour les prochaines courbes

hold off;
plot(Temps, Delta_f);
hold on;
plot(Temps, Delta_r);
plot(Temps, Delta, 'LineStyle', '--');
xlabel('Temps (s)');
ylabel('Angle (deg)');
title('Angle de Drive avant, arrière et global');
legend('Angle de Drive avant', 'Angle de Drive arrière', 'Angle de Drive Global');
hold off;

figure;
hold on;
plot( Ax, Ay, Gx, Gy, Bx, By);
xlabel("Position en x (m)");
ylabel("Position en y (m)");
title("Position des roues et du centre de gravité");
legend("Position roue avant", "Position centre de gravité", "Position roue arrière");
axis('equal');
hold off;

VitessedentreboutonValue=1;
AngledebraquageButtonValue=1;
DiffrencedesanglesdedriveavantetarrireButtonValue = 1;
AcclrationaucentredegravitButtonValue = 1;
RayondecourbureButtonValue = 1;
ForcesdedrivesanssaturationButtonValue = 1;
ForcesdedriveavecsaturationButtonValue = 1;
% Supprimez les conditions et tracez les graphiques indépendamment des valeurs des boutons

figure;
hold on;

if VitessedentreboutonValue == 1
    plot(Temps, Vu * 3.6)
    xlabel('Temps (s)')
    ylabel('Vitesse linéaire (km/h)')
    title('Vitesse d''entrée')
    legend('off')
end

if AngledebraquageButtonValue == 1
    figure;
    plot(Temps, Vbeta * 180 / pi)
    xlabel('Temps (s)')
    ylabel('Angle de braquage (deg)')
    title('Angle de braquage en entrée')
    legend('off')
end

if DiffrencedesanglesdedriveavantetarrireButtonValue == 1
    figure;
    plot(Temps, DA)
    xlabel('Temps (s)')
    ylabel('Angle (deg)')
    title('Différence des angles de Drive avant et arrière')
    legend('off')
end

if AcclrationaucentredegravitButtonValue == 1
    figure;
    plot(Temps, AGx, Temps, AGy)
    xlabel('Temps (s)')
    ylabel('Accélération (G)')
    title('Accélération au centre de gravité en fonction du temps')
    legend('Accélération longitudinale', 'Accélération transversale')
end

if RayondecourbureButtonValue == 1
    figure;
    plot(Temps, R)
    xlabel('Temps (s)')
    ylabel('Rayon de courbure (m)')
    title('Distance du rayon de courbure')
    legend('off')
end

if ForcesdedrivesanssaturationButtonValue == 1
    figure;
    plot(Delta_f * pi / 180, Ff, Delta_r * pi / 180, Fr)
    xlabel('Angle de drive (rad)')
    ylabel('Force de drive latéral (N)')
    title('Force de drive latéral avant et arrière')
    legend('Force de drive latéral avant', 'Force de drive latéral arrière')
end

if ForcesdedriveavecsaturationButtonValue == 1
    figure;
    plot(Delta_f * pi / 180, Ff_sat, Delta_r * pi / 180, Fr_sat)
    xlabel('Angle de drive (rad)')
    ylabel('Force de drive latéral (N)')
    title('Force de drive latéral avant et arrière avec saturation')
    legend('Force de drive latéral avant saturée', 'Force de drive latéral arrière saturée')
end

hold off;


function [Matrice, Vecteur] = Coefficient(Masse, MomentInertieLacet, VitesseLineaireG, EmpattementAvant, EmpattementArriere, RigiditeDriveAvant, RigiditeDriveArriere)

    a11 = -((RigiditeDriveAvant * (EmpattementAvant^2) + RigiditeDriveArriere * (EmpattementArriere^2)) / (VitesseLineaireG * MomentInertieLacet));
    a12 = (RigiditeDriveArriere * EmpattementArriere - RigiditeDriveAvant * EmpattementAvant) / MomentInertieLacet;
    a21 = ((RigiditeDriveArriere * EmpattementArriere - RigiditeDriveAvant * EmpattementAvant) / (Masse * VitesseLineaireG^2))^-1;
    a22 = -((RigiditeDriveArriere + RigiditeDriveAvant) / (Masse * VitesseLineaireG));

    Matrice = [a11, a12; a21, a22];

    b1 = RigiditeDriveAvant * EmpattementAvant / MomentInertieLacet;
    b2 = RigiditeDriveAvant / (Masse * VitesseLineaireG);

    Vecteur = [b1; b2];
end

function [AccelerationLacet_1, VitesseLacet_1, AngleLacet_1, VitesseDeriveGlobal_1, AngleDeriveGlobal_1] = AngleLacetDerive(VitesseLacet_0, AngleLacet_0, AngleDeriveGlobal_0, AngleBraquage, matrice, vecteur, pas)
    AccelerationLacet_1 = matrice(1, 1) * VitesseLacet_0 + matrice(1, 2) * AngleDeriveGlobal_0 + vecteur(1) * AngleBraquage;
    VitesseLacet_1 = VitesseLacet_0 + pas * AccelerationLacet_1;
    AngleLacet_1 = AngleLacet_0 + pas * VitesseLacet_1;

    VitesseDeriveGlobal_1 = matrice(2, 1) * VitesseLacet_0 + matrice(2, 2) * AngleDeriveGlobal_0 + vecteur(2) * AngleBraquage;
    AngleDeriveGlobal_1 = AngleDeriveGlobal_0 + pas * VitesseDeriveGlobal_1;
end

function [AngleDeriveArriere_1, AngleDeriveAvant_1] = AngleDeriveAvantArriere(AngleDeriveGlobal_1, VitesseLacet_1, AngleBraquage, VitesseLineaireG, EmpattementAvant, EmpattementArriere)
    AngleDeriveAvant_1 = AngleDeriveGlobal_1 - AngleBraquage + (EmpattementAvant * VitesseLacet_1 / VitesseLineaireG);
    AngleDeriveArriere_1 = AngleDeriveGlobal_1 - (EmpattementArriere * VitesseLacet_1 / VitesseLineaireG);
end

function [PositionGx_0, PositionGy_0, PositionAx_0, PositionAy_0] = Position(PositionBx_0, PositionBy_0, AngleLacet_0, AngleDeriveAvant_0, AngleDeriveGlobal_0, EmpattementAvant, EmpattementArriere)
    PositionGx_0 = PositionBx_0 + EmpattementArriere * cos(AngleLacet_0 + AngleDeriveGlobal_0);
    PositionGy_0 = PositionBy_0 + EmpattementArriere * sin(AngleLacet_0 + AngleDeriveGlobal_0);
    
    PositionAx_0 = PositionBx_0 + (EmpattementAvant + EmpattementArriere) * cos(AngleLacet_0 - AngleDeriveAvant_0);
    PositionAy_0 = PositionBy_0 + (EmpattementAvant + EmpattementArriere) * sin(AngleLacet_0 - AngleDeriveAvant_0);
end

function [VitesseGx_1, VitesseGy_1] = VitesseEnG(VitesseLineaireG, AngleDeriveGlobal_1)
    VitesseGx_1 = VitesseLineaireG * cos(AngleDeriveGlobal_1);
    VitesseGy_1 = VitesseLineaireG * sin(AngleDeriveGlobal_1);
end

function [VitesseAX_1, VitesseAY_1, VitesseBX_1, VitesseBY_1] = VitesseAvantArriere(VitesseLineaireG, AngleDeriveGlobal_1, AngleDeriveAvant_1, AngleDeriveArriere_1, AngleBraquage, VitesseLacet_1, EmpattementAvant, EmpattementArriere)
    VitesseAX_1 = (VitesseLineaireG * cos(AngleDeriveGlobal_1)) / (cos(AngleDeriveAvant_1 + AngleBraquage));
    VitesseAY_1 = (VitesseLineaireG * sin(AngleDeriveGlobal_1) + EmpattementAvant * VitesseLacet_1) / (sin(AngleDeriveAvant_1 + AngleBraquage));

    VitesseBX_1 = (VitesseLineaireG * cos(AngleDeriveGlobal_1)) / (cos(AngleDeriveArriere_1));
    VitesseBY_1 = (VitesseLineaireG * sin(AngleDeriveGlobal_1) - EmpattementArriere * VitesseLacet_1) / (sin(AngleDeriveArriere_1));
end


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

% Initialisation des variables de sortie
Delta_ = zeros(length(T_), 1); % Angle de dérive 
DeltaF_ = zeros(length(T_), 1); % Angle de dérive à l'avant (rad)
DeltaR_ = zeros(length(T_), 1); % Angle de dérive à l'arrière (rad)
DTheta_ = zeros(length(T_), 1); % Vitesse de lacet réelle (rad/s)
DThetaNoSlip_ = zeros(length(T_), 1); % Vitesse de lacet sans glissement (rad/s)
X_ = zeros(length(T_), 1); % Position en X (m)
Y_ = zeros(length(T_), 1); % Position en Y (m)
Vitesse_ = zeros(length(T_), 1); % Vitesse (m/s)
Acceleration_ = zeros(length(T_), 1); % Accélération (m/s^2)
Beta_ = zeros(length(T_), 1); % Angle de braquage (rad)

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


Theta_0=Theta_(1)
DTheta_0=DTheta_(1);
D2Theta_0=D2Theta_(1);

Delta_0=Delta_(1);
DDelta_0=DDelta_(1);
DeltaR_0=DeltaR_(1);
DeltaF_0=DeltaF_(1);
X_0=X_(1);
Y_0=Y_(1);
% Simulation du comportement du véhicule
for i = 2:length(T_)
    u_1 = u_(i);
    Beta_1 = Beta_(i);

    % Calcul des coefficients du modèle
    a11 = (-Lf^2 * Cf - Lr^2 * Cr) / u_1 * Iz;
    a12 = (Lr * Cr - Lf * Cf) / Iz;
    a21 = ((Lr * Cr - Lf * Cf) / (m * u_1^2)) - 1;
    a22 = -(Cf + Cr) / (m * u_1^2);
    b1 = Lf * Cf / Iz;
    b2 = Cf / (m * u_1);

    % Calcul des dérivées secondes des angles
    D2Theta_1 = a11 * DTheta_0 + a12 * Delta_0 + b1 * Beta_1;
    DTheta_1 = DTheta_0 + dt * D2Theta_1;
    Theta_1 = Theta_0 + DTheta_1 * dt;

    % Calcul des dérivées secondes de l'angle de dérive
    DDelta_1 = a21 * DTheta_0 + a22 * Delta_0 + b2 * Beta_1;
    Delta_1 = Delta_0 + DDelta_1 * dt;

    % Calcul des angles de dérive à l'avant et à l'arrière
    DeltaF_1 = Delta_1 - Beta_1 + (Lf * DTheta_1 / u_1);
    DeltaR_1 = Delta_1 - (Lr * DTheta_1 / u_1);

    % Calcul des positions en X et Y
    X_1 = X_0 + u_1 * cos(Delta_1 + Theta_1) * dt;
    Y_1 = Y_0 + u_1 * sin(Delta_1 + Theta_1) * dt;

    % Calcul de xi selon l'équation (2.24)
    xi = (Cf * Cr * L^2 + m * (u_1^2) * Iz) / (Cf * Cr);

    % Calcul de la vitesse critique ucrit selon l'équation (2.26)
    ucrit = sqrt(L^2 * Cf * Cr / (m * xi));

    % Vérification de la stabilité du véhicule
    if u_1 <= ucrit
        % Calcul de la vitesse sans glissement
        DThetaNoSlip_1 = (-(Cf + Cr) * DTheta_0 - (Cf * Lf - Cr * Lr) * Delta_0) / (m * u_1) * dt;

        % Mise à jour des variables de sortie
        DTheta_(i) = DTheta_1;
        DThetaNoSlip_(i) = DThetaNoSlip_1;
        DeltaF_(i) = DeltaF_1;
        DeltaR_(i) = DeltaR_1;
        X_(i) = X_1;
        Y_(i) = Y_1;
        Vitesse_(i) = u_1;
        Beta_(i) = Beta_1;

        % Calcul de l'accélération
        if i > 2
            Acceleration_(i) = (u_1 - Vitesse_(i - 1)) / dt;
        else
            Acceleration_(i) = 0;
        end
    else
        % Si le véhicule est instable, les sorties sont mises à zéro
        DTheta_(i) = 0;
        DThetaNoSlip_(i) = 0;
        DeltaF_(i) = 0;
        DeltaR_(i) = 0;
        X_(i) = 0;
        Y_(i) = 0;
        Vitesse_(i) = 0;
        Beta_(i) = 0;
        Acceleration_(i) = 0;
    end

    % Mise à jour des valeurs initiales pour la prochaine itération
    Theta_0 = Theta_1;
    DTheta_0 = DTheta_1;
    Delta_0 = Delta_1;
    DDelta_0 = DDelta_1;
    X_0 = X_1;
    Y_0 = Y_1;
end

% Tracé des données
figure;

subplot(4, 1, 1);
plot(T_, DeltaF_, 'r-', 'LineWidth', 1.5);
hold on;
plot(T_, DeltaR_, 'b--', 'LineWidth', 1.5);
xlabel('Temps (s)');
ylabel('Angle de Dérive (rad)');
legend('Avant', 'Arrière');
title('Angles de Dérive');

subplot(4, 1, 2);
plot(T_, DTheta_, 'g-', 'LineWidth', 1.5);
hold on;
plot(T_, DThetaNoSlip_, 'm--', 'LineWidth', 1.5);
xlabel('Temps (s)');
ylabel('Vitesse de Lacet (rad/s)');
legend('Réelle', 'Sans Glissement');
title('Vitesse de Lacet');

subplot(4, 1, 3);
plot(T_, Vitesse_ * 3.6, 'b-', 'LineWidth', 1.5);
xlabel('Temps (s)');
ylabel('Vitesse (km/h)');
title('Vitesse du Véhicule');

subplot(4, 1, 4);
plot(T_, Beta_, 'k-', 'LineWidth', 1.5);
xlabel('Temps (s)');
ylabel('Angle de Braquage (rad)');
title('Angle de Braquage');

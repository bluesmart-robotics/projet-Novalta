function P = init_params(varargin)
%INIT_PARAMS  Paramètres du simulateur « essaim de drones à voilure fixe + charge suspendue ».
%
%   P = init_params()                         valeurs par défaut = 'N4_250kg' + 'R10_20kW' (stationnaire)
%   P = init_params('N3_250kg')               3 drones, charge 250 kg
%   P = init_params('N4_300kg', 'cruise')     préréglages cumulables, appliqués dans l'ordre
%
%   Préréglages :
%     'N3', 'N4'                     nombre de drones
%     'm200', 'm250', 'm300'         masse de la charge [kg]
%     'N3_250kg', 'N4_200kg', ...    combinaison des deux (N3/N4 x 200/250/300 kg)
%     'R10_20kW'                     conception par défaut : R 10 m, 20 kW, envergure 6 m (L, V selon N)
%     'R20_15kW'                     variante : R 20 m, 15 kW, envergure 4,6 m (L, V selon N)
%       (à placer APRÈS le préréglage de N : 'N3_250kg', 'R20_15kW')
%     'cruise'                       translation de l'essaim à 50 km/h (13,9 m/s) vers l'Est
%     'nominal'                      sans vent ; 'wind' : vent 8 m/s + rafales Dryden
%     'small'                        hypothèses intermédiaires : drones 2 kg / 1 m, cube 10 kg, R 40 m
%     'v0'                           consigne initiale : drones 5 kg, R 60 m, L 80 m, charge 8 kg
%
%   Pour changer un paramètre : modifier le champ puis recalculer les grandeurs dérivées
%       P = init_params('N3_250kg');  P.cable.L = 15;  P = derive_params(P);
%
%   !!! AVANT-PROJET : les valeurs physiques sont des ORDRES DE GRANDEUR fournis par Maxime
%   (drones ~50 kg, charge 200-300 kg, R ~10 m, 50 km/h) complétés par des HYPOTHÈSES
%   (marquées « hyp. »). Les valeurs retenues par défaut sortent de run_feasibility. !!!
%
% Conventions (tout le projet)
%   - Unités SI (m, s, kg, N, rad, W). Les degrés ne servent qu'aux affichages.
%   - Repère monde ENU : x Est, y Nord, z vers le HAUT ; gravité g_W = [0; 0; -g].
%   - Repère corps de la charge FLU (x avant, y gauche, z haut), origine au centre de masse.
%   - Quaternion q = [w; x; y; z] (scalaire en premier), corps -> monde : v_W = R(q) v_B.
%   - Cap χ des drones mesuré depuis l'Est (axe x), positif vers le Nord (sens trigo vu de dessus).
%   - P ne contient que des nombres (pas de texte) : il est passé tel quel aux blocs
%     MATLAB Function de Simulink.

% --- Environnement ---------------------------------------------------------
P.env.g = 9.81;                    % pesanteur [m/s^2]
P.env.h_rho = 150;                 % altitude de calcul de la masse volumique [m]

% --- Essaim : N drones à voilure fixe en orbite (« rotor ») ------------------
P.swarm.N = 4;                     % nombre de drones = nombre de câbles (3 ou 4)
P.swarm.R = 10;                    % rayon de l'orbite [m] (Maxime : ~10 m)
P.swarm.V = 38;                    % vitesse orbitale (sol, relative au centre) [m/s] (run_feasibility)
P.swarm.h = 150;                   % altitude des drones [m]
P.swarm.center = [0; 0];           % centre de l'orbite (x, y) à t = 0 [m]
P.swarm.center_vel = [0; 0];       % vitesse de translation du centre [m/s] ; 'cruise' : 13,9 m/s
P.swarm.theta0 = 0;                % position angulaire du drone 1 à t = 0 [rad]
P.swarm.dir = +1;                  % +1 : sens trigo vu de dessus (CCW), -1 : sens horaire

% --- Drone : voilure fixe ~50 kg (Maxime) ; aile et motorisation : hyp. ------
P.drone.m = 50;                    % masse [kg] (Maxime : ~50 kg)
P.drone.span = 6.0;                % envergure [m] (hyp., dimensionnée par run_feasibility)
P.drone.AR = 10;                   % allongement b^2/S [-] (hyp.)
P.drone.CL_max = 1.3;              % portance maximale [-] (hyp.)
P.drone.CL_lim = 1.0;              % CL maximal admis en exploitation (marge au décrochage) [-]
P.drone.CD0 = 0.03;                % traînée à portance nulle [-] (hyp.)
P.drone.e = 0.8;                   % coefficient d'Oswald [-] (hyp.)
P.drone.T_max = 500;               % poussée statique maximale [N] (hyp.)
P.drone.P_max = 20e3;              % puissance d'arbre maximale [W] (hyp. : ~27 ch ; 15 kW ne suffit pas en croisière à R = 10 m)
P.drone.eta_prop = 0.7;            % rendement de l'hélice [-] (hyp.)
P.drone.T_lim_frac = 0.8;          % fraction de la poussée disponible admise à l'équilibre [-]
P.drone.n_max = 3.0;               % facteur de charge maximal de l'aile (structure) [-] (hyp.)
P.drone.V_max = 60;                % vitesse air maximale (structure) [m/s] (hyp.)
P.drone.V_min = 14;                % vitesse air minimale commandée ; relevée à 1,15 V_décrochage [m/s]
P.drone.phi_max = deg2rad(45);     % inclinaison maximale autorisée [rad]
P.drone.gamma_max = deg2rad(15);   % pente maximale commandée [rad]
% S = span^2/AR et k = 1/(pi e AR) sont calculés dans derive_params.

% --- Câbles : textile type Dyneema (hyp.), ressort-amortisseur unilatéral ----
P.cable.L = 9.555;                 % longueur au repos [m] (run_feasibility : câble presque horizontal, régime « rotor »)
P.cable.EA = 2.2e6;                % raideur axiale EA [N] (hyp. : Dyneema Ø8 mm, E ≈ 110 GPa, remplissage 40 %)
P.cable.zeta = 0.05;               % taux d'amortissement du mode axial [-] (hyp.)
P.cable.lin_mass = 0.04;           % masse linéique [kg/m] (Ø8 mm) : reportée aux extrémités
P.cable.T_max = 8000;              % tension admissible [N] (hyp. : rupture ~40 kN / coefficient 5)
P.cable.k_override = NaN;          % si fini : raideur imposée [N/m] (sinon EA/L)
P.cable.c_override = NaN;          % si fini : amortissement imposé [N.s/m]

% --- Charge suspendue : boîte rigide 6 DDL -------------------------------------
P.payload.m = 250;                 % masse [kg] (Maxime : 200 à 300 kg)
P.payload.dims = [1.0; 1.0; 0.8];  % dimensions (x, y, z) [m] (hyp.)
P.payload.CdA = 1.05;              % surface de traînée Cd*A [m^2] (hyp. : Cd ≈ 1,05 x 1 m^2)
P.payload.attach_radius = 0.45;    % rayon des points d'attache sur la face supérieure [m] (hyp.)

% --- Vent ------------------------------------------------------------------
P.wind.const = [0; 0; 0];          % vent moyen dans le repère monde [m/s] (vers où il souffle)
P.wind.gust_on = 0;                % 1 : rafales Dryden simplifiées (1er ordre) superposées
P.wind.sigma = [1.0; 1.0; 0.8];    % écarts-types des rafales (long., lat., vert.) [m/s]
P.wind.Lscale = [290; 290; 150];   % longueurs d'échelle Dryden (long., lat., vert.) [m]
P.wind.seed = 1;                   % graine aléatoire des rafales

% --- Guidage (volontairement simple : hors périmètre perception) -----------
P.guid.k_orbit = 4.0;              % raideur du champ de vecteurs vers le cercle [-]
P.guid.k_chi = 6.0;                % gain de la boucle de cap [1/s] (Ω ≈ 3,8 rad/s à R = 10 m : boucles rapides)
P.guid.k_h = 0.5;                  % gain altitude -> pente [1/s]
P.guid.k_gamma = 4.0;              % gain de la boucle de pente [1/s]
P.guid.k_V = 10.0;                 % gain de la boucle de vitesse [1/s]
P.guid.k_phase = 1.0;              % gain de maintien de l'espacement angulaire [1/s]
P.guid.ff_cable = 1;               % 1 : compense la force de câble d'équilibre (anticipation)

% --- Simulation ------------------------------------------------------------
P.sim.dt = 0.002;                  % pas d'intégration RK4 [s]
P.sim.T = 60;                      % durée [s]
P.sim.renorm_quat = 1;             % 1 : renormalise le quaternion de la charge à chaque pas

for k = 1:numel(varargin)
    P = appliquer_preset(P, varargin{k});
end
P = derive_params(P);
end

% -----------------------------------------------------------------------------------
function P = appliquer_preset(P, nom)
jeton = regexp(lower(nom), '^n([34])_(\d+)kg$', 'tokens', 'once');
if ~isempty(jeton)                       % 'N3_250kg', 'N4_300kg', ...
    P.swarm.N = str2double(jeton{1});
    P.payload.m = str2double(jeton{2});
    P = point_fonctionnement(P);
    return
end
switch lower(nom)
    case 'nominal'
        % rien à changer
    case 'n3'
        P.swarm.N = 3; P = point_fonctionnement(P);
    case 'n4'
        P.swarm.N = 4; P = point_fonctionnement(P);
    case 'r10_20kw'
        P.swarm.R = 10; P.drone.P_max = 20e3; P.drone.span = 6.0; P = point_fonctionnement(P);
    case 'r20_15kw'
        P.swarm.R = 20; P.drone.P_max = 15e3; P.drone.span = 4.6; P = point_fonctionnement(P);
    case {'m200', 'm250', 'm300'}
        P.payload.m = str2double(nom(2:end));
    case 'cruise'
        P.swarm.center_vel = [50/3.6; 0];      % 50 km/h vers l'Est
    case 'wind'
        P.wind.const = [8; 0; 0];              % 8 m/s soufflant vers l'Est (vent d'Ouest)
        P.wind.gust_on = 1;
        P.wind.sigma = [0.5; 0.5; 0.4];        % Dryden, turbulence légère (σ 1 m/s : perte de l'orbite à R 10 m, voir docs)
        P.wind.Lscale = [290; 290; 150];
    case 'small'
        % Hypothèses intermédiaires (drone 1 m d'envergure, cube 10 kg) : conservées
        P.swarm.R = 40; P.swarm.V = 26;
        P.drone.m = 2; P.drone.span = 1.0; P.drone.AR = 6.5; P.drone.CL_max = 1.2;
        P.drone.CL_lim = 0.96; P.drone.CD0 = 0.035; P.drone.e = 0.75; P.drone.T_max = 20;
        P.drone.P_max = 600; P.drone.V_max = 35; P.drone.n_max = 4;
        P.cable.L = 50; P.cable.EA = 3e5; P.cable.lin_mass = 0.006; P.cable.T_max = 1800;
        P.payload.m = 10; P.payload.dims = [0.5; 0.5; 0.5]; P.payload.CdA = 0.26;
        P.payload.attach_radius = 0.25;
        P.guid.k_orbit = 2; P.guid.k_chi = 2; P.guid.k_V = 2; P.guid.k_phase = 0.5;
    case 'v0'
        % Consigne initiale (avant les hypothèses de Maxime) : conservée pour comparaison
        P.swarm.N = 4; P.swarm.R = 60; P.swarm.V = 18;
        P.drone.m = 5; P.drone.span = sqrt(0.6*7.27); P.drone.AR = 7.27;   % S = 0,6 m^2
        P.drone.CL_max = 1.2; P.drone.CL_lim = 0.96; P.drone.e = 0.876; P.drone.CD0 = 0.03;
        P.drone.T_max = 40; P.drone.P_max = 2000; P.drone.V_max = 32; P.drone.n_max = 4;
        P.guid.k_chi = 1.0; P.guid.k_h = 0.3; P.guid.k_gamma = 3.0; P.guid.k_V = 1.0; P.guid.k_phase = 0.3;
        P.cable.L = 80; P.cable.k_override = 2000; P.cable.c_override = 20; P.cable.lin_mass = 0;
        P.cable.T_max = 1000;
        P.payload.m = 8; P.payload.dims = [0.4; 0.4; 0.3]; P.payload.CdA = 0.1;
        P.payload.attach_radius = 0.2;
        P.sim.T = 120;
    otherwise
        error('init_params:preset', 'Préréglage inconnu : %s', nom);
end
end

% -----------------------------------------------------------------------------------
function P = point_fonctionnement(P)
% Longueur de câble et vitesse orbitale choisies automatiquement pour N, la charge et l'aile
% courants (choose_operating_point), en privilégiant les points faisables en croisière 50 km/h.
% Les fenêtres de croisière sont TRÈS étroites (±1 m/s, quelques cm de câble) : voir run_feasibility.
if P.drone.m == 50                       % uniquement pour les hypothèses « drones 50 kg »
    P = choose_operating_point(P);
end
end
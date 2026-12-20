function C = sensor_catalog()
%SENSOR_CATALOG  Catalogue des capteurs candidats du plateau (perception longue portée).
%
%   C = sensor_catalog()   -> C.<nom> : une structure par capteur
%
%   !!! VALEURS PLAUSIBLES (HYPOTHÈSES) tirées d'ordres de grandeur de fiches constructeur
%   publiques ; à remplacer par les vraies références (seul ce fichier est à modifier). !!!
%
%   Champs communs
%     label        texte affiché ; ref : composant typique qui a servi de modèle
%     kind         'lidar' | 'radar' | 'stereo' | 'mono' | 'thermal' | 'event' | 'tof' | 'telemetre'
%     rate         fréquence de mise à jour [Hz]
%     fov_h, fov_v champ horizontal / vertical total [rad] (secteur centré sur l'axe de visée)
%     range        portée de détection [m] par classe de cible (voir C.classes)
%     sigma_r      bruit en distance : sigma_r(1) + sigma_r(2)*r + sigma_r(3)*r^2 [m]
%     sigma_ang    bruit angulaire (azimut, élévation) [rad]
%     sigma_vr     bruit en vitesse radiale [m/s] (NaN : pas de mesure Doppler)
%     pd_near      probabilité de détection à courte distance [-] (décroît jusqu'à range)
%     far_rate     fausses alarmes par seconde dans tout le champ [1/s]
%     latency      latence de traitement [s]
%     mass, power  masse [kg] et puissance électrique [W] (capteur + fixation/câblage)
%     smoke        facteur de portée dans la fumée dense [-] (1 : insensible)
%     night        facteur de portée de nuit [-]
%     measures_range 1 si la distance est mesurée directement (0 : estimée par la taille apparente)
%     price_eur    prix unitaire indicatif [€ HT] (relevé le 26/11/2026, sources dans
%                  docs\specs_capteurs_lidar_camera.xlsx, feuille « Prix catalogue projet »)
%     model        (facultatif) fonction du modèle de détection (défaut : sensor_model_objet)
%
%   LiDAR RoboSense du tableau (17 entrées C.lidar_rs_<modèle>, modèle à lancer de rayons
%   sensor_model_lidar_raycast) : init\sensor_catalog_lidar_rs.m, généré depuis le classeur
%   par make_lidar_rs_catalog (voir docs\lidar_robosense.md).
%   Radars réels du tableau (6 entrées C.radar_<modèle>, modèle au niveau objet) :
%   init\sensor_catalog_radar.m, généré depuis la feuille « Radar » par make_radar_catalog
%   (voir docs\radars_reels.md).
%   Caméras, thermiques, événementielles et télémètres réels du tableau (24 entrées C.cam_<modèle>
%   et C.telem_<modèle>, modèle au niveau objet ; portée par classe « pixels sur cible ») :
%   init\sensor_catalog_camera.m, généré depuis la feuille « Caméras » par make_camera_catalog
%   (voir docs\cameras_reelles.md). Les caméras génériques cam_stereo, cam_tele, cam_thermal et
%   cam_event restent les références des architectures A à D et R1 à R4.

% Classes de cibles (colonnes de range)
C.classes = {'terrain_arbre', 'pylone_mat', 'ligne', 'drone', 'oiseau', 'vehicule'};
% Taux de change des prix relevés en dollars (hyp. nov. 2026, comme le classeur)
EUR_USD = 1.14;

% ---------------------------------------------------------------- LiDAR
C.lidar_mid360.label = 'LiDAR 360° courte portée'; C.lidar_mid360.ref = 'Livox Mid-360';
C.lidar_mid360.kind = 'lidar';
C.lidar_mid360.rate = 10;
C.lidar_mid360.fov_h = 2*pi; C.lidar_mid360.fov_v = deg2rad(59);
C.lidar_mid360.range = [40 40 15 25 15 40];     % 40 m à 10 % de réflectivité ; câbles fins mal vus
C.lidar_mid360.sigma_r = [0.02 0 0]; C.lidar_mid360.sigma_ang = deg2rad([0.15 0.15]);
C.lidar_mid360.sigma_vr = NaN;
C.lidar_mid360.pd_near = 0.99; C.lidar_mid360.far_rate = 0.2; C.lidar_mid360.latency = 0.05;
C.lidar_mid360.mass = 0.30; C.lidar_mid360.power = 6.5;
C.lidar_mid360.smoke = 0.3; C.lidar_mid360.night = 1.0; C.lidar_mid360.measures_range = 1;
C.lidar_mid360.points_per_s = 200e3;
C.lidar_mid360.price_eur = 979/EUR_USD;           % prix catalogue Livox (sept. 2026)

C.lidar_avia.label = 'LiDAR avant longue portée'; C.lidar_avia.ref = 'Livox Avia';
C.lidar_avia.kind = 'lidar';
C.lidar_avia.rate = 20;                          % hyp. : intégration 50 ms (motif non répétitif moins dense)
C.lidar_avia.fov_h = deg2rad(70); C.lidar_avia.fov_v = deg2rad(77);
C.lidar_avia.range = [190 150 60 90 50 190];    % 190 m à 10 % de réflectivité
C.lidar_avia.sigma_r = [0.02 0 0]; C.lidar_avia.sigma_ang = deg2rad([0.05 0.05]);
C.lidar_avia.sigma_vr = NaN;
C.lidar_avia.pd_near = 0.99; C.lidar_avia.far_rate = 0.2; C.lidar_avia.latency = 0.06;
C.lidar_avia.mass = 0.55; C.lidar_avia.power = 9;
C.lidar_avia.smoke = 0.3; C.lidar_avia.night = 1.0; C.lidar_avia.measures_range = 1;
C.lidar_avia.points_per_s = 240e3;
C.lidar_avia.price_eur = 2079/EUR_USD;            % revendeur

% ---------------------------------------------------------------- Radars
C.radar_60g.label = 'Radar mmWave 60 GHz'; C.radar_60g.ref = 'TI IWR6843AOP (module + boîtier)';
C.radar_60g.kind = 'radar';
C.radar_60g.rate = 30;
C.radar_60g.fov_h = deg2rad(120); C.radar_60g.fov_v = deg2rad(120);
C.radar_60g.range = [60 60 15 35 20 60];        % drone ~0,01-0,1 m^2 ; ligne : mauvais à 60 GHz
C.radar_60g.sigma_r = [0.05 0 0]; C.radar_60g.sigma_ang = deg2rad([5 10]);
C.radar_60g.sigma_vr = 0.1;
C.radar_60g.pd_near = 0.95; C.radar_60g.far_rate = 1.0; C.radar_60g.latency = 0.04;
C.radar_60g.mass = 0.08; C.radar_60g.power = 3;
C.radar_60g.smoke = 0.95; C.radar_60g.night = 1.0; C.radar_60g.measures_range = 1;
C.radar_60g.price_eur = 178.8/EUR_USD;            % carte IWR6843AOPEVM (DigiKey)

C.radar_77g.label = 'Radar imageur 77 GHz longue portée'; C.radar_77g.ref = 'classe Continental ARS548 / smartmicro';
C.radar_77g.kind = 'radar';
C.radar_77g.rate = 20;
C.radar_77g.fov_h = deg2rad(100); C.radar_77g.fov_v = deg2rad(30);
C.radar_77g.range = [200 200 80 120 60 250];    % les lignes électriques sont vues (diffusion de Bragg)
C.radar_77g.sigma_r = [0.15 0 0]; C.radar_77g.sigma_ang = deg2rad([0.5 1.5]);
C.radar_77g.sigma_vr = 0.1;
C.radar_77g.pd_near = 0.95; C.radar_77g.far_rate = 0.5; C.radar_77g.latency = 0.05;
C.radar_77g.mass = 0.70; C.radar_77g.power = 20;
C.radar_77g.smoke = 0.95; C.radar_77g.night = 1.0; C.radar_77g.measures_range = 1;
C.radar_77g.price_eur = 2569/EUR_USD;             % ARS 548 RDI (revendeur)

% Radar 77 GHz grand angle (« coin » automobile) : champ 150° mais portée plus courte
C.radar_77g_large.label = 'Radar 77 GHz grand angle (coin)'; C.radar_77g_large.ref = 'classe Continental SRR / Bosch MRR coin';
C.radar_77g_large.kind = 'radar';
C.radar_77g_large.rate = 20;
C.radar_77g_large.fov_h = deg2rad(150); C.radar_77g_large.fov_v = deg2rad(30);
C.radar_77g_large.range = [120 120 50 75 40 150];
C.radar_77g_large.sigma_r = [0.15 0 0]; C.radar_77g_large.sigma_ang = deg2rad([1.0 2.0]);
C.radar_77g_large.sigma_vr = 0.1;
C.radar_77g_large.pd_near = 0.95; C.radar_77g_large.far_rate = 0.5; C.radar_77g_large.latency = 0.05;
C.radar_77g_large.mass = 0.35; C.radar_77g_large.power = 8;
C.radar_77g_large.smoke = 0.95; C.radar_77g_large.night = 1.0; C.radar_77g_large.measures_range = 1;
C.radar_77g_large.price_eur = 1245/EUR_USD;       % estimation (radar coin SRR, place de marché)

% ---------------------------------------------------------------- Caméras (détections abstraites)
C.cam_stereo.label = 'Caméra stéréo + détecteur'; C.cam_stereo.ref = 'classe Stereolabs ZED X Mini';
C.cam_stereo.kind = 'stereo';
C.cam_stereo.rate = 30;
C.cam_stereo.fov_h = deg2rad(110); C.cam_stereo.fov_v = deg2rad(80);
C.cam_stereo.range = [40 60 20 50 25 80];       % détection (pixels sur cible) ; profondeur utile ~20 m
C.cam_stereo.baseline = 0.05; C.cam_stereo.focal_px = 700; C.cam_stereo.sigma_disp = 0.25;   % [m], [px], [px]
C.cam_stereo.sigma_r = [0.02 0 NaN];            % NaN : remplacé par z^2 sigma_d / (f b) dans le modèle
C.cam_stereo.sigma_ang = deg2rad([0.15 0.15]);
C.cam_stereo.sigma_vr = NaN;
C.cam_stereo.pd_near = 0.95; C.cam_stereo.far_rate = 0.3; C.cam_stereo.latency = 0.06;
C.cam_stereo.mass = 0.20; C.cam_stereo.power = 4;
C.cam_stereo.smoke = 0.15; C.cam_stereo.night = 0.2; C.cam_stereo.measures_range = 1;
C.cam_stereo.price_eur = 549/EUR_USD;             % ZED X Mini (Stereolabs), hors carte GMSL2

C.cam_tele.label = 'Caméra mono téléobjectif + détecteur'; C.cam_tele.ref = 'capteur IMX 12 Mpx, focale 16 mm';
C.cam_tele.kind = 'mono';
C.cam_tele.rate = 30;
C.cam_tele.fov_h = deg2rad(30); C.cam_tele.fov_v = deg2rad(22);
C.cam_tele.range = [150 200 80 150 80 250];
C.cam_tele.sigma_r = [0 0.15 0];                % distance par la taille apparente : 15 %
C.cam_tele.sigma_ang = deg2rad([0.03 0.03]);
C.cam_tele.sigma_vr = NaN;
C.cam_tele.pd_near = 0.95; C.cam_tele.far_rate = 0.3; C.cam_tele.latency = 0.06;
C.cam_tele.mass = 0.10; C.cam_tele.power = 2.5;
C.cam_tele.smoke = 0.15; C.cam_tele.night = 0.2; C.cam_tele.measures_range = 0;
C.cam_tele.price_eur = 150/EUR_USD;               % estimation : module IMX477 + objectif 16 mm

C.cam_thermal.label = 'Caméra thermique LWIR + détecteur'; C.cam_thermal.ref = 'FLIR Boson 640, optique 50°';
C.cam_thermal.kind = 'thermal';
C.cam_thermal.rate = 30;
C.cam_thermal.fov_h = deg2rad(50); C.cam_thermal.fov_v = deg2rad(40);
C.cam_thermal.range = [60 60 25 70 50 120];     % contraste thermique ; lignes froides peu visibles
C.cam_thermal.sigma_r = [0 0.2 0];              % mono : distance par la taille apparente, 20 %
C.cam_thermal.sigma_ang = deg2rad([0.1 0.1]);
C.cam_thermal.sigma_vr = NaN;
C.cam_thermal.pd_near = 0.9; C.cam_thermal.far_rate = 0.3; C.cam_thermal.latency = 0.05;
C.cam_thermal.mass = 0.08; C.cam_thermal.power = 1.0;
C.cam_thermal.smoke = 1.0; C.cam_thermal.night = 1.0; C.cam_thermal.measures_range = 0;
C.cam_thermal.price_eur = 4204/EUR_USD;           % Boson 640 50° (GroupGets)

C.cam_event.label = 'Caméra événementielle'; C.cam_event.ref = 'Prophesee IMX636 (module)';
C.cam_event.kind = 'event';
C.cam_event.rate = 200;                         % détections asynchrones regroupées à 200 Hz
C.cam_event.fov_h = deg2rad(70); C.cam_event.fov_v = deg2rad(50);
C.cam_event.range = [0 30 15 50 40 60];         % ne voit que ce qui bouge dans l'image
C.cam_event.sigma_r = [0 0.25 0];
C.cam_event.sigma_ang = deg2rad([0.1 0.1]);
C.cam_event.sigma_vr = NaN;
C.cam_event.pd_near = 0.9; C.cam_event.far_rate = 2.0; C.cam_event.latency = 0.005;
C.cam_event.mass = 0.06; C.cam_event.power = 1.5;
C.cam_event.smoke = 0.3; C.cam_event.night = 0.6; C.cam_event.measures_range = 0;
C.cam_event.min_ang_rate = deg2rad(0.5);        % vitesse angulaire apparente minimale [rad/s]
C.cam_event.price_eur = 5000;                     % kit EVK4 (Prophesee), € HT

% ---------------------------------------------------------------- Calculateurs
C.cpu_orin_nx.label = 'Calculateur embarqué'; C.cpu_orin_nx.ref = 'NVIDIA Jetson Orin NX 16 Go + carte porteuse';
C.cpu_orin_nx.kind = 'compute'; C.cpu_orin_nx.mass = 0.25; C.cpu_orin_nx.power = 20;
C.cpu_orin_nx.price_eur = 999/EUR_USD;            % module, tarif 1 000 pcs (juillet 2026)
C.cpu_orin_nano.label = 'Calculateur embarqué léger'; C.cpu_orin_nano.ref = 'NVIDIA Jetson Orin Nano 8 Go + carte';
C.cpu_orin_nano.kind = 'compute'; C.cpu_orin_nano.mass = 0.18; C.cpu_orin_nano.power = 12;
C.cpu_orin_nano.price_eur = 399/EUR_USD;          % Orin Nano Super, kit de dév. (juillet 2026)
C.cpu_agx_orin.label = 'Calculateur central'; C.cpu_agx_orin.ref = 'NVIDIA Jetson AGX Orin 64 Go';
C.cpu_agx_orin.kind = 'compute'; C.cpu_agx_orin.mass = 0.65; C.cpu_agx_orin.power = 40;
C.cpu_agx_orin.price_eur = 2999/EUR_USD;          % module 64 Go, tarif 1 000 pcs (juillet 2026)
C.cpu_pi5_hailo8.label = 'Calculateur embarqué sobre'; C.cpu_pi5_hailo8.ref = 'Raspberry Pi 5 8 Go + AI HAT+ 26 TOPS (Hailo-8)';
C.cpu_pi5_hailo8.kind = 'compute'; C.cpu_pi5_hailo8.mass = 0.10; C.cpu_pi5_hailo8.power = 10; % hyp. : Pi 5 + HAT + dissipateur, 4-12 W (Pi) + ~2,5 W (Hailo)
C.cpu_pi5_hailo8.price_eur = (80 + 110)/EUR_USD;  % prix de liste Pi 5 8 Go + AI HAT+ 26 TOPS (12/2026)

% ---------------------------------------------------------------- Capteurs de la charge (option)
% Somme de l'existant (init_sensor_params) : IMU, GNSS, baro, Mid-360, 4 ToF, ultrason, radio
C.payload_kit.label = 'Charge instrumentée (IMU, GNSS, baro, Mid-360, ToF, ultrason, radio)';
C.payload_kit.ref = 'ICM-42688 + NEO-M9N + BMP388 + Mid-360 + 4 VL53L1X + MB1242';
C.payload_kit.kind = 'kit'; C.payload_kit.mass = 0.30 + 0.05 + 0.02 + 0.02 + 0.03 + 0.10 + 0.2;
C.payload_kit.power = 6.5 + 0.3 + 0.1 + 0.1 + 0.1 + 2 + 3;   % + radio + petit calculateur
C.payload_kit.price_eur = 1230/EUR_USD;          % estimation : Mid-360 979 $ + ~250 $ d'autres composants

% ---------------------------------------------------------------- LiDAR RoboSense (tableau)
R = sensor_catalog_lidar_rs();
f = fieldnames(R);
for k = 1:numel(f), C.(f{k}) = R.(f{k}); end

% ---------------------------------------------------------------- Radars réels (tableau)
% ARS 548, DRVEGRD 152 / 169, MR72, IWR6843AOP, EchoFlight : C.radar_<modèle>, générés depuis la
% feuille « Radar » du classeur par make_radar_catalog (voir docs\radars_reels.md). Les radars
% génériques ci-dessus (radar_60g, radar_77g, radar_77g_large) restent les références des
% architectures A à D.
R = sensor_catalog_radar();
f = fieldnames(R);
for k = 1:numel(f), C.(f{k}) = R.(f{k}); end

% ---------------------------------------------------------------- Caméras et télémètres réels (tableau)
% Raspberry Pi GS / HQ, Blackfly S, SIYI A8 mini, Hadron 640R, ZED X, OAK-D LR, D455, stéréo maison,
% flexx2, Boson / Boson+ / Lepton, EVK4, Triton2 EVS, GenX320, DVXplorer, LW20/C, TF03, LIDAR-Lite,
% SF45/B : C.cam_<modèle> et C.telem_<modèle>, générés depuis la feuille « Caméras » du classeur par
% make_camera_catalog (voir docs\cameras_reelles.md).
if exist('sensor_catalog_camera', 'file') == 2
    R = sensor_catalog_camera();
    f = fieldnames(R);
    for k = 1:numel(f), C.(f{k}) = R.(f{k}); end
end

% ---------------------------------------------------------------- Kits multi-caméras (hors classeur)
% Kit Arducam B0331 (4 x OV9782 synchronisées, 1 sortie MIPI) : C.cam_ard_ov9782_<objectif>,
% écrits à la main dans init\sensor_catalog_camera_kits.m (voir docs\kit_arducam.md)
if exist('sensor_catalog_camera_kits', 'file') == 2
    R = sensor_catalog_camera_kits();
    f = fieldnames(R);
    for k = 1:numel(f), C.(f{k}) = R.(f{k}); end
end
end

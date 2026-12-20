function S = init_sensor_params(arch, lidar360)
%INIT_SENSOR_PARAMS  Capteurs du PLATEAU (la charge) : architecture A/B/C/D + LiDAR 360° (option).
%
%   S = init_sensor_params()                 architecture 'C' (retenue), sans LiDAR 360°
%   S = init_sensor_params('D', 1)           architecture D + LiDAR Mid-360 sous le plateau
%   S = init_sensor_params(A)                A : structure d'architecture (sensor_architecture, sl_architecture)
%   S.arch        : architecture du plateau (sensor_architecture), S.catalog : sensor_catalog
%   S.lidar360    : 1 si un LiDAR Mid-360 retourné est ajouté sous le plateau (platform_sensor_detections)
%   Le reste de S décrit le kit de navigation (IMU, GNSS, ToF...) du scénario hérité S1.
%
%   !!! VALEURS PLAUSIBLES (HYPOTHÈSES) en attendant les vraies références Safran. !!!
%   Chaque valeur est suivie de sa source ou du composant typique qui a servi de modèle.
%   Pour brancher les vraies valeurs : modifier UNIQUEMENT ce fichier (voir docs\perception.md).
%
% Montage : chaque capteur a une position r [m] dans le repère corps FLU de la charge
% (origine au centre de masse, boîte 0,4 x 0,4 x 0,3 m) et une direction de visée.
% Les valeurs AirSim (projet AirSim\config\settings.json) sont en repère NED/FRD et ont été
% converties (y -> -y, z -> -z) et ramenées sur les faces de la boîte.

if nargin < 1 || isempty(arch), arch = 'C'; end
if nargin < 2, lidar360 = 0; end
S.catalog = sensor_catalog();
if isstruct(arch), S.arch = arch;                 % architecture déjà construite (Simulink, composée)
else, S.arch = sensor_architecture(arch); end
S.lidar360 = lidar360;

% --- Référence géographique (hypothèse : région de Toulouse) ---------------------
S.ref_lla = [43.6047, 1.4442, 150];      % lat [deg], lon [deg], altitude du sol au centre [m]
S.mag_field_enu = [0; 24.9; -39.9];      % champ terrestre ENU [µT] (France : 47 µT, inclinaison 58°)
S.seed = 10;                             % graine des bruits capteurs

% --- IMU (type TDK ICM-42688-P, MEMS grand public) ---------------------------------
S.imu.rate = 250;                        % [Hz] (diviseur de la fréquence de simulation 500 Hz)
S.imu.r = [0; 0; 0];                     % au centre de masse (bras de levier négligé)
S.imu.accel_range = 16*9.81;             % ±16 g [m/s^2]
S.imu.accel_noise_density = 70e-6*9.81;  % 70 µg/sqrt(Hz) -> [m/s^2/sqrt(Hz)]
S.imu.accel_bias_instability = 40e-6*9.81;   % 40 µg [m/s^2]
S.imu.accel_const_bias = [0.04; -0.03; 0.05];% biais résiduel après calibration [m/s^2]
S.imu.gyro_range = deg2rad(2000);        % ±2000 °/s [rad/s]
S.imu.gyro_noise_density = deg2rad(0.0028);  % 2,8 m°/s/sqrt(Hz) -> [rad/s/sqrt(Hz)]
S.imu.gyro_bias_instability = deg2rad(5/3600);  % 5 °/h [rad/s]
S.imu.gyro_const_bias = deg2rad([0.1; -0.08; 0.05]);   % biais résiduel [rad/s]
S.imu.mag_noise_density = 0.04;          % magnétomètre (type RM3100/IIS2MDC) [µT/sqrt(Hz)]
S.imu.mag_const_bias = [0.5; -0.3; 0.4]; % fer dur résiduel [µT]
S.imu.mag_rate = 50;                     % fréquence de fusion du magnétomètre [Hz]

% --- GNSS (type u-blox NEO-M9N, sans RTK) ------------------------------------------
S.gnss.rate = 10;                        % [Hz]
S.gnss.sigma_h = 1.5;                    % précision horizontale (1 sigma) [m]
S.gnss.sigma_v = 3.0;                    % précision verticale [m]
S.gnss.sigma_vel = 0.05;                 % précision en vitesse [m/s]
S.gnss.decay = 0.999;                    % corrélation de l'erreur de position (marche aléatoire amortie)
% Variante RTK (type u-blox ZED-F9P) : sigma_h = 0.01, sigma_v = 0.02

% --- Baromètre (type Bosch BMP388) -------------------------------------------------
S.baro.rate = 50;                        % [Hz]
S.baro.sigma = 0.10;                     % bruit blanc équivalent en altitude [m]
S.baro.bias = 1.0;                       % biais d'altitude (météo, effets aéro) [m]

% --- LiDAR Livox Mid-360 (fiche constructeur ; monté retourné sous la charge) -------
S.lidar.rate = 10;                       % trames par seconde [Hz]
S.lidar.points_per_s = 200000;           % [points/s]
S.lidar.points_per_frame_sim = 4000;     % points SIMULÉS par trame (sous-échantillonnage : 20 000 réels)
S.lidar.range_min = 0.1;                 % [m]
S.lidar.range_max = 40;                  % portée à 10 % de réflectivité [m] (70 m à 80 %)
S.lidar.fov_h = [-pi, pi];               % champ horizontal 360° (repère capteur)
S.lidar.fov_v = deg2rad([-7, 52]);       % champ vertical (repère capteur, z capteur vers le haut)
S.lidar.sigma_range = 0.02;              % précision en distance (1 sigma) [m]
S.lidar.sigma_angle = deg2rad(0.15);     % précision angulaire (1 sigma) [rad]
S.lidar.r = [0; 0; -0.15];               % centre de la face inférieure [m]
S.lidar.R_bs = diag([1, -1, -1]);        % capteur retourné (180° autour de x) : v_corps = R_bs v_capteur

% --- 4 ToF latéraux (type ST VL53L1X) ------------------------------------------------
S.tof.rate = 50;                         % [Hz]
S.tof.range_min = 0.04;                  % [m]
S.tof.range_max = 4.0;                   % [m] (AirSim : 4 m)
S.tof.sigma = 0.01;                      % bruit [m] ...
S.tof.sigma_rel = 0.01;                  % ... + 1 % de la distance
S.tof.cone_half_angle = deg2rad(13.5);   % champ 27° : on prend le premier écho dans le cône
S.tof.r = [0.2, -0.2, 0, 0;              % avant, arrière, gauche, droite (faces de la boîte) [m]
           0, 0, 0.2, -0.2;
           0, 0, 0, 0];
S.tof.dir = [1, -1, 0, 0;                % directions de visée (corps)
             0, 0, 1, -1;
             0, 0, 0, 0];

% --- Ultrason vers le sol (type MaxBotix MB1242) -----------------------------------
S.sonar.rate = 10;                       % [Hz]
S.sonar.range_min = 0.2;                 % [m]
S.sonar.range_max = 7.0;                 % [m] (AirSim : 7 m ; constructeur 7,65 m)
S.sonar.sigma = 0.01;                    % [m] ...
S.sonar.sigma_rel = 0.01;                % ... + 1 %
S.sonar.cone_half_angle = deg2rad(10);   % premier écho dans le cône
S.sonar.r = [0; 0.1; -0.15];             % face inférieure, décalé du LiDAR [m]
S.sonar.dir = [0; 0; -1];

% --- Caméras (paramètres conservés pour plus tard : les images sont rendues par AirSim) ---
S.cam_stereo.width = 640;  S.cam_stereo.height = 480;   % [px]
S.cam_stereo.fov_h = deg2rad(120);       % [rad]
S.cam_stereo.rate = 20;                  % [images/s]
S.cam_stereo.baseline = 0.12;            % [m]
S.cam_stereo.r = [0.2; 0; 0.1];          % face avant [m]
S.cam_stereo.pitch = deg2rad(-10);       % inclinée vers le bas [rad]
S.cam_thermal.width = 160;  S.cam_thermal.height = 120;   % type FLIR Lepton 3.5
S.cam_thermal.fov_h = deg2rad(57);
S.cam_thermal.rate = 8.7;
S.cam_thermal.r = [0.2; 0; 0.15];
S.cam_thermal.pitch = deg2rad(-10);
end

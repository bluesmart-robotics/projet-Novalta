function A = sensor_architecture(nom)
%SENSOR_ARCHITECTURE  Architectures capteurs candidates, montées sur le PLATEAU (la charge).
%
%   A = sensor_architecture('A' | 'B' | 'C' | 'D')     candidates (3 capteurs + calculateur)
%   A = sensor_architecture('C_LARGE' | 'C4_EXT' | 'C4_2R')   variantes de C (champ large, 4e capteur)
%   A = sensor_architecture('L1' | 'L2' | 'L3' | 'L4')   architectures LiDAR proposées le
%       26/11/2026 avec les LiDAR RoboSense du tableau (docs\architectures_lidar.md) :
%         L1 : 2 x M1 Plus empilés (+8,5° / -8,5°), recouvrement de ±4° sur la tranche de vol
%         L2 : radar 77 GHz + 2 x EMX empilés (+6° / -6°)  (tout temps : fumée)
%         L3 : EM4 frontal + 2 x E1R latéraux (±90°)       (fils lointains + flancs pour l'évitement)
%         L4 : M2 frontal + Fairy 96 360° sous le plateau   (longue portée devant + tour d'horizon)
%   A = sensor_architecture('LIDAR_RS_M1P')   un LiDAR RoboSense seul (+ calculateur), monté
%       selon son type (frontal, 360° sous le plateau, dôme) : comparaison des LiDAR du tableau
%   A = sensor_architecture('C+lidar_rs_em4')  une architecture + un ou plusieurs capteurs du
%       catalogue (séparés par « + ») ; un LiDAR du tableau prend son montage par défaut, les
%       autres capteurs sont montés vers l'avant (site -5°)
%   A.name, A.label, A.mounts (struct : sensor, yaw, pitch, r), A.computer
%
%   Depuis le 26/11/2026, les capteurs sont sur le plateau fixe qui porte l'équipement (la
%   charge), et non plus sur les drones. Montage dans le repère « plateau » FLU : x vers
%   l'avant (route sol), y à gauche, z vers le haut ; attitude du plateau fixe (init_platform).
%     yaw   : décalage de l'axe de visée par rapport à l'avant [rad] (+ vers la gauche)
%     pitch : site de l'axe de visée [rad] (< 0 : vers le bas, pour voir le relief devant)
%     r     : position du capteur par rapport au centre du plateau [m]
%   Les secteurs sont directionnels et FIXES : le plateau ne tourne pas (contrairement aux
%   drones en orbite), donc un secteur avant ne balaie plus l'horizon. Les côtés et l'arrière
%   ne sont vus que par les variantes à 4e capteur (C4_EXT, C4_2R) ou le LiDAR 360° en option.
%   Pour une architecture sur mesure : copier un cas et changer les noms de capteurs
%   (voir sensor_catalog) ; seul ce fichier est à modifier.
switch upper(nom)
    case 'A'
        A.label = 'A - Vision bas coût : stéréo + thermique + radar 60 GHz';
        A.mounts = struct('sensor', {'cam_stereo', 'cam_thermal', 'radar_60g'}, ...
            'yaw', {0, 0, 0}, 'pitch', {deg2rad(-10), deg2rad(-10), deg2rad(-5)}, ...
            'r', {[0.6; 0; 0], [0.6; 0; -0.05], [0.5; 0; -0.1]});
        A.computer = 'cpu_orin_nx';
    case 'B'
        A.label = 'B - LiDAR : LiDAR avant + stéréo + radar 60 GHz';
        A.mounts = struct('sensor', {'lidar_avia', 'cam_stereo', 'radar_60g'}, ...
            'yaw', {0, 0, 0}, 'pitch', {deg2rad(-10), deg2rad(-10), deg2rad(-5)}, ...
            'r', {[0.6; 0; -0.1], [0.6; 0; 0], [0.5; 0; -0.1]});
        A.computer = 'cpu_orin_nx';
    case 'C'
        A.label = 'C - Radar : radar 77 GHz + caméra télé + thermique';
        A.mounts = struct('sensor', {'radar_77g', 'cam_tele', 'cam_thermal'}, ...
            'yaw', {0, 0, 0}, 'pitch', {deg2rad(-5), deg2rad(-5), deg2rad(-10)}, ...
            'r', {[0.6; 0; -0.1], [0.6; 0; 0], [0.6; 0; -0.05]});
        A.computer = 'cpu_orin_nx';
    % ----- Variantes de C (étude du choix final, docs\choix_capteurs.md)
    case 'C_LARGE'
        A.label = 'C-large : radar 77 GHz grand angle 150° + caméra télé + thermique';
        A.mounts = struct('sensor', {'radar_77g_large', 'cam_tele', 'cam_thermal'}, ...
            'yaw', {0, 0, 0}, 'pitch', {deg2rad(-5), deg2rad(-5), deg2rad(-10)}, ...
            'r', {[0.6; 0; -0.1], [0.6; 0; 0], [0.6; 0; -0.05]});
        A.computer = 'cpu_orin_nx';
    case 'C4_EXT'
        A.label = 'C4-ext : C + radar grand angle tourné vers la droite (90°)';
        A.mounts = struct('sensor', {'radar_77g', 'cam_tele', 'cam_thermal', 'radar_77g_large'}, ...
            'yaw', {0, 0, 0, deg2rad(-90)}, 'pitch', {deg2rad(-5), deg2rad(-5), deg2rad(-10), deg2rad(-5)}, ...
            'r', {[0.6; 0; -0.1], [0.6; 0; 0], [0.6; 0; -0.05], [0; -0.3; -0.1]});
        A.computer = 'cpu_orin_nx';
    case 'C4_2R'
        A.label = 'C4-2R : C + 2e radar 77 GHz longue portée décalé de 60° vers la droite';
        A.mounts = struct('sensor', {'radar_77g', 'cam_tele', 'cam_thermal', 'radar_77g'}, ...
            'yaw', {0, 0, 0, deg2rad(-60)}, 'pitch', {deg2rad(-5), deg2rad(-5), deg2rad(-10), deg2rad(-5)}, ...
            'r', {[0.6; 0; -0.1], [0.6; 0; 0], [0.6; 0; -0.05], [0.4; -0.3; -0.1]});
        A.computer = 'cpu_orin_nx';
    case 'D'
        A.label = 'D - Hybride : LiDAR avant + radar 77 GHz + caméra événementielle';
        A.mounts = struct('sensor', {'lidar_avia', 'radar_77g', 'cam_event'}, ...
            'yaw', {0, 0, 0}, 'pitch', {deg2rad(-10), deg2rad(-5), deg2rad(-10)}, ...
            'r', {[0.6; 0; -0.1], [0.5; 0; -0.15], [0.6; 0; 0]});
        A.computer = 'cpu_orin_nx';
    % ----- Architectures LiDAR (docs\architectures_lidar.md) : LiDAR RoboSense du tableau
    % Deux LiDAR « automobiles » 120° x 25° empilés : l'un relevé, l'autre abaissé. Le site couvert
    % passe de 25° à 42°, et les deux champs se recouvrent sur ±4° autour de l'horizon, soit la
    % tranche de vol de l'enveloppe vue à 100 m (-3,1° à +3,5°). Synchronisés en opposition de
    % phase (gPTP), deux LiDAR à 10 Hz y rafraîchissent les obstacles à 20 Hz (exigence).
    case 'L1'
        A.label = 'L1 - LiDAR empilés : 2 x M1 Plus (+8,5° / -8,5°)';
        A.mounts = struct('sensor', {'lidar_rs_m1p', 'lidar_rs_m1p'}, ...
            'yaw', {0, 0}, 'pitch', {deg2rad(8.5), deg2rad(-8.5)}, ...
            'r', {[0.6; 0; 0.05], [0.6; 0; -0.15]});
        A.computer = 'cpu_orin_nx';                % 1,6 Mpts/s
    case 'L2'
        A.label = 'L2 - Tout temps : radar 77 GHz + 2 x EMX empilés (+6° / -6°)';
        A.mounts = struct('sensor', {'radar_77g', 'lidar_rs_emx', 'lidar_rs_emx'}, ...
            'yaw', {0, 0, 0}, 'pitch', {deg2rad(-5), deg2rad(6), deg2rad(-6)}, ...
            'r', {[0.5; 0; -0.3], [0.6; 0; 0.05], [0.6; 0; -0.15]});
        A.computer = 'cpu_orin_nx';                % 5,8 Mpts/s (hyp. : tient sur Orin NX)
    case 'L3'
        A.label = 'L3 - Haute résolution + flancs : EM4 frontal + 2 x E1R latéraux';
        A.mounts = struct('sensor', {'lidar_rs_em4', 'lidar_rs_e1r', 'lidar_rs_e1r'}, ...
            'yaw', {0, deg2rad(90), deg2rad(-90)}, 'pitch', {deg2rad(-5), deg2rad(-5), deg2rad(-5)}, ...
            'r', {[0.6; 0; -0.1], [0; 0.55; -0.1], [0; -0.55; -0.1]});
        A.computer = 'cpu_agx_orin';               % EM4 : 6 (version vendue) à 26 Mpts/s
    case 'L4'
        A.label = 'L4 - Frontal + 360° : M2 frontal + Fairy 96 sous le plateau';
        A.mounts = struct('sensor', {'lidar_rs_m2', 'lidar_rs_fairy96'}, ...
            'yaw', {0, 0}, 'pitch', {deg2rad(-5), 0}, ...
            'r', {[0.6; 0; -0.1], [0; 0; -0.9]});    % Fairy sur un mât de 0,5 m sous le plateau
        A.computer = 'cpu_orin_nx';                % 2,9 Mpts/s
    otherwise
        A = architecture_composee(nom);
        return
end
A.name = upper(nom);
end

% -----------------------------------------------------------------------------------
function A = architecture_composee(nom)
% 'LIDAR_<ID>' : un LiDAR du tableau seul ; '<ARCH>+<capteur>[+<capteur>...]' : ajout de capteurs
C = sensor_catalog();
parts = strtrim(strsplit(nom, '+'));
if isscalar(parts) && startsWith(upper(nom), 'LIDAR_')
    capteur = lower(nom);
    if ~isfield(C, capteur), capteur = ['lidar_rs_' lower(nom(7:end))]; end   % 'LIDAR_M1P'
    verifie(C, capteur, nom);
    A.label = sprintf('LiDAR seul : %s', C.(capteur).ref);
    A.mounts = struct('sensor', {}, 'yaw', {}, 'pitch', {}, 'r', {});
    A.mounts(1) = montage(C, capteur);
    A.computer = 'cpu_orin_nx';
    A.name = upper(nom);
    return
end
if numel(parts) < 2
    error('sensor_architecture:nom', ['Architecture inconnue : %s (A, B, C, D, C_LARGE, C4_EXT, C4_2R, ' ...
        'L1 à L4, LIDAR_<ID>, ou <ARCH>+<capteur>)'], nom);
end
A = sensor_architecture(parts{1});
for k = 2:numel(parts)
    capteur = lower(parts{k});
    verifie(C, capteur, nom);
    A.mounts(end+1) = montage(C, capteur);
    A.label = sprintf('%s + %s', A.label, C.(capteur).ref);
end
A.name = upper(nom);
end

function m = montage(C, capteur)
c = C.(capteur);
if isfield(c, 'mount_pitch')
    m = struct('sensor', capteur, 'yaw', 0, 'pitch', c.mount_pitch, 'r', c.mount_r);
else
    m = struct('sensor', capteur, 'yaw', 0, 'pitch', deg2rad(-5), 'r', [0.5; 0; -0.2]);
end
end

function verifie(C, capteur, nom)
if ~isfield(C, capteur) || ~isfield(C.(capteur), 'rate')
    error('sensor_architecture:capteur', 'Capteur inconnu dans « %s » : %s (voir sensor_catalog)', nom, capteur);
end
end

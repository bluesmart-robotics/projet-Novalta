function A = sensor_architecture(nom, regle_calculateur)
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
%   ----- Radars réels (feuille « Radar » du tableau, docs\radars_reels.md)
%   A = sensor_architecture('RADAR_ARS548')    un radar du tableau seul (+ calculateur)
%   A = sensor_architecture('C_ARS548')        C avec le radar ARS548 à la place du radar
%       générique (idem C_DRV152, C_DRV169, C_MR72, C_IWR6843, C_ECHOFLIGHT, tout radar_<id>)
%   A = sensor_architecture('R1' | 'R2' | 'R3' | 'R4')   architectures radar / mixtes proposées :
%         R1 : C_ARS548 + 2 x MR72 sur les flancs (±90°)        (flancs bas coût)
%         R2 : 2 x ARS548 empilés (+8° / -8°) + télé + thermique (site étendu, 40 Hz devant)
%         R3 : ARS548 + 2 x EMX empilés (+6° / -6°)              (L2 avec un radar réel)
%         R4 : C_ARS548 + EchoFlight (détection d'aéronefs)      (avant + DAA)
%   A = sensor_architecture('C_ARS548+radar_mr72@90+radar_mr72@-90')   composition libre :
%       capteur@lacet[@site] en degrés (lacet + vers la gauche, site < 0 vers le bas) ; sans
%       « @ », montage par défaut du capteur (vers l'avant). Mixtes radar + LiDAR possibles :
%       'RADAR_ARS548+lidar_rs_m1p@0@8+lidar_rs_m1p@0@-8'
%   ----- Caméras, thermiques, événementielles et télémètres réels (feuille « Caméras »,
%         docs\cameras_reelles.md)
%   A = sensor_architecture('CAM_RPI_GS16')     une caméra du tableau seule (+ Orin Nano)
%   A = sensor_architecture('TELEM_TF03_180')   un télémètre du tableau seul (+ Orin Nano)
%   A = sensor_architecture('V1' | ... | 'V8_AXE')  architectures légères autour du LiDAR Airy
%       (dôme tourné vers l'avant, 30° sous l'horizon : ±90° à l'horizon, pas 360°) et de caméras
%       (retour Safran : solution légère, sobre, quitte à ralentir) :
%         V1 : Airy + caméra télé global shutter Raspberry Pi (16 mm)
%         V2 : Airy + caméra industrielle Blackfly S (25 mm)
%         V3 : Airy + stéréo longue base maison (2 caméras GS 16 mm, base 50 cm)
%         V4 : Airy + caméra télé GS 16 mm + télémètre TF03 dans l'axe
%         V5 : Airy + Hadron 640R (visible 64 Mpx + thermique, jour / nuit)
%         V6 : Airy + caméra télé GS 16 mm + caméra événementielle GenX320
%         V7 : Airy + caméra télé GS 16 mm + stéréo grand angle ZED X 4 mm (menaces latérales)
%         V8 : Airy + 3 caméras RPi GS 6 mm (45°) à 0° / +45° / -45°, site -10° : identification
%              sur H ±67° (base proposée 09/12, docs\choix_architecture_40m.md)
%         V8_AXE : V8 + caméra télé GS 16 mm dans l'axe (au-delà de ~50 m)
%   A = sensor_architecture('K2' | 'K3' | 'K4')  Airy + kit Arducam B0331 synchronisé (1 sortie
%         MIPI), calculateur Raspberry Pi 5 + Hailo-8 : 2 x 75°, 3 x 42°, 4 x 35° (docs\kit_arducam.md)
%       Compositions libres : 'LIDAR_AIRY+cam_rpi_gs16+telem_tf03_180', 'V1+cam_boson640_18'...
%   A.name, A.label, A.mounts (struct : sensor, yaw, pitch, r), A.computer
%   Calculateur : choisir_calculateur(A, regle_calculateur) ; regle_calculateur 'nano' (défaut
%   depuis 16/12 : Orin NX écarté) | 'historique' (choix d'origine de chaque architecture,
%   gardé dans A.computer_ancien).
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
if nargin < 2 || isempty(regle_calculateur), regle_calculateur = 'nano'; end
A = archi_(nom);
A.computer_ancien = A.computer;
if ~strcmpi(regle_calculateur, 'historique')
    A.computer = choisir_calculateur(A, regle_calculateur);
end
end

% -----------------------------------------------------------------------------------
function A = archi_(nom)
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
    % ----- Architectures radar / mixtes (docs\radars_reels.md) : radars réels du tableau
    case 'R1'
        A.label = 'R1 - Radar réel + flancs : ARS 548 + télé + thermique + 2 x MR72 (±90°)';
        A.mounts = struct('sensor', {'radar_ars548', 'cam_tele', 'cam_thermal', 'radar_mr72', 'radar_mr72'}, ...
            'yaw', {0, 0, 0, deg2rad(90), deg2rad(-90)}, ...
            'pitch', {deg2rad(-5), deg2rad(-5), deg2rad(-10), deg2rad(-5), deg2rad(-5)}, ...
            'r', {[0.6; 0; -0.1], [0.6; 0; 0], [0.6; 0; -0.05], [0; 0.55; -0.1], [0; -0.55; -0.1]});
        A.computer = 'cpu_orin_nx';
    case 'R2'
        % Comme L1 avec des radars : site couvert ±22° (au lieu de ±14°), 2 x 20 Hz sur la tranche
        A.label = 'R2 - Radars empilés : 2 x ARS 548 (+8° / -8°) + télé + thermique';
        A.mounts = struct('sensor', {'radar_ars548', 'radar_ars548', 'cam_tele', 'cam_thermal'}, ...
            'yaw', {0, 0, 0, 0}, 'pitch', {deg2rad(8), deg2rad(-8), deg2rad(-5), deg2rad(-10)}, ...
            'r', {[0.6; 0; 0.05], [0.6; 0; -0.15], [0.6; 0; 0], [0.6; 0; -0.05]});
        A.computer = 'cpu_orin_nx';
    case 'R3'
        A.label = 'R3 - Mixte tout temps : ARS 548 + 2 x EMX empilés (+6° / -6°)';
        A.mounts = struct('sensor', {'radar_ars548', 'lidar_rs_emx', 'lidar_rs_emx'}, ...
            'yaw', {0, 0, 0}, 'pitch', {deg2rad(-5), deg2rad(6), deg2rad(-6)}, ...
            'r', {[0.5; 0; -0.3], [0.6; 0; 0.05], [0.6; 0; -0.15]});
        A.computer = 'cpu_orin_nx';                % comme L2 (hyp.)
    case 'R4'
        A.label = 'R4 - Avant + DAA : ARS 548 + EchoFlight + télé + thermique';
        A.mounts = struct('sensor', {'radar_ars548', 'radar_echoflight', 'cam_tele', 'cam_thermal'}, ...
            'yaw', {0, 0, 0, 0}, 'pitch', {deg2rad(-5), 0, deg2rad(-5), deg2rad(-10)}, ...
            'r', {[0.6; 0; -0.1], [0.5; 0; 0.15], [0.6; 0; 0], [0.6; 0; -0.05]});
        A.computer = 'cpu_orin_nx';
    % ----- Architectures légères avec caméras réelles (docs\cameras_reelles.md) : l'Airy (dôme
    % sous la charge, tourné vers l'avant) voit le proche sur ±90° à l'horizon (pas 360°), le
    % capteur de vision voit loin devant ; montages par défaut du catalogue (télé : axe sur l'horizon)
    case 'V1'
        A = legere_({'lidar_rs_airy', 'cam_rpi_gs16'}, 'cpu_orin_nano', ...
            'V1 - Léger : Airy + caméra télé global shutter (RPi GS 16 mm)');
    case 'V2'
        A = legere_({'lidar_rs_airy', 'cam_bfs_51s5c_25'}, 'cpu_orin_nano', ...
            'V2 - Léger industriel : Airy + Blackfly S 25 mm');
    case 'V3'
        A = legere_({'lidar_rs_airy', 'cam_stereo_gs16_b50'}, 'cpu_orin_nx', ...
            'V3 - Léger + distance : Airy + stéréo longue base maison (50 cm)');
    case 'V4'
        A = legere_({'lidar_rs_airy', 'cam_rpi_gs16', 'telem_tf03_180'}, 'cpu_orin_nano', ...
            'V4 - Léger + télémètre : Airy + RPi GS 16 mm + TF03 dans l''axe');
        A.mounts(3).r = [0.6; 0; -0.05];
    case 'V5'
        A = legere_({'lidar_rs_airy', 'cam_hadron640r'}, 'cpu_orin_nx', ...
            'V5 - Jour / nuit : Airy + Hadron 640R (64 Mpx + thermique)');
    case 'V6'
        A = legere_({'lidar_rs_airy', 'cam_rpi_gs16', 'cam_genx320'}, 'cpu_orin_nx', ...
            'V6 - Réactif : Airy + RPi GS 16 mm + événementielle GenX320');
        A.mounts(3).r = [0.6; 0.06; 0];
    case 'V7'
        % la télé voit loin dans l'axe (fils, pylônes) ; la stéréo 80° voit les menaces qui
        % arrivent de côté (drone intrus, oiseaux) et mesure la distance jusqu'à ~35 m
        A = legere_({'lidar_rs_airy', 'cam_rpi_gs16', 'cam_zedx_4mm'}, 'cpu_orin_nx', ...
            'V7 - Léger + flancs : Airy + RPi GS 16 mm + stéréo ZED X 4 mm (80°)');
        A.mounts(3).r = [0.6; 0; -0.08];
    case 'V8'
        % identification sur le champ exigé (H ±60°) : 3 caméras 45° qui se recouvrent de 0°
        % (±67° au total), ~21 px sur un arbre de 0,5 m à 44 m (hyp. 20 px pour classer)
        A = legere_({'lidar_rs_airy'}, 'cpu_orin_nano', ...
            'V8 - Identification ±67° : Airy + 3 x RPi GS 6 mm (0°, ±45°)');
        A = trois_gs6_(A);
    case 'V8_AXE'
        A = legere_({'lidar_rs_airy', 'cam_rpi_gs16'}, 'cpu_orin_nano', ...
            'V8_AXE - V8 + télé dans l''axe : Airy + 3 x RPi GS 6 mm + RPi GS 16 mm');
        A = trois_gs6_(A);
    case 'K2'
        % kit Arducam B0331, objectif d'origine 2,8 mm (75°) : 2 caméras à ±30° couvrent ±67°
        % mais ~12 px sur un arbre à 40 m (identification vers 24 m, hyp. 20 px)
        A = legere_({'lidar_rs_airy'}, 'cpu_pi5_hailo8', ...
            'K2 - Kit Arducam : Airy + 2 x OV9782 2,8 mm (±30°)');
        A = kit_(A, 'cam_ard_ov9782_28', [30 -30]);
    case 'K3'
        % kit Arducam B0331, objectifs M12 5 mm (~42°) : 3 caméras à 0° et ±42° couvrent ±63°
        A = legere_({'lidar_rs_airy'}, 'cpu_pi5_hailo8', ...
            'K3 - Kit Arducam : Airy + 3 x OV9782 5 mm (0°, ±42°)');
        A = kit_(A, 'cam_ard_ov9782_5mm', [0 42 -42]);
    case 'K4'
        % kit Arducam B0331 complet, objectifs M12 6 mm (~35°) : 4 caméras à ±17,5° et ±52,5°
        % couvrent ±70° avec ~25 px sur un arbre à 40 m
        A = legere_({'lidar_rs_airy'}, 'cpu_pi5_hailo8', ...
            'K4 - Kit Arducam : Airy + 4 x OV9782 6 mm (±17,5°, ±52,5°)');
        A = kit_(A, 'cam_ard_ov9782_6mm', [17.5 -17.5 52.5 -52.5]);
    otherwise
        A = architecture_composee(nom);
        return
end
A.name = upper(nom);
end

% -----------------------------------------------------------------------------------
function A = architecture_composee(nom)
% 'LIDAR_<ID>' / 'RADAR_<ID>' : un capteur du tableau seul ; 'C_<ID>' : C avec le radar <ID> du
% tableau ; '<ARCH>+<capteur>[@lacet[@site]][+<capteur>...]' : ajout de capteurs
C = sensor_catalog();
parts = strtrim(strsplit(nom, '+'));
if isscalar(parts) && (startsWith(upper(nom), 'LIDAR_') || startsWith(upper(nom), 'RADAR_') ...
        || startsWith(upper(nom), 'CAM_') || startsWith(upper(nom), 'TELEM_'))
    capteur = lower(nom);
    if ~isfield(C, capteur) && startsWith(upper(nom), 'LIDAR_')
        capteur = ['lidar_rs_' lower(nom(7:end))];                 % 'LIDAR_M1P'
    end
    verifie(C, capteur, nom);
    switch C.(capteur).kind
        case 'lidar',     genre = 'LiDAR';
        case 'radar',     genre = 'Radar';
        case 'telemetre', genre = 'Télémètre';
        otherwise,        genre = 'Caméra';
    end
    A.label = sprintf('%s seul : %s', genre, C.(capteur).ref);
    A.mounts = struct('sensor', {}, 'yaw', {}, 'pitch', {}, 'r', {});
    A.mounts(1) = montage(C, capteur);
    A.computer = 'cpu_orin_nx';
    if any(strcmp(genre, {'Caméra', 'Télémètre'})), A.computer = 'cpu_orin_nano'; end
    A.name = upper(nom);
    return
end
if isscalar(parts) && startsWith(upper(nom), 'C_') && isfield(C, ['radar_' lower(nom(3:end))])
    capteur = ['radar_' lower(nom(3:end))];                         % 'C_ARS548'
    A = archi_('C');
    A.mounts(1).sensor = capteur;
    A.label = sprintf('%s : C avec radar %s + caméra télé + thermique', upper(nom), C.(capteur).ref);
    A.name = upper(nom);
    return
end
if numel(parts) < 2
    error('sensor_architecture:nom', ['Architecture inconnue : %s (A, B, C, D, C_LARGE, C4_EXT, C4_2R, ' ...
        'L1 à L4, R1 à R4, V1 à V8, V8_AXE, K2 à K4, LIDAR_<ID>, RADAR_<ID>, CAM_<ID>, TELEM_<ID>, C_<ID radar>, ou ' ...
        '<ARCH>+<capteur>[@lacet[@site]])'], nom);
end
A = archi_(parts{1});
for k = 2:numel(parts)
    [capteur, m] = montage_compose(C, parts{k}, nom);
    A.mounts(end+1) = m;
    A.label = sprintf('%s + %s', A.label, C.(capteur).ref);
    if contains(parts{k}, '@'), A.label = sprintf('%s (%s)', A.label, extractAfter(parts{k}, '@')); end
end
A.name = upper(nom);
end

function [capteur, m] = montage_compose(C, part, nom)
% 'capteur' ou 'capteur@lacet' ou 'capteur@lacet@site' (degrés) ; un capteur tourné de côté est
% placé au bord du plateau dans la direction de son lacet
jetons = strtrim(strsplit(part, '@'));
capteur = lower(jetons{1});
verifie(C, capteur, nom);
m = montage(C, capteur);
angles = str2double(jetons(2:end));
if any(isnan(angles)) || numel(angles) > 2
    error('sensor_architecture:montage', 'Montage illisible dans « %s » : %s (capteur@lacet@site, en degrés)', nom, part);
end
if ~isempty(angles)
    m.yaw = deg2rad(angles(1));
    if abs(angles(1)) > 1e-9, m.r = [0.5*cos(m.yaw); 0.5*sin(m.yaw); m.r(3)]; end
end
if numel(angles) == 2, m.pitch = deg2rad(angles(2)); end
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

function A = trois_gs6_(A)
% ajoute 3 caméras RPi GS 6 mm à 0°, +45° et -45° de lacet, site -10°, au bord du plateau
for yaw = [0 45 -45]
    m = montage(sensor_catalog(), 'cam_rpi_gs6');
    m.yaw = deg2rad(yaw); m.pitch = deg2rad(-10);
    m.r = [0.5*cosd(yaw); 0.5*sind(yaw); 0];
    A.mounts(end+1) = m;
end
end

function A = kit_(A, cam, lacets)
% ajoute les caméras d'un kit synchronisé aux lacets donnés [°], site -10°, au bord du plateau
for yaw = lacets
    m = montage(sensor_catalog(), cam);
    m.yaw = deg2rad(yaw); m.pitch = deg2rad(-10);
    m.r = [0.5*cosd(yaw); 0.5*sind(yaw); 0];
    A.mounts(end+1) = m;
end
end

function A = legere_(capteurs, cpu, label)
% Architecture légère : capteurs du catalogue à leur montage par défaut
C = sensor_catalog();
A.label = label;
A.mounts = struct('sensor', {}, 'yaw', {}, 'pitch', {}, 'r', {});
for k = 1:numel(capteurs)
    verifie(C, capteurs{k}, label);
    A.mounts(k) = montage(C, capteurs{k});
end
A.computer = cpu;
end

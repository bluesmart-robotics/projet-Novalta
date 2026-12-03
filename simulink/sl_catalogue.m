function K = sl_catalogue()
%SL_CATALOGUE  Capteurs du catalogue (sensor_catalog) disponibles comme blocs Simulink.
%
%   K = sl_catalogue()
%   K.cles      clés du catalogue (ex. 'lidar_rs_airy'), dans l'ordre LiDAR, radars, caméras,
%               thermiques, événementielles, télémètres
%   K.libelles  libellés de la liste « Modèle » des blocs capteurs (uniques)
%   K.courts    noms courts pour les blocs et les figures (ex. 'Airy', 'ARS 548', 'caméra télé')
%   K.genres    'lidar' | 'radar' | 'camera' (visible, stéréo, ToF) | 'thermique' | 'evenementielle'
%               | 'telemetre'
%   K.montages  'front' (champ devant) | 'dome' (hémisphère) | '360' (tour d'horizon)
%   K.aucun     libellé de l'emplacement vide, '(aucun capteur)' : premier choix de chaque liste
%
%   Le résultat est gardé en mémoire : après une modification du catalogue, faire
%   « clear sl_catalogue » puis relancer construire_bibliotheque.

persistent K0
if ~isempty(K0), K = K0; return, end
C = sensor_catalog();
f = fieldnames(C);
cles = {};
genres = {};
for k = 1:numel(f)
    s = C.(f{k});
    if ~isstruct(s) || ~isfield(s, 'kind') || ~isfield(s, 'rate') || ~isfield(s, 'range')
        continue
    end
    switch s.kind
        case 'lidar',                   g = 'lidar';
        case 'radar',                   g = 'radar';
        case {'stereo', 'mono', 'tof'}, g = 'camera';
        case 'thermal',                 g = 'thermique';
        case 'event',                   g = 'evenementielle';
        case 'telemetre',               g = 'telemetre';
        otherwise,                      continue
    end
    cles{end+1} = f{k};   %#ok<AGROW>
    genres{end+1} = g;    %#ok<AGROW>
end
ordre = [];
for g = {'lidar', 'radar', 'camera', 'thermique', 'evenementielle', 'telemetre'}
    ordre = [ordre, find(strcmp(genres, g{1}))]; %#ok<AGROW>
end
cles = cles(ordre);
genres = genres(ordre);
n = numel(cles);
K.cles = cles;
K.genres = genres;
K.aucun = '(aucun capteur)';
K.libelles = cell(1, n);
K.courts = cell(1, n);
K.montages = cell(1, n);
for k = 1:n
    s = C.(cles{k});
    K.courts{k} = nom_court(cles{k}, s);
    K.montages{k} = type_montage(s);
    K.libelles{k} = s.label;
end
% libellés uniques (la liste « Modèle » des blocs les utilise comme identifiants)
for k = 1:n
    if nnz(strcmp(K.libelles, K.libelles{k})) > 1
        K.libelles{k} = sprintf('%s (%s)', K.libelles{k}, C.(cles{k}).ref);
    end
end
K0 = K;
end

function c = nom_court(cle, s)
switch cle
    case 'lidar_mid360',    c = 'Mid-360';
    case 'lidar_avia',      c = 'Avia';
    case 'radar_60g',       c = 'radar 60 GHz';
    case 'radar_77g',       c = 'radar 77 GHz';
    case 'radar_77g_large', c = 'radar 77 GHz coin';
    case 'cam_stereo',      c = 'caméra stéréo';
    case 'cam_tele',        c = 'caméra télé';
    case 'cam_thermal',     c = 'caméra thermique';
    case 'cam_event',       c = 'caméra événementielle';
    % caméras et télémètres du tableau (feuille « Caméras »)
    case 'cam_rpi_gs6',          c = 'RPi GS 6 mm';
    case 'cam_rpi_gs16',         c = 'RPi GS 16 mm';
    case 'cam_rpi_hq16',         c = 'RPi HQ 16 mm';
    case 'cam_bfs_51s5c_25',     c = 'Blackfly S 25 mm';
    case 'cam_siyi_a8',          c = 'SIYI A8 mini';
    case 'cam_hadron640r',       c = 'Hadron 640R';
    case 'cam_zedx_mini',        c = 'ZED X Mini';
    case 'cam_zedx_4mm',         c = 'ZED X 4 mm';
    case 'cam_oakd_lr',          c = 'OAK-D LR';
    case 'cam_d455',             c = 'RealSense D455';
    case 'cam_stereo_gs16_b50',  c = 'Stéréo GS base 50 cm';
    case 'cam_flexx2',           c = 'flexx2 ToF';
    case 'cam_boson640_50',      c = 'Boson 640 50°';
    case 'cam_bosonp640_32',     c = 'Boson+ 640 32°';
    case 'cam_boson640_18',      c = 'Boson 640 18°';
    case 'cam_lepton35',         c = 'Lepton 3.5';
    case 'cam_evk4_hd',          c = 'EVK4 HD';
    case 'cam_triton2_evs',      c = 'Triton2 EVS';
    case 'cam_genx320',          c = 'GenX320';
    case 'cam_dvxplorer_micro',  c = 'DVXplorer Micro';
    case 'telem_lw20c',          c = 'LW20-C';
    case 'telem_tf03_180',       c = 'TF03';
    case 'telem_lidarlite_v3hp', c = 'LIDAR-Lite v3HP';
    case 'telem_sf45b',          c = 'SF45-B';
    otherwise
        c = s.ref;
        c = regexprep(c, ['^(RoboSense|Continental \(Aumovio\)|smartmicro|Nanoradar \(Hunan Nanoradar\)|' ...
            'Texas Instruments|Echodyne)\s+'], '');
        c = regexprep(c, '\s+RDI$', '');
        c = regexprep(c, 'Helios \d+ \((H\d+F?\d*)\)', '$1');
        c = regexprep(c, 'Ruby Plus \(RP128\)', 'Ruby Plus');
        c = regexprep(c, 'Fairy \((\d+) lignes\)', 'Fairy $1');
end
c = strrep(c, '/', '-');                     % « / » interdit dans un nom de bloc Simulink
end

function m = type_montage(s)
if isfield(s, 'mount') && ~isempty(s.mount)
    m = s.mount;
elseif isfield(s, 'fov_h') && s.fov_h >= 2*pi - 1e-6
    m = '360';
else
    m = 'front';
end
end

function [S, fichier, ignores] = export_rsim(arch, varargin)
%EXPORT_RSIM  settings.json de RSim pour les LiDAR d'une architecture : mêmes grilles de tir, portées,
%   bruits, fausses alarmes et montages que sensor_model_lidar_raycast (catalogue sensor_catalog).
%
%   export_rsim('V8')                              écrit rsim\V8.json à la racine du projet (ignoré par git)
%   [S, fichier, ignores] = export_rsim('L1', 'file', 'C:\...\settings.json')
%   Options (nom / valeur) :
%     file        fichier écrit ('' : <racine>\rsim\<ARCH>.json)
%     vehicle     nom du véhicule RSim qui porte les capteurs ('Charge')
%     objects     obstacles Novalta (make_obstacle) posés dans un monde RSim de boîtes ; seules les
%                 formes 'box' statiques sont exportées pour l'instant ([] : pas de monde, RSim garde le
%                 sien : sol plat, ou --world <sauvegarde Minecraft / Horizon>)
%     origin_enu  point ENU placé à l'origine NED de RSim ([0; 0; 0])
%     floor       sol de pierre sous le monde de boîtes (false : le modèle MATLAB ne voit pas le sol)
%     decor_rho   réflectivité des blocs hors classes Novalta (sol, décor) (0,2, hyp. H96)
%     catalog     catalogue à exporter ([] : sensor_catalog())
%     seed        graine des bruits de RSim (7)
%   S : structure écrite (jsonencode) ; ignores : capteurs de l'architecture non exportés (caméras,
%   radars, télémètres, LiDAR « objet » sans grille comme Mid-360 et Avia), qui restent simulés par leur
%   modèle MATLAB.
%
%   Correspondance Novalta -> RSim (docs\rsim.md) :
%     az_lim, res_az   -> HorizontalFOVStart / End (signe inversé, FLU -> FRD), HorizontalResolution
%     el_lim, n_lines  -> VerticalFOVLower / Upper, NumberOfChannels (lignes de grid_)
%     rate             -> RotationsPerSecond ; montage 'front' -> ScanPattern Raster, sinon Rotating
%     range_max, range10, rho, range_min -> Range, Range10, Reflectivity (classe 0 = décor), MinRange
%     sigma_r, sigma_ang, far_rate        -> SigmaRange, SigmaAzimuth / Elevation, FalseAlarmRate
%     montage r, yaw, pitch               -> X, Y, Z, Yaw, Pitch (rsim_mount)
%   Non repris : beam_div (divergence du faisceau, objets fins) et facteur fumée (pas de fumée dans
%   RSim) ; avertissement si le catalogue les utilise.
o = struct('file', '', 'vehicle', 'Charge', 'objects', [], 'origin_enu', [0; 0; 0], 'floor', false, ...
    'decor_rho', 0.2, 'catalog', [], 'seed', 7);
for k = 1:2:numel(varargin)
    if ~isfield(o, varargin{k}), error('export_rsim:option', 'Option inconnue : %s', varargin{k}); end
    o.(varargin{k}) = varargin{k + 1};
end
C = o.catalog;
if isempty(C), C = sensor_catalog(); end
A = sensor_architecture(arch);

% ------------------------------------------------------------------ capteurs
capteurs = struct();
ignores = {};
for s = 1:numel(A.mounts)
    m = A.mounts(s); c = C.(m.sensor);
    nom = rsim_sensor_name(m.sensor, s);
    if ~(isfield(c, 'kind') && strcmp(c.kind, 'lidar') && isfield(c, 'res_az') && isfield(c, 'az_lim'))
        ignores{end+1} = nom; %#ok<AGROW>
        continue
    end
    if isfield(c, 'beam_div') && c.beam_div > 0
        warning('export_rsim:divergence', '%s : divergence du faisceau (%.2g rad) non reprise par RSim', nom, c.beam_div);
    end
    capteurs.(nom) = lidar_(c, m, o.decor_rho);
end
if isempty(fieldnames(capteurs))
    warning('export_rsim:vide', 'Architecture %s : aucun LiDAR à grille de tir à exporter', A.name);
end

% ------------------------------------------------------------------ settings.json
S = struct();
S.SettingsVersion = 1.2;
S.SimMode = 'Multirotor';
S.ClockSpeed = 1;
S.RSimSeed = o.seed;
S.Vehicles = struct(o.vehicle, struct('VehicleType', 'SimpleFlight', 'X', 0, 'Y', 0, 'Z', 0, ...
    'Sensors', capteurs));
[classes, blocs] = classes_(C);
S.RSim = struct();
S.RSim.Classes = classes;
if ~isempty(o.objects)
    S.RSim.World = monde_(o, blocs);
end

if isempty(o.file)
    racine = fileparts(fileparts(fileparts(fileparts(mfilename('fullpath')))));
    o.file = fullfile(racine, 'rsim', [regexprep(A.name, '[^\w-]', '_') '.json']);
end
dossier = fileparts(o.file);
if ~isempty(dossier) && ~exist(dossier, 'dir'), mkdir(dossier); end
fid = fopen(o.file, 'w', 'n', 'UTF-8');
if fid < 0, error('export_rsim:fichier', 'Écriture impossible : %s', o.file); end
fprintf(fid, '%s\n', jsonencode(S, 'PrettyPrint', true));
fclose(fid);
fichier = o.file;
fprintf('RSim : %d LiDAR de %s exportés dans %s\n', numel(fieldnames(capteurs)), A.name, fichier);
if ~isempty(ignores)
    fprintf('       non exportés (modèle MATLAB) : %s\n', strjoin(ignores, ', '));
end
fprintf('       lancer : rsim --settings "%s" --fast\n', fichier);
end

% =====================================================================================
function L = lidar_(c, m, rho0)
% Un LiDAR du catalogue -> capteur RSim (grille identique à grid_ de sensor_model_lidar_raycast)
res = rad2deg(c.res_az);
if c.az_lim(2) - c.az_lim(1) >= 2*pi - 1e-6
    h0 = -180; h1 = 180;                              % tour complet : naz = round(360 / res) colonnes
else
    % colonnes az_lim(1) + k res, k = 0..naz-1, en FLU (azimut + à gauche) ; RSim (FRD) les veut de
    % -az_max à -az_lim(1) : mêmes directions, même nombre de colonnes
    naz = floor((c.az_lim(2) - c.az_lim(1))/c.res_az + 1e-9) + 1;
    a1 = rad2deg(c.az_lim(1));
    h0 = -(a1 + (naz - 1)*res); h1 = -a1;
end
fov_v = c.el_lim(2) - c.el_lim(1);
if isfinite(c.n_lines) && c.n_lines >= 2
    nel = c.n_lines; dE = fov_v/(nel - 1);
else
    dE = c.res_el; nel = floor(fov_v/c.res_el + 1e-9) + 1;
end
motif = 'Rotating';
if isfield(c, 'mount') && strcmp(c.mount, 'front'), motif = 'Raster'; end
L = struct('SensorType', 6, 'Enabled', true, 'DataFrame', 'SensorLocalFrame', 'ScanPattern', motif, ...
    'RotationsPerSecond', c.rate, ...
    'HorizontalFOVStart', h0, 'HorizontalFOVEnd', h1, 'HorizontalResolution', res, ...
    'NumberOfChannels', nel, 'VerticalFOVLower', rad2deg(c.el_lim(1)), ...
    'VerticalFOVUpper', rad2deg(c.el_lim(1) + (nel - 1)*dE), ...
    'PointsPerSecond', round(360*c.rate*nel/res), ...   % pour AirSim, qui ignore la grille
    'Range', c.range_max, 'Range10', c.range10, 'MinRange', c.range_min, ...
    'Reflectivity', [rho0, c.rho(:).'], ...
    'SigmaRange', c.sigma_r(1), 'SigmaAzimuth', rad2deg(c.sigma_ang(1)), ...
    'SigmaElevation', rad2deg(c.sigma_ang(2)), 'FalseAlarmRate', c.far_rate, 'Segmentation', 'Class');
a = rsim_mount(m);
for f = fieldnames(a).'
    L.(f{1}) = a.(f{1});
end
end

function [K, blocs] = classes_(C)
% Classes Novalta (indices de C.classes ; 0 = décor) et blocs Minecraft correspondants (hyp. H97) :
% blocs « naturels » d'une sauvegarde (feuillages, troncs, barreaux, chaînes, paratonnerres) et un
% bloc plein par classe pour les boîtes exportées
blocs = {'minecraft:oak_leaves', 'minecraft:iron_block', 'minecraft:black_concrete', ...
    'minecraft:gray_concrete', 'minecraft:white_wool', 'minecraft:yellow_concrete'};
cl = @(nom) find(strcmp(C.classes, nom));
regles = containers.Map('KeyType', 'char', 'ValueType', 'double');
regles('*_leaves') = cl('terrain_arbre'); regles('*_log') = cl('terrain_arbre');
regles('*_wood') = cl('terrain_arbre');
regles('iron_block') = cl('pylone_mat'); regles('lightning_rod') = cl('pylone_mat');
regles('end_rod') = cl('pylone_mat');
regles('black_concrete') = cl('ligne'); regles('iron_bars') = cl('ligne'); regles('chain') = cl('ligne');
regles('gray_concrete') = cl('drone'); regles('white_wool') = cl('oiseau');
regles('yellow_concrete') = cl('vehicule');
K = struct('Names', {[{'decor'}, C.classes(:).']}, 'Blocks', regles, 'Vehicles', cl('drone'));
end

function W = monde_(o, blocs)
% Monde RSim de boîtes (NED) à partir des obstacles Novalta de forme 'box' (ENU, centre p, demi-côtés p2)
O = o.objects;
B = struct('Min', {}, 'Max', {}, 'Block', {});
autres = {};
for j = 1:numel(O)
    ob = O(j);
    if ~strcmp(ob.shape, 'box') || (isfield(ob, 'dynamic') && ob.dynamic)
        autres{end+1} = ob.name; %#ok<AGROW>
        continue
    end
    a = rsim_frames(ob.p - ob.p2, [], o.origin_enu);
    b = rsim_frames(ob.p + ob.p2, [], o.origin_enu);
    B(end+1) = struct('Min', min(a, b).', 'Max', max(a, b).', 'Block', blocs{ob.class}); %#ok<AGROW>
    if any(abs([a; b] - round([a; b])) > 1e-9)
        warning('export_rsim:grille', 'Boîte %s : bornes arrondies au mètre par RSim', ob.name);
    end
end
if ~isempty(autres)
    warning('export_rsim:formes', ['%d obstacles non exportés (formes cyl / seg / sphere ou mobiles : ' ...
        'étape suivante, obstacles Novalta dans RSim)'], numel(autres));
end
sol = false;
if o.floor, sol = 'minecraft:stone'; end
W = struct('Type', 'Boxes', 'Floor', sol, 'FloorSize', 400, 'Boxes', {num2cell(B)});  % liste JSON, même pour 1 boîte
end

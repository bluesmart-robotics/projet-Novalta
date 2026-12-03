function [lidars, cameras, implantation, tables] = charger_capteurs(fichier)
%CHARGER_CAPTEURS  Charge specs_capteurs_lidar_camera.xlsx en structures MATLAB.
%
%   [lidars, cameras, implantation, tables] = charger_capteurs()
%   [lidars, cameras, implantation, tables] = charger_capteurs(fichier)
%
%   Par défaut, le classeur est cherché dans le dossier parent de ce fichier
%   (dossier lidar), puis dans ..\docs (copie dans le simulateur : lidar_study).
%   Aucune toolbox n'est nécessaire.
%
%   lidars(k)       : toutes les colonnes de la feuille « LiDAR » (ligne 3 =
%                     noms de champs) + un champ .sim prêt pour la simulation :
%                       .UpdateRate [Hz]            .MaxRange [m]   .MaxRange10 [m]
%                       .MinRange [m]               .RangeAccuracy [m] (σ du bruit)
%                       .AzimuthResolution [°]      .ElevationResolution [°]
%                       .AzimuthLimits [min max] °  .ElevationLimits [min max] °
%                       .NbLignes (NaN si inconnu)
%                     + un champ .prix : .EUR_HT (prix unitaire indicatif, € HT),
%                       .OEM_USD (prix série constructeur auto, $), .type, .source
%                     Les noms reprennent les propriétés des générateurs de
%                     nuages de points des toolboxes UAV / Automated Driving.
%   cameras(k)      : colonnes de la feuille « Caméras » + .K (3x3), .ImageSize
%                     [H W], .RadialDistortion [k1 k2], .TangentialDistortion [p1 p2]
%   implantation(k) : .instance, .capteur_id, .type, .position [x y z] (m),
%                     .orientation [roulis tangage lacet] (°)
%   tables          : tables brutes (.lidar, .camera, .implantation)
%
%   Les lignes dont l'identifiant est vide ou commence par « EXEMPLE » sont ignorées.
%
%   Exemple :
%       lidars = charger_capteurs();
%       L = lidars(strcmp({lidars.id}, 'RS_M1P'));
%       disp(L.sim)

if nargin < 1 || isempty(fichier)
    % dossier parent (dossier lidar) ou docs\ du simulateur (copie dans Simulateur\lidar_study)
    ici = fileparts(mfilename('fullpath'));
    candidats = {fullfile(ici, '..', 'specs_capteurs_lidar_camera.xlsx'), ...
                 fullfile(ici, '..', 'docs', 'specs_capteurs_lidar_camera.xlsx')};
    fichier = candidats{1};
    for k = 1:numel(candidats)
        if isfile(candidats{k}), fichier = candidats{k}; break, end
    end
end
if ~isfile(fichier)
    error('charger_capteurs:introuvable', 'Classeur introuvable : %s', fichier);
end

% Si le classeur est ouvert dans Excel (fichier verrouillé), on lit une copie temporaire.
copie = '';
try
    detectImportOptions(fichier, 'Sheet', 'LiDAR');
catch
    copie = [tempname '.xlsx'];
    copyfile(fichier, copie);
    fichier = copie;
end

T_lidar = lire_feuille(fichier, 'LiDAR', 'id');
T_cam   = lire_feuille(fichier, 'Caméras', 'id');
T_impl  = lire_feuille(fichier, 'Implantation', 'instance');
if ~isempty(copie)
    delete(copie);
end
tables  = struct('lidar', T_lidar, 'camera', T_cam, 'implantation', T_impl);

% ---------------------------------------------------------------- LiDAR
lidars = table2struct(T_lidar);
for k = 1:numel(lidars)
    Lk = lidars(k);
    s = struct();
    s.UpdateRate          = num(Lk.UpdateRate);
    s.MaxRange            = num(Lk.MaxRange);
    s.MaxRange10          = num(Lk.MaxRange10);
    s.MinRange            = num(Lk.MinRange);
    s.RangeAccuracy       = num(Lk.RangeAccuracy);
    s.AzimuthResolution   = num(Lk.AzimuthResolution);
    s.ElevationResolution = num(Lk.ElevationResolution);
    s.AzimuthLimits       = [num(Lk.AzimuthLimits_min), num(Lk.AzimuthLimits_max)];
    s.ElevationLimits     = [num(Lk.ElevationLimits_min), num(Lk.ElevationLimits_max)];
    s.NbLignes            = num(Lk.Nb_lignes);
    lidars(k).sim = s;
    p = struct();
    p.EUR_HT  = champ_num(Lk, 'Prix_EUR_HT');
    p.OEM_USD = champ_num(Lk, 'Prix_OEM_USD');
    p.type    = champ_txt(Lk, 'Prix_type');
    p.source  = champ_txt(Lk, 'Prix_source');
    lidars(k).prix = p;
end

% ---------------------------------------------------------------- Caméras
cameras = table2struct(T_cam);
for k = 1:numel(cameras)
    C = cameras(k);
    cameras(k).K = [num(C.fx_px) 0 num(C.cx_px); 0 num(C.fy_px) num(C.cy_px); 0 0 1];
    cameras(k).ImageSize = [num(C.Hauteur_px) num(C.Largeur_px)];
    cameras(k).RadialDistortion = nan2zero([num(C.k1) num(C.k2)]);
    cameras(k).TangentialDistortion = nan2zero([num(C.p1) num(C.p2)]);
end

% ---------------------------------------------------------------- Implantation
implantation = struct('instance', {}, 'capteur_id', {}, 'type', {}, ...
                      'position', {}, 'orientation', {});
for k = 1:height(T_impl)
    implantation(k).instance    = texte(T_impl.instance(k));
    implantation(k).capteur_id  = texte(T_impl.capteur_id(k));
    implantation(k).type        = texte(T_impl.type(k));
    implantation(k).position    = nan2zero([num(T_impl.x_m(k)) num(T_impl.y_m(k)) num(T_impl.z_m(k))]);
    implantation(k).orientation = nan2zero([num(T_impl.roll_deg(k)) num(T_impl.pitch_deg(k)) num(T_impl.yaw_deg(k))]);
end
end

% =====================================================================
function T = lire_feuille(fichier, feuille, cle)
% Ligne 3 = noms de variables, données à partir de la ligne 4.
opts = detectImportOptions(fichier, 'Sheet', feuille, ...
    'VariableNamesRange', 'A3', 'DataRange', 'A4');
opts.VariableNamingRule = 'preserve';
T = readtable(fichier, opts);

cles = string(T.(cle));
cles(ismissing(cles)) = "";
garder = strlength(strtrim(cles)) > 0 & ~startsWith(cles, "EXEMPLE");
T = T(garder, :);

% Les formules qui renvoient "" font parfois lire une colonne numérique comme
% du texte : on reconvertit toute colonne dont les valeurs non vides sont des nombres.
for v = 1:width(T)
    col = T.(v);
    if isnumeric(col) || islogical(col)
        continue
    end
    s = string(col);
    s(ismissing(s)) = "";
    s = strtrim(s);
    x = str2double(strrep(s, ',', '.'));
    if all(s == "" | ~isnan(x))
        T.(v) = x;          % colonne numérique (vide -> NaN)
    end
end
end

function x = num(v)
% Valeur scalaire numérique (NaN si vide ou texte).
if iscell(v), v = v{1}; end
if isnumeric(v) || islogical(v)
    if isempty(v), x = NaN; else, x = double(v(1)); end
else
    x = str2double(strrep(string(v), ',', '.'));
    if isempty(x), x = NaN; end
end
end

function s = texte(v)
if iscell(v), v = v{1}; end
if isnumeric(v) && (isempty(v) || all(isnan(v)))
    s = '';
else
    s = char(string(v));
end
end

function x = nan2zero(x)
x(isnan(x)) = 0;
end

function x = champ_num(S, nom)
% Champ numérique facultatif (NaN s'il n'existe pas : ancien classeur sans prix).
if isfield(S, nom), x = num(S.(nom)); else, x = NaN; end
end

function t = champ_txt(S, nom)
if isfield(S, nom), t = texte(S.(nom)); else, t = ''; end
end

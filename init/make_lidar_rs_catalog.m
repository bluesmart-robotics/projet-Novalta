function make_lidar_rs_catalog(fichier)
%MAKE_LIDAR_RS_CATALOG  Régénère init\sensor_catalog_lidar_rs.m depuis le tableau des LiDAR.
%
%   make_lidar_rs_catalog()            lit docs\specs_capteurs_lidar_camera.xlsx
%   make_lidar_rs_catalog(fichier)
%
%   À relancer après toute modification de la feuille « LiDAR » du classeur (specs, prix,
%   taux de change). Le fichier produit n'utilise pas Excel : le simulateur reste rapide et
%   reproductible. Lecture du classeur : charger_capteurs (dossier lidar_study, MATLAB pur).
%   Une valeur absente du classeur (masse, puissance) est remplacée par l'hypothèse de la
%   table HYP ci-dessous et signalée « hyp. » dans le fichier produit.
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if nargin < 1 || isempty(fichier)
    fichier = fullfile(racine, 'docs', 'specs_capteurs_lidar_camera.xlsx');
end
sortie = fullfile(racine, 'init', 'sensor_catalog_lidar_rs.m');

% Hypothèses pour les valeurs non publiées : {id, masse [kg], puissance [W], justification}
HYP = {'RS_M2',  0.69, 15, 'même boîtier que le M1 Plus';
       'RS_MX',  0.50, 10, 'boîtier 25 mm d''épaisseur, < 10 W (fiche)';
       'RS_EM4', 0.93, 20, '≈ 930 g (Generation Robots, version catalogue) ; puissance supposée';
       'RS_EMX', 0.60, 15, 'boîtier 120 x 80 x 30 mm ; valeurs supposées';
       'RS_E2',  0.20,  5, 'boîtier 60 x 60 x 43 mm ; ≤ 5 W (fiche)'};

L = charger_capteurs(fichier);
fid = fopen(sortie, 'w', 'n', 'UTF-8');
if fid < 0, error('make_lidar_rs_catalog:ecriture', 'Impossible d''écrire %s', sortie); end
nettoie = onCleanup(@() fclose(fid));
fprintf(fid, 'function R = sensor_catalog_lidar_rs()\n');
fprintf(fid, '%%SENSOR_CATALOG_LIDAR_RS  LiDAR RoboSense du tableau docs\\specs_capteurs_lidar_camera.xlsx.\n');
fprintf(fid, '%%\n%%   R = sensor_catalog_lidar_rs()   -> R.lidar_rs_<modèle> (ajoutés à sensor_catalog)\n');
fprintf(fid, '%%   FICHIER GÉNÉRÉ par make_lidar_rs_catalog le %s : ne pas le modifier à la main.\n', ...
    char(datetime('now', 'Format', 'dd/MM/yyyy')));
fprintf(fid, '%%   Pour changer une valeur : modifier le classeur, puis relancer make_lidar_rs_catalog.\n');
fprintf(fid, '%%   Hypothèses communes (réflectivités, divergence, seuil de détection, montage) :\n');
fprintf(fid, '%%   lidar_catalog_entry. Modèle de détection : sensor_model_lidar_raycast.\n');
fprintf(fid, '%%   Prix : € HT à l''unité, indicatifs (relevés le 26/11/2026, voir le classeur).\n');
fprintf(fid, 'R = struct();\n');
for k = 1:numel(L)
    Lk = L(k); s = Lk.sim;
    nom = ['lidar_' lower(Lk.id)];
    masse = val(Lk, 'Masse_g')/1000; puiss = val(Lk, 'Puissance_W'); note = '';
    h = find(strcmp(HYP(:, 1), Lk.id));
    if ~isempty(h)
        if ~isfinite(masse), masse = HYP{h, 2}; note = [note ' masse hyp.']; end
        if ~isfinite(puiss), puiss = HYP{h, 3}; note = [note ' puissance hyp.']; end
        if ~isempty(note), note = [note ' (' HYP{h, 4} ')']; end
    end
    fovh = val(Lk, 'FOV_H_deg');
    if fovh >= 359.9
        if s.ElevationLimits(1) >= -1e-6, montage = 'dome'; else, montage = '360'; end
    else
        montage = 'front';
    end
    fprintf(fid, '\n%% ----- %s (%s)%s\n', Lk.Modele, texte(Lk, 'Technologie'), note);
    fprintf(fid, 'e = struct(''label'', ''LiDAR RoboSense %s'', ''ref'', ''RoboSense %s'', ...\n', ...
        apos(Lk.Modele), apos(Lk.Modele));
    fprintf(fid, '    ''rate'', %g, ''range_max'', %g, ''range10'', %g, ''range_min'', %g, ''sigma_range'', %g, ...\n', ...
        s.UpdateRate, s.MaxRange, s.MaxRange10, s.MinRange, s.RangeAccuracy);
    fprintf(fid, '    ''az_lim_deg'', [%g %g], ''el_lim_deg'', [%g %g], ''res_az_deg'', %.6g, ''res_el_deg'', %.6g, ...\n', ...
        s.AzimuthLimits, s.ElevationLimits, s.AzimuthResolution, s.ElevationResolution);
    fprintf(fid, '    ''n_lines'', %g, ''points_per_s'', %g, ''mass'', %g, ''power'', %g, ...\n', ...
        s.NbLignes, val(Lk, 'Pts_s_simple'), masse, puiss);
    fprintf(fid, '    ''price_eur'', %.0f, ''price_type'', ''%s'', ''mount'', ''%s'');\n', ...
        Lk.prix.EUR_HT, apos(Lk.prix.type), montage);
    fprintf(fid, 'R.%s = lidar_catalog_entry(e);\n', nom);
end
fprintf(fid, 'end\n');
fprintf('%d LiDAR écrits dans %s\n', numel(L), sortie);
end

function x = val(S, f)
if isfield(S, f), x = S.(f); else, x = NaN; end
if iscell(x), x = x{1}; end
if ~isnumeric(x), x = str2double(string(x)); end
if isempty(x), x = NaN; end
x = double(x(1));
end

function t = texte(S, f)
t = '';
if isfield(S, f), t = char(string(S.(f))); end
if strcmp(t, '<missing>'), t = ''; end
end

function s = apos(s)
s = strrep(char(string(s)), '''', '''''');
end

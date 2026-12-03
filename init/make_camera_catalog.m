function make_camera_catalog(fichier)
%MAKE_CAMERA_CATALOG  Régénère init\sensor_catalog_camera.m depuis la feuille « Caméras » du tableau.
%
%   make_camera_catalog()            lit docs\specs_capteurs_lidar_camera.xlsx
%   make_camera_catalog(fichier)
%
%   À relancer après toute modification de la feuille « Caméras » (specs, colonnes « Simulation
%   MATLAB », prix) ou des paramètres caméra de la feuille « Paramètres » (W_traitement, tailles
%   et pixels par classe, gain thermique, réflectivités...). Même principe que make_radar_catalog :
%   le fichier produit n'utilise pas Excel, le simulateur reste rapide et reproductible. Lecture :
%   readcell (MATLAB de base, sans Excel ni toolbox). Ligne 3 de la feuille = noms de variables
%   lus ici (ne pas les renommer) ; une ligne par capteur à partir de la ligne 4 ; les lignes dont
%   l'identifiant est vide ou commence par EXEMPLE sont ignorées.
%   Identifiant RPI_GS16 -> capteur cam_rpi_gs16 ; un télémètre (kind = telemetre) TF03_180 ->
%   telem_tf03_180. Les valeurs calculées par formule doivent avoir été enregistrées par Excel
%   (ou LibreOffice) ; les portées par classe sont de toute façon recalculées par
%   camera_catalog_entry, avec les mêmes formules que le classeur.
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if nargin < 1 || isempty(fichier)
    fichier = fullfile(racine, 'docs', 'specs_capteurs_lidar_camera.xlsx');
end
sortie = fullfile(racine, 'init', 'sensor_catalog_camera.m');

X = readcell(fichier, 'Sheet', 'Caméras');
noms = cellfun(@texte_, X(3, :), 'UniformOutput', false);
col = @(n) find(strcmp(noms, n), 1);
requis = {'id', 'Modele', 'Fabricant', 'Type', 'Fiche', 'Largeur_px', 'FOV_H_deg', 'FOV_V_deg', ...
    'Prof_max_m', 'kind', 'rate', 'W_utile', 'fov_h_deg', 'fov_v_deg', 'sigma_r_m', 'sigma_r_rel', ...
    'baseline_m', 'sigma_disp_px', 'range_ref', 'rho_ref', 'beam_div_deg', 'latency', 'pd_near', ...
    'far_rate', 'smoke', 'night', 'mass_kg', 'power_W', 'Prix_EUR_HT', 'Prix_type', 'Hypotheses'};
manque = requis(cellfun(@(n) isempty(col(n)), requis));
if ~isempty(manque)
    error('make_camera_catalog:colonnes', 'Colonnes absentes de la ligne 3 de « Caméras » : %s', strjoin(manque, ', '));
end
P = parametres_(fichier);

fid = fopen(sortie, 'w', 'n', 'UTF-8');
if fid < 0, error('make_camera_catalog:ecriture', 'Impossible d''écrire %s', sortie); end
nettoie = onCleanup(@() fclose(fid));
fprintf(fid, 'function R = sensor_catalog_camera()\n');
fprintf(fid, '%%SENSOR_CATALOG_CAMERA  Caméras, thermiques, événementielles et télémètres de la feuille « Caméras »\n');
fprintf(fid, '%%   de docs\\specs_capteurs_lidar_camera.xlsx.\n%%\n');
fprintf(fid, '%%   R = sensor_catalog_camera()   -> R.cam_<modèle>, R.telem_<modèle> (ajoutés à sensor_catalog)\n');
fprintf(fid, '%%   FICHIER GÉNÉRÉ par make_camera_catalog le %s : ne pas le modifier à la main.\n', ...
    char(datetime('now', 'Format', 'dd/MM/yyyy')));
fprintf(fid, '%%   Pour changer une valeur : modifier le classeur, puis relancer make_camera_catalog.\n');
fprintf(fid, '%%   Portée par classe (pixels sur cible ; télémètres : équation LiDAR), montage : camera_catalog_entry.\n');
fprintf(fid, '%%   Modèle de détection : sensor_model_objet (niveau objet). Prix : € HT à l''unité, indicatifs.\n');
fprintf(fid, '%% Paramètres du modèle (feuille « Paramètres »)\n');
fprintf(fid, 'P = struct(''W_traitement'', %g, ''Sigma_px'', %g, ''Sigma_disparite'', %g, ''Ecart_prof'', %g, ...\n', ...
    P.W_traitement, P.Sigma_px, P.Sigma_disparite, P.Ecart_prof);
fprintf(fid, '    ''K_event'', %g, ''Vang_min_event'', %g, ...\n', P.K_event, P.Vang_min_event);
fprintf(fid, '    ''S'', [%s], ''N'', [%s], ...\n', num_(P.S), num_(P.N));
fprintf(fid, '    ''Kth'', [%s], ''Rho'', [%s]);\n', num_(P.Kth), num_(P.Rho));
fprintf(fid, 'R = struct();\n');
n = 0;
for r = 4:size(X, 1)
    id = texte_(X{r, col('id')});
    if isempty(id) || startsWith(upper(id), 'EXEMPLE'), continue, end
    v = @(nm) nombre_(X{r, col(nm)});
    t = @(nm) texte_(X{r, col(nm)});
    kind = lower(t('kind'));
    if strcmp(kind, 'telemetre'), pre = 'telem_'; else, pre = 'cam_'; end
    cle = [pre lower(id)];
    if ~isvarname(cle) || ~any(strcmp(kind, {'mono', 'stereo', 'tof', 'thermal', 'event', 'telemetre'})) ...
            || ~isfinite(v('rate')) || ~isfinite(v('fov_h_deg'))
        warning('make_camera_catalog:ligne', 'Ligne %d ignorée (identifiant « %s », type « %s », rate ou fov_h_deg invalides).', r, id, kind);
        continue
    end
    n = n + 1;
    fprintf(fid, '\n%% ----- %s %s', t('Fabricant'), t('Modele'));
    h = t('Hypotheses');
    if ~isempty(h), fprintf(fid, ' (hyp. : %s)', h); end
    fprintf(fid, '\n');
    fprintf(fid, 'e = struct(''id'', ''%s'', ''label'', ''%s'', ''ref'', ''%s %s'', ''src'', ''%s'', ''kind'', ''%s'', ...\n', ...
        apos_(id), apos_(libelle_(kind, t('Modele'))), apos_(t('Fabricant')), apos_(t('Modele')), apos_(t('Fiche')), kind);
    fprintf(fid, '    ''type_txt'', ''%s'', ''rate'', %g, ''w_utile'', %s, ''fov_h_deg'', %g, ''fov_v_deg'', %g, ...\n', ...
        apos_(t('Type')), v('rate'), num_(v('W_utile')), v('fov_h_deg'), v('fov_v_deg'));
    fprintf(fid, '    ''sigma_r_m'', %s, ''sigma_r_rel'', %s, ''baseline'', %s, ''sigma_disp'', %s, ...\n', ...
        num_(v('sigma_r_m')), num_(v('sigma_r_rel')), num_(v('baseline_m')), num_(v('sigma_disp_px')));
    fprintf(fid, '    ''range_ref'', %s, ''rho_ref'', %s, ''beam_div_deg'', %s, ''prof_max'', %s, ...\n', ...
        num_(v('range_ref')), num_(v('rho_ref')), num_(v('beam_div_deg')), num_(v('Prof_max_m')));
    fprintf(fid, '    ''latency'', %g, ''pd_near'', %g, ''far_rate'', %g, ''smoke'', %g, ''night'', %g, ...\n', ...
        v('latency'), v('pd_near'), v('far_rate'), v('smoke'), v('night'));
    fprintf(fid, '    ''mass'', %s, ''power'', %s, ''price_eur'', %s, ''price_type'', ''%s'');\n', ...
        num_(v('mass_kg')), num_(v('power_W')), prix_(v('Prix_EUR_HT')), apos_(t('Prix_type')));
    fprintf(fid, 'R.%s = camera_catalog_entry(e, P);\n', cle);
end
fprintf(fid, 'end\n');
fprintf('%d capteurs de vision et télémètres écrits dans %s\n', n, sortie);
clear sensor_catalog_camera
end

% -----------------------------------------------------------------------------------
function P = parametres_(fichier)
% Paramètres du modèle caméra, feuille « Paramètres » (valeurs par défaut si absents)
P = struct('W_traitement', 1920, 'Sigma_px', 0.5, 'Sigma_disparite', 0.4, 'Ecart_prof', 0.1, ...
    'K_event', 1, 'Vang_min_event', 0.5, 'S', [0.5 0.6 0.022 0.5 0.4 1.5], 'N', [12 11 1 12 18 22], ...
    'Kth', [2 1.5 1.5 2.3 3 2.4], 'Rho', [0.3 0.3 0.1 0.2 0.3 0.4]);
try
    Q = readcell(fichier, 'Sheet', 'Paramètres');
catch
    return
end
A = cellfun(@texte_, Q(:, 1), 'UniformOutput', false);
for nm = {'W_traitement', 'Sigma_px', 'Sigma_disparite', 'Ecart_prof', 'K_event', 'Vang_min_event'}
    i = find(strcmp(A, nm{1}), 1);
    if ~isempty(i) && size(Q, 2) >= 2 && isfinite(nombre_(Q{i, 2})), P.(nm{1}) = nombre_(Q{i, 2}); end
end
classes = {'arbre', 'pylone', 'ligne', 'drone', 'oiseau', 'vehicule'};
i0 = find(strcmp(A, 'Classe'), 1);
if isempty(i0) || size(Q, 2) < 5, return, end
for k = 1:numel(classes)
    i = find(strcmp(A(i0:end), classes{k}), 1) + i0 - 1;
    if isempty(i), continue, end
    x = cellfun(@nombre_, Q(i, 2:5));
    if isfinite(x(1)), P.S(k) = x(1); end
    if isfinite(x(2)), P.N(k) = x(2); end
    if isfinite(x(3)), P.Kth(k) = x(3); end
    if isfinite(x(4)), P.Rho(k) = x(4); end
end
end

function s = libelle_(kind, modele)
switch kind
    case 'mono',      s = 'Caméra';
    case 'stereo',    s = 'Caméra stéréo';
    case 'tof',       s = 'Caméra ToF';
    case 'thermal',   s = 'Caméra thermique';
    case 'event',     s = 'Caméra événementielle';
    otherwise,        s = 'Télémètre';
end
s = sprintf('%s %s', s, modele);
end

function t = texte_(c)
if ismissing_(c), t = ''; return, end
if isnumeric(c), t = num2str(c); else, t = strtrim(char(string(c))); end
t = regexprep(t, '\s+', ' ');                    % pas de retour à la ligne dans le .m produit
end

function x = nombre_(c)
if ismissing_(c), x = NaN; return, end
if isnumeric(c) || islogical(c), x = double(c); else, x = str2double(strrep(string(c), ',', '.')); end
if isempty(x), x = NaN; end
x = x(1);
end

function m = ismissing_(c)
m = isempty(c) || (isscalar(c) && ~ischar(c) && ismissing(c));
end

function s = num_(x)
if isempty(x), s = 'NaN'; return, end
if isscalar(x)
    if isfinite(x), s = sprintf('%.6g', x); else, s = 'NaN'; end
else
    s = strjoin(arrayfun(@(y) sprintf('%.6g', y), x, 'UniformOutput', false), ' ');
end
end

function s = prix_(x)
if isfinite(x), s = sprintf('%.2f', x); else, s = 'NaN'; end
end

function s = apos_(s)
s = strrep(char(string(s)), '''', '''''');
end

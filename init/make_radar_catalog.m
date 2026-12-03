function make_radar_catalog(fichier)
%MAKE_RADAR_CATALOG  Régénère init\sensor_catalog_radar.m depuis la feuille « Radar » du tableau.
%
%   make_radar_catalog()            lit docs\specs_capteurs_lidar_camera.xlsx
%   make_radar_catalog(fichier)
%
%   À relancer après toute modification de la feuille « Radar » du classeur (specs, colonnes
%   « Simulation MATLAB », prix) ou des SER par classe de la feuille « Paramètres ». Même
%   principe que make_lidar_rs_catalog : le fichier produit n'utilise pas Excel, le simulateur
%   reste rapide et reproductible. Lecture : readcell (MATLAB de base, sans Excel ni toolbox).
%   Ligne 3 de la feuille = noms de variables lus ici (ne pas les renommer) ; une ligne par
%   radar à partir de la ligne 4, jusqu'à la première ligne sans identifiant ; identifiant
%   ARS548 -> capteur radar_ars548.
%   Les valeurs calculées par formule doivent avoir été enregistrées par Excel (ou LibreOffice).
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if nargin < 1 || isempty(fichier)
    fichier = fullfile(racine, 'docs', 'specs_capteurs_lidar_camera.xlsx');
end
sortie = fullfile(racine, 'init', 'sensor_catalog_radar.m');

X = readcell(fichier, 'Sheet', 'Radar');
noms = cellfun(@texte_, X(3, :), 'UniformOutput', false);
col = @(n) find(strcmp(noms, n), 1);
requis = {'id', 'Modele', 'Fabricant', 'Fiche', 'rate', 'range_ref', 'ser_ref', 'fov_h_deg', ...
    'fov_v_deg', 'sigma_r', 'sigma_az_deg', 'sigma_el_deg', 'sigma_vr', 'latency', 'pd_near', ...
    'far_rate', 'mass_kg', 'power_W', 'Prix_EUR_HT', 'Prix_type', 'Hypotheses'};
manque = requis(cellfun(@(n) isempty(col(n)), requis));
if ~isempty(manque)
    error('make_radar_catalog:colonnes', 'Colonnes absentes de la ligne 3 de « Radar » : %s', strjoin(manque, ', '));
end
ser = ser_classes_(fichier);

fid = fopen(sortie, 'w', 'n', 'UTF-8');
if fid < 0, error('make_radar_catalog:ecriture', 'Impossible d''écrire %s', sortie); end
nettoie = onCleanup(@() fclose(fid));
fprintf(fid, 'function R = sensor_catalog_radar()\n');
fprintf(fid, '%%SENSOR_CATALOG_RADAR  Radars réels de la feuille « Radar » de docs\\specs_capteurs_lidar_camera.xlsx.\n');
fprintf(fid, '%%\n%%   R = sensor_catalog_radar()   -> R.radar_<modèle> (ajoutés à sensor_catalog)\n');
fprintf(fid, '%%   FICHIER GÉNÉRÉ par make_radar_catalog le %s : ne pas le modifier à la main.\n', ...
    char(datetime('now', 'Format', 'dd/MM/yyyy')));
fprintf(fid, '%%   Pour changer une valeur : modifier le classeur, puis relancer make_radar_catalog.\n');
fprintf(fid, '%%   Portée par classe (R ~ SER^(1/4)), fumée, montage : radar_catalog_entry.\n');
fprintf(fid, '%%   Modèle de détection : sensor_model_objet (niveau objet). Prix : € HT à l''unité, indicatifs.\n');
fprintf(fid, 'SER = [%s];   %% SER par classe [m^2] (feuille « Paramètres »)\n', sprintf('%g ', ser));
fprintf(fid, 'R = struct();\n');
n = 0;
for r = 4:size(X, 1)
    id = texte_(X{r, col('id')});
    if isempty(id), break, end                    % fin du tableau (la note est en dessous)
    v = @(nm) nombre_(X{r, col(nm)});
    nom = ['radar_' lower(id)];
    if ~isvarname(nom) || ~isfinite(v('rate')) || ~isfinite(v('range_ref'))
        warning('make_radar_catalog:ligne', 'Ligne %d ignorée (identifiant « %s » invalide ou rate / range_ref vides).', r, id);
        continue
    end
    n = n + 1;
    fprintf(fid, '\n%% ----- %s %s', texte_(X{r, col('Fabricant')}), texte_(X{r, col('Modele')}));
    h = texte_(X{r, col('Hypotheses')});
    if ~isempty(h), fprintf(fid, ' (hyp. : %s)', h); end
    fprintf(fid, '\n');
    fprintf(fid, 'e = struct(''label'', ''Radar %s'', ''ref'', ''%s %s'', ''src'', ''%s'', ...\n', ...
        apos_(texte_(X{r, col('Modele')})), apos_(texte_(X{r, col('Fabricant')})), ...
        apos_(texte_(X{r, col('Modele')})), apos_(texte_(X{r, col('Fiche')})));
    fprintf(fid, '    ''rate'', %g, ''range_ref'', %g, ''ser_ref'', %g, ''fov_h_deg'', %g, ''fov_v_deg'', %g, ...\n', ...
        v('rate'), v('range_ref'), v('ser_ref'), v('fov_h_deg'), v('fov_v_deg'));
    fprintf(fid, '    ''sigma_r'', %g, ''sigma_az_deg'', %g, ''sigma_el_deg'', %g, ''sigma_vr'', %g, ''latency'', %g, ...\n', ...
        v('sigma_r'), v('sigma_az_deg'), v('sigma_el_deg'), v('sigma_vr'), v('latency'));
    fprintf(fid, '    ''pd_near'', %g, ''far_rate'', %g, ''mass'', %g, ''power'', %g, ...\n', ...
        v('pd_near'), v('far_rate'), v('mass_kg'), v('power_W'));
    fprintf(fid, '    ''price_eur'', %s, ''price_type'', ''%s'', ''ser_classes'', SER);\n', ...
        prix_(v('Prix_EUR_HT')), apos_(texte_(X{r, col('Prix_type')})));
    fprintf(fid, 'R.%s = radar_catalog_entry(e);\n', nom);
end
fprintf(fid, 'end\n');
fprintf('%d radars écrits dans %s\n', n, sortie);
end

% -----------------------------------------------------------------------------------
function ser = ser_classes_(fichier)
% SER par classe, feuille « Paramètres » (noms SER_arbre ... SER_vehicule en colonne A)
noms = {'SER_arbre', 'SER_pylone', 'SER_ligne', 'SER_drone', 'SER_oiseau', 'SER_vehicule'};
ser = [4 4 0.1 0.5 0.03 10];                       % valeurs par défaut (radar_catalog_entry)
try
    P = readcell(fichier, 'Sheet', 'Paramètres');
catch
    return
end
for k = 1:numel(noms)
    i = find(cellfun(@(c) strcmp(texte_(c), noms{k}), P(:, 1)), 1);
    if ~isempty(i) && size(P, 2) >= 2 && isfinite(nombre_(P{i, 2})), ser(k) = nombre_(P{i, 2}); end
end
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

function s = prix_(x)
if isfinite(x), s = sprintf('%.2f', x); else, s = 'NaN'; end
end

function s = apos_(s)
s = strrep(char(string(s)), '''', '''''');
end

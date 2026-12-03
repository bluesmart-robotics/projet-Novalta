function A = sl_architecture(D, noms)
%SL_ARCHITECTURE  Architecture capteurs (format de sensor_architecture) à partir du signal
%   « Plateau capteurs » d'un modèle Simulink.
%
%   A = sl_architecture(D)
%   A = sl_architecture(D, noms)   noms : noms des blocs (un par ligne de D), gardés dans A.blocs
%   D : une ligne par capteur, [code x y z lacet site roulis] (voir sl_capteur_bloc) ; code 0 =
%       emplacement vide. L'ancien format à 6 colonnes (sans roulis) est accepté.
%   A.mounts : struct (sensor, yaw, pitch, r, roll, montage) comme sensor_architecture, avec
%              pitch = site de l'axe x du capteur [rad] (dôme et 360° : site de l'axe du dôme
%              - 90°) et roll = roulis autour de l'axe principal [rad] (voir sl_rotation)
%   A.courts : noms courts uniques (deux capteurs identiques : le site est ajouté, « EMX +6° »)
%   A.lacets, A.sites, A.roulis : angles des blocs [°] ; A.label : composition lisible ;
%   A.name = 'SIMULINK' ; A.computer : choisi par sl_bilan

K = sl_catalogue();
D = double(D);
if isvector(D) && any(numel(D) == [6 7]), D = D(:).'; end
if size(D, 2) == 6, D(:, 7) = 0; end
if size(D, 2) ~= 7
    error('sl:plateau', 'Signal du plateau illisible : %d colonnes au lieu de 7', size(D, 2));
end
if nargin < 2 || isempty(noms), noms = repmat({''}, size(D, 1), 1); end
garde = round(D(:, 1)) >= 1;              % emplacements vides (aucun capteur) ignorés
D = D(garde, :);
noms = noms(garde);
n = size(D, 1);
A.name = 'SIMULINK';
A.mounts = struct('sensor', {}, 'yaw', {}, 'pitch', {}, 'r', {}, 'roll', {}, 'montage', {});
A.courts = cell(1, n);
A.blocs = reshape(noms, 1, []);
A.lacets = D(:, 5).';
A.sites = D(:, 6).';
A.roulis = D(:, 7).';
for k = 1:n
    code = round(D(k, 1));
    site = D(k, 6);
    montage = K.montages{code};
    if any(strcmp(montage, {'dome', '360'}))
        pitch = site - 90;               % axe du dôme ou de rotation = axe z du capteur
    else
        pitch = site;
    end
    A.mounts(k) = struct('sensor', K.cles{code}, 'yaw', deg2rad(D(k, 5)), ...
        'pitch', deg2rad(pitch), 'r', D(k, 2:4).', 'roll', deg2rad(D(k, 7)), 'montage', montage);
    A.courts{k} = K.courts{code};
end
% noms courts uniques
base = A.courts;
for k = 1:n
    if nnz(strcmp(base, base{k})) > 1
        A.courts{k} = sprintf('%s %s°', base{k}, signe(A.sites(k)));
    end
end
for k = 1:n
    if nnz(strcmp(A.courts, A.courts{k})) > 1
        A.courts{k} = sprintf('%s (%d)', A.courts{k}, k);
    end
end
A.label = strjoin(A.courts, ' + ');
if n == 0, A.label = '(aucun capteur)'; end
A.computer = '';
end

function s = signe(a)
if a > 0
    s = sprintf('+%g', a);
elseif a < 0
    s = sprintf('−%g', -a);
else
    s = '0';
end
end

function A = sl_architecture(D)
%SL_ARCHITECTURE  Architecture capteurs (format de sensor_architecture) à partir du signal
%   « Plateau capteurs » d'un modèle Simulink.
%
%   A = sl_architecture(D)
%   D : une ligne par capteur, [code x y z lacet site] (voir sl_capteur_bloc) ; code 0 = vide
%   A.mounts : struct (sensor, yaw, pitch, r) comme sensor_architecture, avec pitch = site de
%              l'axe x du capteur [rad] (dôme et 360° : site de l'axe du dôme - 90°)
%   A.courts : noms courts uniques (deux capteurs identiques : le site est ajouté, « EMX +6° »)
%   A.label  : composition lisible ; A.name = 'SIMULINK' ; A.computer : choisi par sl_bilan

K = sl_catalogue();
D = double(D);
if isvector(D) && numel(D) == 6, D = D(:).'; end
if size(D, 2) ~= 6
    error('sl:plateau', 'Signal du plateau illisible : %d colonnes au lieu de 6', size(D, 2));
end
D = D(round(D(:, 1)) >= 1, :);           % emplacements vides (aucun capteur) ignorés
n = size(D, 1);
A.name = 'SIMULINK';
A.mounts = struct('sensor', {}, 'yaw', {}, 'pitch', {}, 'r', {});
A.courts = cell(1, n);
A.sites = D(:, 6).';
for k = 1:n
    code = round(D(k, 1));
    site = D(k, 6);
    if any(strcmp(K.montages{code}, {'dome', '360'}))
        pitch = site - 90;               % axe du dôme ou de rotation = axe z du capteur
    else
        pitch = site;
    end
    A.mounts(k) = struct('sensor', K.cles{code}, 'yaw', deg2rad(D(k, 5)), ...
        'pitch', deg2rad(pitch), 'r', D(k, 2:4).');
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

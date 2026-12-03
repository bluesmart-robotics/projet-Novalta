function cap = sl_capteurs_3d(A, P0)
%SL_CAPTEURS_3D  Capteurs d'une architecture prêts pour les figures 3D (couleur, pose, champ).
%
%   cap = sl_capteurs_3d(A, P0)
%   A  : sl_architecture (bloc « Plateau capteurs ») ou sensor_architecture
%   P0 : position du centre du plateau dans la scène [x y z] (m) ; [0 0 0] par défaut
%
%   cap(k) : cle, s (entrée du catalogue), court, bloc (nom du bloc Simulink ou ''), genre,
%            montage, r (position sur le plateau), O (position dans la scène), R (rotation
%            capteur -> scène, sl_rotation), orient ([roulis tangage lacet] en ° pour
%            simuler_lidar), couleur, az_lim, el_lim [rad], tour (360° en azimut), yaw, pitch,
%            roll [°]. Couleurs : une palette par famille (LiDAR bleus, radars oranges, caméras
%            vertes, thermiques roses, événementielles mauves, télémètres gris).

if nargin < 2 || isempty(P0), P0 = [0 0 0]; end
C = sensor_catalog();
K = sl_catalogue();
pal.lidar          = [0.13 0.40 0.86; 0.58 0.22 0.74; 0.00 0.55 0.60; 0.20 0.20 0.55; 0.75 0.20 0.45];
pal.radar          = [0.93 0.45 0.05; 0.75 0.30 0.00; 0.95 0.65 0.10];
pal.camera         = [0.10 0.60 0.30; 0.40 0.68 0.10; 0.05 0.42 0.25];
pal.thermique      = [0.85 0.15 0.35; 0.65 0.10 0.20];
pal.evenementielle = [0.45 0.25 0.80; 0.30 0.15 0.60];
pal.telemetre      = [0.25 0.25 0.25; 0.50 0.50 0.50];
compte = struct('lidar', 0, 'radar', 0, 'camera', 0, 'thermique', 0, 'evenementielle', 0, 'telemetre', 0);
n = numel(A.mounts);
if isfield(A, 'courts'), courts = A.courts; else, courts = {A.mounts.sensor}; end
if isfield(A, 'blocs') && numel(A.blocs) == n, blocs = A.blocs; else, blocs = repmat({''}, 1, n); end
cap = struct('cle', {}, 's', {}, 'court', {}, 'bloc', {}, 'genre', {}, 'montage', {}, 'r', {}, ...
    'O', {}, 'R', {}, 'orient', {}, 'couleur', {}, 'az_lim', {}, 'el_lim', {}, 'tour', {}, ...
    'yaw', {}, 'pitch', {}, 'roll', {});
for k = 1:n
    m = A.mounts(k);
    s = C.(m.sensor);
    i = find(strcmp(K.cles, m.sensor), 1);
    if isempty(i)
        g = 'camera'; montage = 'front';
    else
        g = K.genres{i}; montage = K.montages{i};
    end
    compte.(g) = compte.(g) + 1;
    p = pal.(g);
    coul = p(mod(compte.(g) - 1, size(p, 1)) + 1, :);
    [al, el] = sl_limites_champ(s);
    roll = 0;
    if isfield(m, 'roll') && ~isempty(m.roll), roll = rad2deg(m.roll); end
    yaw = rad2deg(m.yaw); pitch = rad2deg(m.pitch);
    if strcmp(montage, 'front'), roll_x = roll; else, roll_x = 0; end   % 360° : roulis sans effet
    cap(k) = struct('cle', m.sensor, 's', s, 'court', courts{k}, 'bloc', blocs{k}, 'genre', g, ...
        'montage', montage, 'r', m.r(:).', 'O', P0(:).' + m.r(:).', 'R', sl_rotation(m, montage), ...
        'orient', [roll_x -pitch yaw], 'couleur', coul, 'az_lim', al, 'el_lim', el, ...
        'tour', al(2) - al(1) >= 2*pi - 1e-6, 'yaw', yaw, 'pitch', pitch, 'roll', roll);
end
end

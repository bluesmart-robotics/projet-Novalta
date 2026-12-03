function M = build_elevation_map(lidar, pos, q, L, grille)
%BUILD_ELEVATION_MAP  Carte d'élévation 2,5D à partir des trames LiDAR et d'une pose.
%
%   M = build_elevation_map(lidar, pos, q, L, grille)
%   lidar  : D.lidar (pts_s : cellule de nuages en repère capteur)
%   pos, q : pose de la charge à l'instant de chaque trame (K x 3, K x 4) : vraie ou estimée
%   L      : S.lidar (montage r, R_bs)
%   grille : x_lim [xmin xmax], y_lim, res [m]
%   M      : x, y (centres), z (hauteur moyenne des points par cellule, NaN si vide), n (points)
%
%   Chaque point est ramené dans le monde avec la pose fournie : une erreur de pose déplace
%   ou incline donc la carte. C'est ce qui relie l'estimation d'état à la qualité de la perception.
res = grille.res;
M.x = (grille.x_lim(1) + res/2):res:(grille.x_lim(2) - res/2);
M.y = (grille.y_lim(1) + res/2):res:(grille.y_lim(2) - res/2);
nx = numel(M.x); ny = numel(M.y);
somme = zeros(ny, nx); n = zeros(ny, nx);
for j = 1:numel(lidar.pts_s)
    ps = lidar.pts_s{j};
    if isempty(ps), continue, end
    R = quat_to_rotmat(q(j, :).');
    pw = (pos(j, :).' + R*L.r(:) + R*L.R_bs*ps.').';
    ix = floor((pw(:, 1) - grille.x_lim(1))/res) + 1;
    iy = floor((pw(:, 2) - grille.y_lim(1))/res) + 1;
    ok = ix >= 1 & ix <= nx & iy >= 1 & iy <= ny;
    somme = somme + accumarray([iy(ok), ix(ok)], pw(ok, 3), [ny, nx]);
    n = n + accumarray([iy(ok), ix(ok)], 1, [ny, nx]);
end
M.z = somme./n;
M.z(n == 0) = NaN;
M.n = n;
end

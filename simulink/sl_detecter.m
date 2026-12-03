function res = sl_detecter(c, sc, L)
%SL_DETECTER  Ce que voit un capteur depuis sa position actuelle dans une scène de l'étude LiDAR.
%
%   res = sl_detecter(c, sc)       radar, caméras, télémètres : niveau objet
%   res = sl_detecter(c, sc, L)    LiDAR : une trame par lancer de rayons (L : sl_lidar_sim)
%   c  : un élément de sl_capteurs_3d (c.O : position dans la scène)
%   sc : scène (scene_btp, scene_foret)
%
%   res.P (n x 3) points vus, res.classe (n x 1) classe de la scène de chaque point, res.allege
%   (facteur d'allègement de la grille LiDAR, 1 sinon).
%   LiDAR : portée selon la réflectivité de la classe touchée (simuler_lidar, 'Portee',
%   'reflectivite'). Niveau objet, comme sensor_model_objet : le point le plus proche de chaque
%   élément de la scène, s'il est dans le champ et à portée pour sa classe, sans masquage ; le sol
%   n'est pas une détection.

classe_cat = [1 1 1 1 3 1 2 2 6 2];     % classes de la scène -> classes du catalogue
%            sol tronc feuil. branche câble béton grue échaf. engin poteau
if strcmp(c.genre, 'lidar')
    if nargin < 3 || isempty(L), L = sl_lidar_sim(c.cle, c.s, 4e5); end
    pose.position = c.O;
    pose.orientation = c.orient;
    [pts, info] = simuler_lidar(L, pose, sc, 'Portee', 'reflectivite');
    P = reshape(pts, [], 3);
    cl = info.classe(:);
    ok = isfinite(cl);
    res = struct('P', P(ok, :), 'classe', cl(ok), 'allege', L.allege);
else
    [Pe, Ce] = sl_points_proches(sc, c.O);
    w = Pe - c.O;
    dist = sqrt(sum(w .^ 2, 2));
    rc = c.s.range(classe_cat(Ce));
    vu = sl_dans_champ(c.s, c.R, w) & dist <= rc(:) & dist > 1 & Ce(:) ~= 1;
    Pe = Pe(vu, :); Ce = Ce(vu);
    [~, iu] = unique(round(Pe / 1.5), 'rows', 'stable');
    res = struct('P', Pe(iu, :), 'classe', Ce(iu), 'allege', 1);
end
end

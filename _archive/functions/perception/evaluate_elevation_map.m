function R = evaluate_elevation_map(M, world, n_min, seuil_obstacle)
%EVALUATE_ELEVATION_MAP  Compare une carte d'élévation à la vérité du monde.
%
%   R = evaluate_elevation_map(M, world, n_min, seuil_obstacle)
%   n_min          : nombre minimal de points pour qu'une cellule compte comme observée
%   seuil_obstacle : une cellule est un obstacle si sa hauteur dépasse le terrain nu de ce seuil [m]
%   R : rmse [m], biais [m], couverture (part des cellules observées), et pour les obstacles
%       rappel (obstacles vrais vus) et précision (obstacles détectés qui sont vrais)
[XX, YY] = meshgrid(M.x, M.y);
z_vrai = world_height(XX, YY, world);
sol = terrain_height(XX, YY, world);
obs = M.n >= n_min;
e = M.z(obs) - z_vrai(obs);
R.rmse = sqrt(mean(e.^2));
R.bias = mean(e);
ea = sort(abs(e));                       % 95e centile sans la Statistics Toolbox
if isempty(ea), R.err_p95 = NaN; else, R.err_p95 = ea(max(1, ceil(0.95*numel(ea)))); end   % carte vide : NaN
R.coverage = mean(obs(:));
R.n_cells = nnz(obs);
vrai_obs = (z_vrai - sol) > seuil_obstacle;
det_obs = (M.z - sol) > seuil_obstacle;
vp = nnz(vrai_obs & det_obs & obs);
R.recall = vp/max(1, nnz(vrai_obs & obs));
R.precision = vp/max(1, nnz(det_obs & obs));
R.z_true = z_vrai;
end

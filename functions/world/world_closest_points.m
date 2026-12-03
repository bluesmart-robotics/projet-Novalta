function [C, V, cls, ids] = world_closest_points(world, t, q)
%WORLD_CLOSEST_POINTS  Point le plus proche de q sur CHAQUE obstacle du monde (vectorisé).
%
%   [C, V, cls, ids] = world_closest_points(world, t, q)
%   q   : 3 x 1 point d'observation [m]
%   C   : 3 x M points les plus proches ; V : 3 x M vitesses des obstacles [m/s]
%   cls : 1 x M classes (indices de sensor_catalog().classes) ; ids : 1 x M indices dans world.objects
%   Les obstacles statiques sont traités en bloc (tableaux world.arr, construits par
%   prepare_world_arrays) ; les mobiles un par un (obstacle_closest_point).
if ~isfield(world, 'arr'), world = prepare_world_arrays(world); end
A = world.arr;
C = zeros(3, 0); V = zeros(3, 0); cls = zeros(1, 0); ids = zeros(1, 0);
% --- Cylindres statiques
if ~isempty(A.cyl_id)
    z = min(max(q(3), A.cyl_p(3, :)), A.cyl_p(3, :) + A.cyl_h);
    w = q(1:2) - A.cyl_p(1:2, :); nh = sqrt(sum(w.^2, 1));
    k = min(1, A.cyl_r./max(nh, 1e-9));
    xy = A.cyl_p(1:2, :) + w.*k;          % dans le disque : q lui-même
    C = [C, [xy; z]]; cls = [cls, A.cyl_cls]; ids = [ids, A.cyl_id];
end
% --- Segments statiques
if ~isempty(A.seg_id)
    ab = A.seg_b - A.seg_a;
    s = sum((q - A.seg_a).*ab, 1)./max(sum(ab.^2, 1), 1e-12);
    s = min(1, max(0, s));
    m = A.seg_a + ab.*s;
    w = q - m; nw = sqrt(sum(w.^2, 1));
    k = min(1, A.seg_r./max(nw, 1e-9));
    C = [C, m + w.*k]; cls = [cls, A.seg_cls]; ids = [ids, A.seg_id];
end
% --- Boîtes et sphères statiques
if ~isempty(A.box_id)
    C = [C, min(max(q, A.box_p - A.box_h), A.box_p + A.box_h)]; cls = [cls, A.box_cls]; ids = [ids, A.box_id];
end
if ~isempty(A.sph_id)
    w = q - A.sph_p; nw = sqrt(sum(w.^2, 1)); k = min(1, A.sph_r./max(nw, 1e-9));
    C = [C, A.sph_p + w.*k]; cls = [cls, A.sph_cls]; ids = [ids, A.sph_id];
end
V = zeros(3, size(C, 2));
% --- Obstacles mobiles
for j = A.dyn_id
    [c, ~, v] = obstacle_closest_point(world.objects(j), t, q);
    C = [C, c]; V = [V, v]; cls = [cls, world.objects(j).class]; ids = [ids, j]; %#ok<AGROW>
end
end

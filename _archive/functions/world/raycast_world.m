function t = raycast_world(o, d, t_max, world)
%RAYCAST_WORLD  Distance au premier impact de rayons sur le terrain ou les obstacles.
%
%   t = raycast_world(o, d, t_max, world)
%   o : origines 3 x M (ou 3 x 1, commune), d : directions UNITAIRES 3 x M (monde)
%   t : 1 x M distances [m] ; Inf si rien n'est touché avant t_max.
%
%   Terrain : marche le long du rayon au pas world.march_step jusqu'au premier point sous la
%   surface, puis interpolation linéaire de la hauteur au-dessus du terrain entre les deux
%   derniers points (erreur négligeable sur un terrain lisse).
%   Obstacles : intersection exacte rayon / boîte alignée (méthode des « slabs »).
M = size(d, 2);
if size(o, 2) == 1
    o = repmat(o, 1, M);
end
t = inf(1, M);

% --- Terrain ----------------------------------------------------------------------
s = (0:world.march_step:t_max + world.march_step).';          % K x 1
K = numel(s);
X = o(1, :) + s.*d(1, :);                                     % K x M
Y = o(2, :) + s.*d(2, :);
Z = o(3, :) + s.*d(3, :);
g = Z - terrain_height(X, Y, world);                          % hauteur au-dessus du sol
sous = g <= 0;
[touche, k1] = max(sous, [], 1);                              % premier indice sous le sol
for m = find(touche)
    k = k1(m);
    if k == 1
        t(m) = 0;
    else
        g0 = g(k - 1, m); g1 = g(k, m);
        t(m) = s(k - 1) + (s(k) - s(k - 1))*g0/(g0 - g1);
    end
end

% --- Obstacles -------------------------------------------------------------------
inv_d = 1./d;
for b = 1:size(world.boxes, 1)
    B = world.boxes(b, :);
    t1 = (B([1 3 5]).' - o).*inv_d;
    t2 = (B([2 4 6]).' - o).*inv_d;
    t_entree = max(min(t1, t2), [], 1);
    t_sortie = min(max(t1, t2), [], 1);
    ok = t_sortie >= max(t_entree, 0);
    t_imp = max(t_entree, 0);
    t(ok) = min(t(ok), t_imp(ok));
end
t(t > t_max) = Inf;
end

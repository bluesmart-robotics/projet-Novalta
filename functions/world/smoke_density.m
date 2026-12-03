function s = smoke_density(world, a, b)
%SMOKE_DENSITY  Densité de fumée moyenne le long de la ligne de visée a -> b, dans [0, 1].
%
%   s = smoke_density(world, a, b)     a, b : 3 x 1 [m]
%   world.smoke : niveau global (0 : air clair, 1 : fumée dense partout)
%   world.smoke_zones : une ligne par panache [xc yc rayon densité z_sommet] (colonne verticale)
%   On échantillonne la ligne de visée (20 points) et on garde le maximum entre le niveau
%   global et la fraction du trajet dans les panaches pondérée par leur densité.
s = world.smoke;
Z = world.smoke_zones;
if isempty(Z), return, end
u = linspace(0, 1, 20);
P = a + (b - a).*u;                          % 3 x 20
acc = zeros(1, 20);
for k = 1:size(Z, 1)
    dedans = hypot(P(1, :) - Z(k, 1), P(2, :) - Z(k, 2)) <= Z(k, 3) & P(3, :) <= Z(k, 5);
    acc = max(acc, Z(k, 4)*dedans);
end
s = max(s, mean(acc));
end

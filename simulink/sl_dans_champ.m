function v = sl_dans_champ(s, R, W)
%SL_DANS_CHAMP  Directions du repère plateau qui tombent dans le champ de vue d'un capteur.
%
%   v = sl_dans_champ(s, R, W)
%   s : entrée du catalogue (az_lim / el_lim [rad], sinon fov_h / fov_v centrés)
%   R : rotation capteur -> plateau (sl_rotation)
%   W : directions (n x 3) dans le repère plateau (pas forcément unitaires)
%   v : n x 1 logique

V = W * R;                                   % repère capteur (ligne par direction)
a = atan2(V(:, 2), V(:, 1));
e = atan2(V(:, 3), hypot(V(:, 1), V(:, 2)));
[al, el] = sl_limites_champ(s);
if al(2) - al(1) >= 2*pi - 1e-6
    vaz = true(size(a));
else
    vaz = a >= al(1) - 1e-9 & a <= al(2) + 1e-9;
end
v = vaz & e >= el(1) - 1e-9 & e <= el(2) + 1e-9;
end

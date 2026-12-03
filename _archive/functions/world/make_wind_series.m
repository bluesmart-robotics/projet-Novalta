function W = make_wind_series(P)
%MAKE_WIND_SERIES  Vent (monde) à chaque pas de temps : 3 x n, n = round(T/dt) + 1.
%
%   Vent moyen constant P.wind.const + (si P.wind.gust_on) rafales Dryden simplifiées :
%   chaque composante (longitudinale, latérale, verticale) est un bruit blanc filtré par un
%   premier ordre de constante de temps L/V (« turbulence figée » traversée à la vitesse V) :
%       w(k+1) = a w(k) + σ sqrt(1 - a^2) η(k),   a = exp(-V dt / L),   η ~ N(0, 1)
%   ce qui donne exactement la variance σ^2 et l'autocorrélation exp(-V τ / L) de Dryden
%   au premier ordre. Les axes longitudinal/latéral suivent la direction du vent moyen.
%   Le vent est supposé uniforme dans l'espace (même valeur pour les drones et la charge).
%   Le tirage est fait à l'avance (graine P.wind.seed) : la dynamique reste déterministe,
%   et la version Simulink lit exactement la même série.
dt = P.sim.dt;
n = round(P.sim.T/dt) + 1;
W = repmat(P.wind.const(:), 1, n);
if ~P.wind.gust_on
    return
end
w_h = P.wind.const(1:2);
if norm(w_h) > 1e-9
    e_u = [w_h/norm(w_h); 0];
else
    e_u = [1; 0; 0];
end
e_v = [-e_u(2); e_u(1); 0];
e_w = [0; 0; 1];
B = [e_u, e_v, e_w];

flux = RandStream('mt19937ar', 'Seed', P.wind.seed);
a = exp(-P.swarm.V*dt./P.wind.Lscale(:));
b = P.wind.sigma(:).*sqrt(1 - a.^2);
g = P.wind.sigma(:).*randn(flux, 3, 1);     % départ dans le régime stationnaire
for k = 1:n
    W(:, k) = W(:, k) + B*g;
    g = a.*g + b.*randn(flux, 3, 1);
end
end

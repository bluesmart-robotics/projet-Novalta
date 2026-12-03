function [P, info] = choose_operating_point(P, Vt)
%CHOOSE_OPERATING_POINT  Choisit la longueur de câble L et la vitesse orbitale V (aile donnée).
%
%   [P, info] = choose_operating_point(P)          Vt = 50 km/h
%   [P, info] = choose_operating_point(P, Vt)
%
%   Balaye L (de R - r_attache + 5 mm à + 3 m) et V, avec l'aile, la motorisation, N et la
%   charge de P. Retient le point dont la plus petite marge relative (CL, poussée, n, tension)
%   est la plus grande, en privilégiant les points faisables AUSSI en translation à Vt
%   (sinon : stationnaire seulement, info.cruise = 0). Écrit P.cable.L et P.swarm.V
%   (ne rappelle PAS derive_params : c'est fait par init_params ou par l'appelant).
if nargin < 2, Vt = 50/3.6; end
d = P.drone; dh = P.swarm.R - P.payload.attach_radius;
L_list = dh + [0.005:0.005:0.1, 0.12:0.02:0.5, 0.6:0.1:3];
V_list = max(10, d.V_min):0.5:d.V_max;
Pn = P; Pn.drone.S = d.span^2/d.AR; Pn.drone.k = 1/(pi*d.e*d.AR);
Pn.env.rho = 1.225*(1 - 2.25577e-5*P.env.h_rho)^4.25588;
best = struct('score', -Inf, 'L', NaN, 'V', NaN, 'cruise', 0);
for L = L_list
    Pn.cable.L = L;
    Pn.cable.k = P.cable.EA/L; if isfinite(P.cable.k_override), Pn.cable.k = P.cable.k_override; end
    for V = V_list
        e0 = orbit_equilibrium(Pn, V, 0);
        if ~e0.feasible, continue, end
        e1 = orbit_equilibrium(Pn, V, Vt);
        if e1.feasible, e = e1; bonus = 10; else, e = e0; bonus = 0; end
        marge = min([e.CL_margin/d.CL_lim, e.thrust_margin/max(e.thrust_req, 1), ...
            (d.n_max - e.n)/d.n_max, (P.cable.T_max - e.cable_tension)/P.cable.T_max]);
        if marge + bonus > best.score
            best = struct('score', marge + bonus, 'L', L, 'V', V, 'cruise', double(bonus > 0));
        end
    end
end
info = best;
if isfinite(best.L)
    P.cable.L = best.L; P.swarm.V = best.V;
else
    warning('choose_operating_point:aucun', ['Aucun point faisable (N = %d, charge %.0f kg, ' ...
        'R = %.0f m, envergure %.1f m) : paramètres inchangés. Voir run_feasibility.'], ...
        P.swarm.N, P.payload.m, P.swarm.R, d.span);
end
end

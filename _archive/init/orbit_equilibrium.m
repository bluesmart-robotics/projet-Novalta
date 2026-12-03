function eq = orbit_equilibrium(P, V, Vt)
%ORBIT_EQUILIBRIUM  Équilibre de l'orbite (« rotor ») et faisabilité.
%
%   eq = orbit_equilibrium(P, V)        Vt = |vitesse du centre - vent| (P.swarm.center_vel, P.wind.const)
%   eq = orbit_equilibrium(P, V, Vt)
%
%   V  : vitesse orbitale = vitesse sol des drones relative au centre [m/s]
%   Vt : vitesse de translation de l'essaim par rapport à l'air [m/s]
%
% 1. Équilibre dans le repère du centre (charge au centre, câbles dans les plans radiaux) :
%      chaque câble porte (m_p g + N m_c g/2)/N verticalement ; ell = L + T/k ; ell^2 = dh^2 + dz^2
%      drone : L_h + T dh/ell = m V^2/R (centripète) ;  L_v = m g + m_c g/2 + T dz/ell
%    La portance requise L = sqrt(L_h^2 + L_v^2) est la même tout autour du cercle.
% 2. Translation à Vt : la vitesse air varie de V - Vt (pale « reculante ») à V + Vt (« avançante »).
%    - l'aile doit fournir L à la vitesse air minimale avec CL <= CL_lim -> surface requise S_req ;
%    - l'accélération centripète n'est plus perpendiculaire à la vitesse sol : sa composante le long
%      de la trajectoire doit venir de la poussée, amplitude  F_t = |L_h| Vt / sqrt(V^2 + Vt^2).
%      Si le câble fournit toute la force centripète (L_h = 0), F_t = 0 : c'est le régime « rotor ».
% 3. Faisabilité avec l'aile réelle P.drone.S : CL <= CL_lim à V - Vt, poussée requise (traînée +
%    F_t) <= T_lim_frac x poussée disponible min(T_max, eta P_max / V_air), n <= n_max,
%    |φ| <= φ_max, V + Vt <= V_max, tension <= P.cable.T_max.
if nargin < 3
    Vt = norm(P.swarm.center_vel(:) - P.wind.const(1:2));
end
g = P.env.g; N = P.swarm.N; R = P.swarm.R; rho = P.env.rho;
d = P.drone; m = d.m; mp = P.payload.m;
mc = P.cable.lin_mass*P.cable.L;               % masse d'un câble [kg]

eq.V = V; eq.Vt = Vt;
eq.q_dyn = 0.5*rho*V^2;
dh = R - P.payload.attach_radius;
eq.depth_nominal = sqrt(max(P.cable.L^2 - dh^2, 0));  % dénivelé drone -> attache, câble rigide [m]
Fv = (mp*g + N*mc*g/2)/N;                       % part verticale portée par chaque câble [N]
champs = {'cable_tension', 'cable_length', 'cable_stretch', 'cable_dz', 'cable_angle', 'F_in', ...
    'F_down', 'payload_z', 'phi_nocable', 'n_nocable', 'CL_nocable', 'lift', 'Lh', 'Lv', 'phi', 'n', ...
    'CL', 'CD', 'thrust', 'V_stall', 'Va_min', 'Va_max', 'S_req', 'span_req', 'F_t', ...
    'thrust_req', 'power_req', 'thrust_avail', 'a_lat_g', 'CL_margin', 'thrust_margin'};
for c = 1:numel(champs), eq.(champs{c}) = NaN; end
eq.feasible = 0;
eq.limit = 'câble trop court (L <= R - r_attache)';
if P.cable.L <= dh
    return
end
T = Fv*P.cable.L/sqrt(P.cable.L^2 - dh^2);
for it = 1:50                                   % point fixe : l'allongement T/k change la géométrie
    ell = P.cable.L + T/P.cable.k;
    dz = sqrt(ell^2 - dh^2);
    T = Fv*ell/dz;
end
ell = P.cable.L + T/P.cable.k;
dz = sqrt(ell^2 - dh^2);

eq.cable_tension = T;                           % tension d'équilibre par câble [N]
eq.cable_length = ell;                          % longueur tendue [m]
eq.cable_stretch = ell - P.cable.L;             % allongement [m]
eq.cable_dz = dz;                               % dénivelé drone -> point d'attache [m]
eq.cable_angle = atan2(dh, dz);                 % angle du câble par rapport à la verticale [rad]
eq.F_in = T*dh/ell;                             % force horizontale du câble sur le drone, vers le centre [N]
eq.F_down = T*dz/ell + mc*g/2;                  % force verticale câble + demi-câble, vers le bas [N]
eq.payload_z = P.swarm.h - dz - P.payload.dims(3)/2;   % altitude du centre de masse de la charge [m]
eq.a_lat_g = V^2/R/g;                           % accélération centripète des drones [g]

% Sans câble (virage pur) : tan φ = V^2/(g R)
qS = 0.5*rho*V^2*d.S;
eq.phi_nocable = atan(V^2/(g*R));
eq.n_nocable = 1/cos(eq.phi_nocable);
eq.CL_nocable = eq.n_nocable*m*g/qS;

% Avec câble
eq.Lh = m*V^2/R - eq.F_in;
eq.Lv = m*g + eq.F_down;
eq.lift = hypot(eq.Lh, eq.Lv);
eq.phi = atan2(eq.Lh, eq.Lv);
eq.n = eq.lift/(m*g);
eq.CL = eq.lift/qS;
eq.CD = d.CD0 + d.k*eq.CL^2;
eq.thrust = qS*eq.CD;                           % sans translation, la poussée compense la traînée
eq.V_stall = sqrt(2*eq.lift/(rho*d.S*d.CL_max));

% Translation : vitesses air extrêmes, aile requise, poussée et puissance requises
eq.Va_min = V - Vt;
eq.Va_max = V + Vt;
if eq.Va_min <= 0
    eq.limit = 'vitesse orbitale < vitesse de translation';
    return
end
eq.S_req = 2*eq.lift/(rho*eq.Va_min^2*d.CL_lim);
eq.span_req = sqrt(eq.S_req*d.AR);
eq.F_t = abs(eq.Lh)*Vt/sqrt(V^2 + Vt^2);
Va = [eq.Va_min, sqrt(V^2 + Vt^2), eq.Va_max];  % reculant, travers (F_t max), avançant
Ft = [0, eq.F_t, 0];
qa = 0.5*rho*Va.^2*d.S;
CLa = eq.lift./qa;
Treq = qa.*(d.CD0 + d.k*CLa.^2) + Ft;
Tav = min(d.T_max, d.eta_prop*d.P_max./Va);
[marge_T, iw] = min(d.T_lim_frac*Tav - Treq);
eq.thrust_req = max(Treq);
eq.power_req = max(Treq.*Va)/d.eta_prop;        % puissance d'arbre requise [W]
eq.thrust_avail = Tav(iw);
eq.CL = max(CLa);                               % au point le plus lent
eq.CL_margin = d.CL_lim - eq.CL;
eq.thrust_margin = marge_T;

% Verdict (première limite atteinte)
if eq.CL_margin <= 0
    eq.limit = sprintf('CL = %.2f > %.2f à %.1f m/s (aile trop petite)', eq.CL, d.CL_lim, eq.Va_min);
elseif eq.thrust_margin <= 0
    eq.limit = sprintf('poussée requise %.0f N > %.0f %% de %.0f N disponibles', ...
        Treq(iw), 100*d.T_lim_frac, Tav(iw));
elseif eq.n > d.n_max
    eq.limit = sprintf('facteur de charge %.2f > %.1f', eq.n, d.n_max);
elseif abs(eq.phi) > d.phi_max
    eq.limit = sprintf('inclinaison %.0f° > %.0f°', rad2deg(abs(eq.phi)), rad2deg(d.phi_max));
elseif eq.Va_max > d.V_max
    eq.limit = sprintf('vitesse air %.1f > V_max %.0f m/s', eq.Va_max, d.V_max);
elseif T > P.cable.T_max
    eq.limit = sprintf('tension %.0f N > %.0f N admissibles', T, P.cable.T_max);
else
    eq.limit = 'faisable';
    eq.feasible = 1;
end
end

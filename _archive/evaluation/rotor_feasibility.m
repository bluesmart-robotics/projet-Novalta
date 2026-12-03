function Rz = rotor_feasibility(P_base, N, mp, V_list, L_list, Vt)
%ROTOR_FEASIBILITY  Dimensionnement de l'orbite « rotor » : aile requise et limites sur (V, L).
%
%   Rz = rotor_feasibility(P_base, N, m_p, V_list, L_list, Vt)
%
%   Pour chaque vitesse orbitale V et longueur de câble L : équilibre + translation Vt
%   (orbit_equilibrium), avec l'AILE DIMENSIONNÉE au juste nécessaire (S = S_req pour
%   CL = CL_lim à la vitesse air minimale V - Vt). On garde les points où, avec cette aile,
%   poussée/puissance, facteur de charge, inclinaison, V_max et tension sont respectés.
%   Rz.span_req (L x V), Rz.ok (L x V), Rz.best : pour chaque L, le V qui minimise l'envergure.
Pn = P_base; Pn.swarm.N = N; Pn.payload.m = mp;
ws = warning('off', 'derive_params:equilibre'); w2 = warning('off', 'derive_params:vent');
nL = numel(L_list); nV = numel(V_list);
Rz.N = N; Rz.mp = mp; Rz.Vt = Vt; Rz.V_list = V_list; Rz.L_list = L_list;
Rz.span_req = nan(nL, nV); Rz.ok = false(nL, nV); Rz.n = nan(nL, nV); Rz.tension = nan(nL, nV);
Rz.phi = nan(nL, nV); Rz.power = nan(nL, nV); Rz.thrust = nan(nL, nV); Rz.F_t = nan(nL, nV);
Rz.limit = cell(nL, nV); Rz.ratio_T = nan(nL, nV); Rz.a_lat_g = nan(nL, nV); Rz.dz = nan(nL, nV);
for iL = 1:nL
    Pn.cable.L = L_list(iL);
    Pn = derive_params(Pn);
    for iV = 1:nV
        e = orbit_equilibrium(Pn, V_list(iV), Vt);
        if ~isfinite(e.span_req)
            Rz.limit{iL, iV} = e.limit;
            continue
        end
        % aile au juste nécessaire (jamais plus petite que l'aile de base)
        Ps = Pn; Ps.drone.span = e.span_req*1.0001;
        Ps.drone.S = Ps.drone.span^2/Ps.drone.AR;
        e2 = orbit_equilibrium(Ps, V_list(iV), Vt);
        Rz.span_req(iL, iV) = e.span_req;
        Rz.ok(iL, iV) = e2.feasible == 1;
        Rz.limit{iL, iV} = e2.limit;
        Rz.n(iL, iV) = e2.n; Rz.tension(iL, iV) = e2.cable_tension; Rz.phi(iL, iV) = e2.phi;
        Rz.power(iL, iV) = e2.power_req; Rz.thrust(iL, iV) = e2.thrust_req; Rz.F_t(iL, iV) = e2.F_t;
        Rz.a_lat_g(iL, iV) = e2.a_lat_g; Rz.dz(iL, iV) = e2.cable_dz;
        % rapport poussée requise / poussée admise (> 1 : manque de poussée)
        Rz.ratio_T(iL, iV) = e2.thrust_req/(Pn.drone.T_lim_frac*e2.thrust_avail);
    end
end
warning(ws); warning(w2);
% Meilleur point par longueur de câble : envergure minimale parmi les points faisables
Rz.best = struct('L', {}, 'V', {}, 'span', {}, 'S', {}, 'n', {}, 'phi_deg', {}, 'tension', {}, ...
    'power_kW', {}, 'a_lat_g', {}, 'dz', {}, 'F_t', {});
for iL = 1:nL
    s = Rz.span_req(iL, :); s(~Rz.ok(iL, :)) = Inf;
    [smin, iV] = min(s);
    if isfinite(smin)
        Rz.best(end+1) = struct('L', L_list(iL), 'V', V_list(iV), 'span', smin, ...
            'S', smin^2/P_base.drone.AR, 'n', Rz.n(iL, iV), 'phi_deg', rad2deg(Rz.phi(iL, iV)), ...
            'tension', Rz.tension(iL, iV), 'power_kW', Rz.power(iL, iV)/1e3, ...
            'a_lat_g', Rz.a_lat_g(iL, iV), 'dz', Rz.dz(iL, iV), 'F_t', Rz.F_t(iL, iV));
    else
        Rz.best(end+1) = struct('L', L_list(iL), 'V', NaN, 'span', NaN, 'S', NaN, 'n', NaN, ...
            'phi_deg', NaN, 'tension', NaN, 'power_kW', NaN, 'a_lat_g', NaN, 'dz', NaN, 'F_t', NaN);
    end
end
end

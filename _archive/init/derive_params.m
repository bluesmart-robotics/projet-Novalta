function P = derive_params(P)
%DERIVE_PARAMS  Grandeurs dérivées, indices de l'état et équilibre de l'orbite.
%   À rappeler après toute modification d'un champ de P.
%
% Équilibre recherché : charge immobile au centre de l'orbite, qui tourne sur elle-même
% avec l'essaim (Ω = Vg/R) ; chaque câble est dans le plan vertical radial de son drone.
%   - chaque câble porte 1/N du poids de la charge (+ la moitié du poids du câble côté charge) :
%       T dz/ell = (m_p g + N m_c g/2)/N
%   - longueur tendue  ell = L + T/k ,  ell^2 = dh^2 + dz^2 ,  dh = R - r_attache
%   - sur le drone (palier, γ = 0), avec la moitié du poids du câble côté drone :
%       horizontal (vers le centre) : L_h + T dh/ell = m V^2 / R
%       vertical                    : L_v = m g + m_c g/2 + T dz/ell
%     -> inclinaison φ = atan(L_h / L_v), facteur de charge n = sqrt(L_h^2+L_v^2)/(m g)
%   Le câble est sans masse dans la DYNAMIQUE ; sa masse n'entre que dans ce bilan.

g = P.env.g;
N = P.swarm.N;

% --- Masse volumique (atmosphère standard) ---------------------------------
P.env.rho = 1.225*(1 - 2.25577e-5*P.env.h_rho)^4.25588;

% --- Drone : géométrie de l'aile -----------------------------------------------
P.drone.S = P.drone.span^2/P.drone.AR;            % surface alaire [m^2]
P.drone.k = 1/(pi*P.drone.e*P.drone.AR);          % coefficient de traînée induite [-]

% --- Copies utiles aux fonctions de dynamique (évite de passer P en entier) ---
P.drone.g = g;
P.drone.rho = P.env.rho;
P.payload.g = g;
P.payload.rho = P.env.rho;

% --- Charge : inertie de la boîte pleine et points d'attache ----------------
a = P.payload.dims(1); b = P.payload.dims(2); c = P.payload.dims(3);
mp = P.payload.m;
P.payload.J = diag([mp/12*(b^2 + c^2), mp/12*(a^2 + c^2), mp/12*(a^2 + b^2)]);
P.payload.J_inv = inv(P.payload.J);
ang = P.swarm.dir*2*pi*(0:N-1)/N;                 % attache i face au drone i
P.payload.r_attach = [P.payload.attach_radius*cos(ang);
                      P.payload.attach_radius*sin(ang);
                      c/2*ones(1, N)];            % point d'attache du câble i (repère corps) [m]
P.payload.yaw_offset = 0;                         % angle de l'attache 1 dans le repère corps [rad]

% --- Câble : raideur et amortissement -----------------------------------------
if isfinite(P.cable.k_override)
    P.cable.k = P.cable.k_override;
else
    P.cable.k = P.cable.EA/P.cable.L;
end
if isfinite(P.cable.c_override)
    P.cable.c = P.cable.c_override;
else
    P.cable.c = 2*P.cable.zeta*sqrt(P.cable.k*mp/N);
end
% Masse du câble : moitié reportée sur le drone, moitié sur la charge (masses ponctuelles)
P.cable.half_weight = P.cable.lin_mass*P.cable.L*g/2;   % [N]

% --- Indices de l'état X et de la commande U --------------------------------
% X = [drone 1 (6) ; ... ; drone N (6) ; charge (13)]
%   drone  : [x; y; z; V (vitesse air); γ (pente); χ (cap)]
%   charge : [p (3); v (3); q (4); ω corps (3)]
% U = [T_1; n_1; φ_1; ... ; T_N; n_N; φ_N]
P.idx.D_POS = 1:3;  P.idx.D_V = 4;  P.idx.D_GAMMA = 5;  P.idx.D_CHI = 6;  P.idx.D_SIZE = 6;
P.idx.P_POS = 1:3;  P.idx.P_VEL = 4:6;  P.idx.P_QUAT = 7:10;  P.idx.P_OMEGA = 11:13;  P.idx.P_SIZE = 13;
P.idx.drone = reshape(1:6*N, 6, N);    % colonne i = indices du drone i dans X
P.idx.payload = 6*N + (1:13);          % indices de la charge dans X
P.idx.nX = 6*N + 13;
P.idx.U = reshape(1:3*N, 3, N);        % colonne i = [T; n; φ] du drone i dans U
P.idx.nU = 3*N;

% --- Équilibre sans vent à la vitesse de consigne ---------------------------
eq = orbit_equilibrium(P, P.swarm.V);

% --- Vitesse minimale commandée et vitesse sol de référence ------------------
% V_min est relevée à 1,15 x la vitesse de décrochage du drone chargé.
P.drone.V_min = max(P.drone.V_min, 1.15*eq.V_stall);
% Chaque drone suit une position angulaire de référence θ_i(t) = θ0 + λ(2π(i-1)/N + Ω t)
% pour garder l'espacement 2π/N : vitesse sol constante Vg_ref = Ω R. Face au vent relatif
% (vent - vitesse de croisière du centre), la vitesse air vaut environ Vg_ref + |w_rel|,
% vent arrière Vg_ref - |w_rel|, qui doit rester au-dessus de V_min.
w_h = norm(P.wind.const(1:2) - P.swarm.center_vel(:));
P.swarm.Vg_ref = max(P.swarm.V, w_h + P.drone.V_min);
P.swarm.Omega = P.swarm.Vg_ref/P.swarm.R;      % vitesse angulaire de l'essaim [rad/s]
if w_h + P.swarm.Vg_ref > P.drone.V_max
    warning('derive_params:vent', ['Vent relatif de %.1f m/s : la vitesse air face au vent ' ...
        '(%.1f m/s) dépasse V_max = %.1f m/s.'], w_h, w_h + P.swarm.Vg_ref, P.drone.V_max);
end
if P.swarm.Vg_ref ~= P.swarm.V
    eq = orbit_equilibrium(P, P.swarm.Vg_ref);  % référence recalculée à la vitesse sol retenue
end
eq.payload_omega = P.swarm.dir*P.swarm.Omega;   % lacet de la charge (tourne avec l'essaim) [rad/s]
if ~eq.feasible
    warning('derive_params:equilibre', ...
        'Équilibre infaisable (N = %d, m_p = %.0f kg, V = %.1f m/s, Vt = %.1f m/s, L = %.3f m) : %s. Voir run_feasibility.', ...
        N, P.payload.m, eq.V, eq.Vt, P.cable.L, eq.limit);
end
P.eq = rmfield(eq, 'limit');                     % P reste purement numérique (Simulink)
end

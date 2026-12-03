function log = simulate_swarm(P, X0, W)
%SIMULATE_SWARM  Boucle de simulation en MATLAB pur (RK4 à pas fixe).
%
%   log = simulate_swarm(P, X0, W)
%
%   P  : paramètres (init_params) ; durée P.sim.T, pas P.sim.dt
%   X0 : état initial (init_state_equilibrium)
%   W  : vent 3 x n (make_wind_series)
%
% À chaque pas k (temps t_k) :
%   1. guidage   U_k = swarm_guidance(X_k, t_k)     (tenu constant pendant le pas)
%   2. vent      w_k = W(:, k)                      (tenu constant pendant le pas)
%   3. RK4       X_{k+1} = RK4(swarm_deriv(., U_k, w_k))
%   4. renormalisation du quaternion de la charge (si P.sim.renorm_quat)
%   5. journalisation de l'état AU TEMPS t_k
%
% log : t (n x 1), X (n x nX), U (n x nU), tension (n x N), wind (n x 3)
dt = P.sim.dt;
n = round(P.sim.T/dt) + 1;
N = P.swarm.N;
iq = P.idx.payload(P.idx.P_QUAT);

log.t = (0:n-1).'*dt;
log.X = zeros(n, P.idx.nX);
log.U = zeros(n, P.idx.nU);
log.tension = zeros(n, N);
log.wind = W(:, 1:n).';

X = X0(:);
for k = 1:n
    t = log.t(k);
    w = W(:, k);
    U = swarm_guidance(X, t, P);
    [k1, ten] = swarm_deriv(X, U, w, P);
    log.X(k, :) = X.';
    log.U(k, :) = U.';
    log.tension(k, :) = ten.';
    if k == n
        break
    end
    k2 = swarm_deriv(X + dt/2*k1, U, w, P);
    k3 = swarm_deriv(X + dt/2*k2, U, w, P);
    k4 = swarm_deriv(X + dt*k3, U, w, P);
    X = X + dt/6*(k1 + 2*k2 + 2*k3 + k4);
    if P.sim.renorm_quat
        X(iq) = X(iq)/norm(X(iq));
    end
end
end

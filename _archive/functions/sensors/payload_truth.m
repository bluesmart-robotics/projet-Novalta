function T = payload_truth(log, P, k)
%PAYLOAD_TRUTH  Vérité de la charge aux indices k du journal (position, vitesse, accélération...).
%
%   T = payload_truth(log, P, k)
%   T.t (K x 1), T.pos, T.vel, T.acc (K x 3, monde ENU), T.q (K x 4, [w x y z] corps -> monde),
%   T.omega_b (K x 3, corps), T.omega_w (K x 3, monde)
%   L'accélération est recalculée exactement avec swarm_deriv (même U et même vent qu'au pas k).
ip = P.idx.payload;
k = k(:);
K = numel(k);
T.t = log.t(k);
T.pos = log.X(k, ip(1:3));
T.vel = log.X(k, ip(4:6));
T.q = log.X(k, ip(7:10));
T.omega_b = log.X(k, ip(11:13));
T.acc = zeros(K, 3);
T.omega_w = zeros(K, 3);
for j = 1:K
    dX = swarm_deriv(log.X(k(j), :).', log.U(k(j), :).', log.wind(k(j), :).', P);
    T.acc(j, :) = dX(ip(4:6)).';
    T.omega_w(j, :) = (quat_to_rotmat(T.q(j, :).')*T.omega_b(j, :).').';
end
end

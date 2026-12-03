function U = swarm_guidance(X, t, P) %#codegen
%SWARM_GUIDANCE  Applique orbit_guidance à chaque drone -> U (3N x 1).
N = P.swarm.N;
U = zeros(P.idx.nU, 1);
for i = 1:N
    U(P.idx.U(:, i)) = orbit_guidance(X(P.idx.drone(:, i)), i, t, P);
end
end

function [dX, tension] = swarm_deriv(X, U, wind, P) %#codegen
%SWARM_DERIV  Dérivée de l'état complet : N drones + N câbles + charge.
%
%   [dX, tension] = swarm_deriv(X, U, wind, P)
%
%   X    : état (P.idx.nX x 1), voir derive_params pour la disposition
%   U    : commandes (3N x 1) = [T_i; n_i; φ_i] pour chaque drone
%   wind : vent (monde) [m/s], supposé uniforme dans l'espace
%   tension : tension de chaque câble (N x 1) [N], pour la journalisation
%
% Actions / réactions : le câble i exerce F_i sur le drone i et -F_i sur la charge au point
% d'attache r_i ; le moment sur la charge vaut r_i × (R(q)' (-F_i)) dans le repère corps.
N = P.swarm.N;
dX = zeros(P.idx.nX, 1);
tension = zeros(N, 1);

ip = P.idx.payload;
xp = X(ip);
pp = xp(1:3); vp = xp(4:6); q = xp(7:10); w = xp(11:13);
Rq = quat_to_rotmat(q);

Fp = zeros(3, 1);   % forces sur la charge (monde)
Mp = zeros(3, 1);   % moments sur la charge (corps)
for i = 1:N
    id = P.idx.drone(:, i);
    xd = X(id);
    vd = fixedwing_velocity(xd, wind);
    r = P.payload.r_attach(:, i);
    pa = pp + Rq*r;
    va = vp + Rq*cross(w, r);
    [Fd, Ti] = cable_force(xd(1:3), vd, pa, va, P.cable);
    tension(i) = Ti;
    % poids du câble reporté pour moitié sur chaque extrémité (câble sans inertie)
    Pc = [0; 0; -P.cable.half_weight];
    dX(id) = fixedwing_pointmass_deriv(xd, U(P.idx.U(:, i)), Fd + Pc, wind, P.drone);
    Fp = Fp - Fd + Pc;
    Mp = Mp + cross(r, Rq.'*(-Fd + Pc));
end

% Traînée aérodynamique de la charge (vitesse relative à l'air)
v_rel = vp - wind(:);
Fp = Fp - 0.5*P.payload.rho*P.payload.CdA*norm(v_rel)*v_rel;

dX(ip) = payload_6dof_deriv(xp, Fp, Mp, P.payload);
end

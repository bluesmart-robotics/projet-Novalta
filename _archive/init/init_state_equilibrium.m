function X0 = init_state_equilibrium(P)
%INIT_STATE_EQUILIBRIUM  État initial à l'équilibre approché de l'orbite.
%   Drones répartis sur le cercle (déphasage 2*pi/N), en palier, vitesse SOL tangente au
%   cercle et égale à Vg_ref (la vitesse air et le cap compensent le vent moyen) ;
%   charge immobile au centre, sous les drones, orientée pour que le coin i fasse face
%   au drone i, et tournant avec l'essaim (ω_z = λ Ω). Sans vent, c'est l'équilibre exact.
N = P.swarm.N;
lam = P.swarm.dir;
X0 = zeros(P.idx.nX, 1);
for i = 1:N
    th = P.swarm.theta0 + lam*2*pi*(i - 1)/N;
    pos = [P.swarm.center + P.swarm.R*[cos(th); sin(th)]; P.swarm.h];
    v_sol = P.swarm.Vg_ref*[cos(th + lam*pi/2); sin(th + lam*pi/2)] + P.swarm.center_vel(:);
    v_air = v_sol - P.wind.const(1:2);
    X0(P.idx.drone(:, i)) = [pos; norm(v_air); 0; atan2(v_air(2), v_air(1))];
end
psi0 = P.swarm.theta0 - P.payload.yaw_offset;   % attache i face au drone i
xp = zeros(13, 1);
xp(P.idx.P_POS) = [P.swarm.center; P.eq.payload_z];
xp(P.idx.P_VEL) = [P.swarm.center_vel(:); 0];   % la charge suit le centre en croisière
xp(P.idx.P_QUAT) = quat_from_euler(0, 0, psi0);
xp(P.idx.P_OMEGA) = [0; 0; P.eq.payload_omega];
X0(P.idx.payload) = xp;
end

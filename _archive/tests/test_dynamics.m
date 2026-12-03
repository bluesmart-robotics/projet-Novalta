function tests = test_dynamics
%TEST_DYNAMICS  Tests à solution connue de la dynamique (matlab.unittest, tests fonctionnels).
%   Lancer : >> startup_sim ; results = runtests('tests')
tests = functiontests(localfunctions);
end

function setupOnce(tc)
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if ~exist('init_params', 'file')
    run(fullfile(racine, 'startup_sim.m'));
end
tc.TestData.P = init_params('nominal');
end

% ---------------------------------------------------------------------------------
function testDroneLevelFlightNoCable(tc)
% Drone seul, palier rectiligne, commandes de trim constantes : V, γ et z ne bougent pas.
P = tc.TestData.P; d = P.drone;
V = 18;
qS = 0.5*d.rho*V^2*d.S;
CL = d.m*d.g/qS;
u = [qS*(d.CD0 + d.k*CL^2); 1; 0];        % poussée = traînée, n = 1, φ = 0
x = [0; 0; 150; V; 0; 0.3];
f = @(t, xx) fixedwing_pointmass_deriv(xx, u, zeros(3, 1), zeros(3, 1), d);
dt = 0.01;
for k = 1:2000                              % 20 s
    x = rk4_step(f, (k - 1)*dt, x, dt);
end
tc.verifyEqual(x(4), V, 'AbsTol', 1e-9, 'La vitesse air doit rester constante');
tc.verifyEqual(x(3), 150, 'AbsTol', 1e-9, 'L''altitude doit rester constante');
tc.verifyEqual(x(5), 0, 'AbsTol', 1e-12, 'La pente doit rester nulle');
tc.verifyEqual(x(6), 0.3, 'AbsTol', 1e-12, 'Le cap doit rester constant');
tc.verifyEqual(norm(x(1:2)), V*20, 'RelTol', 1e-9, 'Distance parcourue = V t');
end

function testSlackCableGivesZeroForce(tc)
% Câble plus court que sa longueur au repos : aucune force, même avec une vitesse relative.
cable = tc.TestData.P.cable;
[F, T, s] = cable_force([0; 0; 0.6*cable.L], [3; -2; 5], [0; 0; 0], [0; 0; 0], cable);
tc.verifyEqual(F, zeros(3, 1));
tc.verifyEqual(T, 0);
tc.verifyLessThan(s, 0);
% Câble tendu mais qui se détend très vite : l'amortisseur ne doit pas pousser.
L = cable.L;
[F2, T2] = cable_force([0; 0; L + 0.001], [0; 0; -10], [0; 0; 0], [0; 0; 0], cable);
tc.verifyEqual(T2, 0);
tc.verifyEqual(F2, zeros(3, 1));
end

function testHangingPayloadTensionEqualsWeight(tc)
% Charge immobile pendue à un seul câble vertical attaché au-dessus de son centre de masse :
% tension = m g et accélérations nulles.
P = tc.TestData.P; pl = P.payload; cable = P.cable;
r = [0; 0; pl.dims(3)/2];                   % attache au centre de la face supérieure
delta = pl.m*pl.g/cable.k;                  % allongement statique
anchor = [0; 0; 0];
pp = anchor - [0; 0; cable.L + delta] - r;
q = [1; 0; 0; 0];
x = [pp; zeros(3, 1); q; zeros(3, 1)];
[F_anchor, T] = cable_force(anchor, zeros(3, 1), pp + r, zeros(3, 1), cable);
tc.verifyEqual(T, pl.m*pl.g, 'RelTol', 1e-12);
F = -F_anchor;
M = cross(r, F);
dx = payload_6dof_deriv(x, F, M, pl);
tc.verifyEqual(dx(4:6), zeros(3, 1), 'AbsTol', 1e-9);     % arrondi flottant sur m g / m - g
tc.verifyEqual(dx(11:13), zeros(3, 1), 'AbsTol', 1e-9);
end

function testPendulumEnergyConserved(tc)
% Pendule élastique : charge rigide pendue à un câble depuis un point fixe, sans traînée ni
% amortissement -> énergie (cinétique + rotation + pesanteur + ressort) constante.
P = tc.TestData.P; pl = P.payload; cable = P.cable;
cable.c = 0; pl.CdA = 0;
r = [0.1; 0.05; pl.dims(3)/2];              % attache décentrée : la charge tourne aussi
anchor = [0; 0; 0];
ang = deg2rad(30);
ell = cable.L + pl.m*pl.g/cable.k;
pa0 = anchor + ell*[sin(ang); 0; -cos(ang)];
q0 = quat_from_euler(0.1, -0.05, 0.3);
p0 = pa0 - quat_to_rotmat(q0)*r;
x = [p0; 0; 1; 0; q0; 0.2; -0.1; 0.3];
f = @(t, xx) pendulum_deriv(xx, anchor, r, cable, pl);
E0 = pendulum_energy(x, anchor, r, cable, pl);
dt = 1e-3; Emax = 0;
for k = 1:20000                             % 20 s
    x = rk4_step(f, (k - 1)*dt, x, dt);
    if mod(k, 100) == 0
        Emax = max(Emax, abs(pendulum_energy(x, anchor, r, cable, pl) - E0));
    end
end
% Référence d'échelle : énergie potentielle d'un mètre de dénivelé de la charge
tc.verifyLessThan(Emax/(pl.m*pl.g), 1e-4, ...
    sprintf('Dérive d''énergie trop forte : %.3g J', Emax));
end

function testQuaternionStaysNormalized(tc)
% Vol S6 de 10 s SANS renormalisation : la norme du quaternion reste à 1.
P = init_params('wind');
P.sim.T = 10; P.sim.renorm_quat = 0;
P = derive_params(P);
lg = simulate_swarm(P, init_state_equilibrium(P), make_wind_series(P));
q = lg.X(:, P.idx.payload(P.idx.P_QUAT));
tc.verifyLessThan(max(abs(vecnorm(q, 2, 2) - 1)), 1e-8);
end

function testEquilibriumIsStationary(tc)
% L'état initial S0 est un équilibre : accélérations de la charge nulles, drones en palier.
P = tc.TestData.P;
X0 = init_state_equilibrium(P);
U = swarm_guidance(X0, 0, P);
[dX, T] = swarm_deriv(X0, U, zeros(3, 1), P);
ip = P.idx.payload;
tc.verifyEqual(dX(ip(4:6)), zeros(3, 1), 'AbsTol', 1e-9);
tc.verifyEqual(dX(ip(11:13)), zeros(3, 1), 'AbsTol', 1e-9);
for i = 1:P.swarm.N
    id = P.idx.drone(:, i);
    tc.verifyEqual(dX(id(3:5)), zeros(3, 1), 'AbsTol', 1e-9);   % dz, dV, dγ
end
tc.verifyEqual(T, P.eq.cable_tension*ones(P.swarm.N, 1), 'RelTol', 1e-9);
end

% ---------------------------------------------------------------------------------
% Fonctions d'aide
function dx = pendulum_deriv(x, anchor, r, cable, pl)
Rq = quat_to_rotmat(x(7:10));
pa = x(1:3) + Rq*r;
va = x(4:6) + Rq*cross(x(11:13), r);
F_anchor = cable_force(anchor, zeros(3, 1), pa, va, cable);
F = -F_anchor;
dx = payload_6dof_deriv(x, F, cross(r, Rq.'*F), pl);
end

function E = pendulum_energy(x, anchor, r, cable, pl)
Rq = quat_to_rotmat(x(7:10));
pa = x(1:3) + Rq*r;
s = max(0, norm(anchor - pa) - cable.L);
w = x(11:13);
E = 0.5*pl.m*(x(4:6).'*x(4:6)) + 0.5*w.'*pl.J*w + pl.m*pl.g*x(3) + 0.5*cable.k*s^2;
end

% ----- tests hérités retirés de test_perception le 26/11/2026 (faisabilité, orbite)
function testPresetsAreFeasible(tc)
% Préréglages annoncés faisables (stationnaire ET croisière 50 km/h) : N4/N3 x 250 kg, R10 et R20
for c = {{'N4_250kg'}, {'N3_250kg'}, {'N4_200kg'}, {'N4_300kg'}, {'N4_250kg', 'R20_15kW'}}
    P = init_params(c{1}{:});
    e0 = orbit_equilibrium(P, P.swarm.V, 0);
    e1 = orbit_equilibrium(P, P.swarm.V, 50/3.6);
    tc.verifyEqual([e0.feasible, e1.feasible], [1 1], strjoin(c{1}, '+'));
end
end

function testN3_300kgIsInfeasible(tc)
w = warning('off', 'all'); c = onCleanup(@() warning(w));
P = init_params('N3_300kg');
tc.verifyEqual(P.eq.feasible, 0, 'N3 avec 300 kg doit être signalé infaisable (n > n_max)');
end

function testCruiseStaysOnOrbit(tc)
% Croisière 50 km/h : le rayon reste à quelques cm de R après 10 s
P = tc.TestData.P; P.sim.T = 10; P = derive_params(P);
lg = simulate_swarm(P, init_state_equilibrium(P), make_wind_series(P));
k = numel(lg.t);
c = P.swarm.center + P.swarm.center_vel*lg.t(k);
for i = 1:P.swarm.N
    p = lg.X(k, P.idx.drone(1:2, i)).';
    tc.verifyLessThan(abs(norm(p - c) - P.swarm.R), 0.2);
end
end


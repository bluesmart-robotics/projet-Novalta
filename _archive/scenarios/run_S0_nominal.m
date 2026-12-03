%% S0 - Vol nominal : 4 drones en orbite portant la charge, sans vent
% Initialisation à l'équilibre approché (drones sur l'orbite, charge au centre sous eux),
% simulation en MATLAB pur (boucle RK4), métriques et figures PNG dans evaluation\figures.
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_S0_nominal

% ----------------------------------------------------------------------------
% Réglages du scénario
% ----------------------------------------------------------------------------
NOM = 'S0_nominal';
DUREE = 120;            % durée simulée [s]
DT = 0.002;             % pas RK4 [s]
T_TRANSITOIRE = 20;     % les métriques ignorent les premières secondes [s]

if ~exist('init_params', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end

P = init_params('nominal');
P.sim.T = DUREE;
P.sim.dt = DT;
P = derive_params(P);
print_equilibrium(P);

X0 = init_state_equilibrium(P);
W = make_wind_series(P);
tic;
log_S0 = simulate_swarm(P, X0, W);
fprintf('Simulation %s : %.0f s simulées en %.1f s de calcul\n', NOM, DUREE, toc);

M_S0 = compute_metrics(log_S0, P, T_TRANSITOIRE);
print_metrics(M_S0, NOM);
figs = plot_results(log_S0, P, M_S0, NOM);
fprintf('Figures : %s\n', strjoin(figs, ', '));

%% S0b - Croisière : essaim en translation à 50 km/h (13,9 m/s) vers l'Est, sans vent
% Initialisation à l'équilibre approché (drones sur l'orbite, charge au centre sous eux),
% simulation en MATLAB pur (boucle RK4), métriques et figures PNG dans evaluation\figures.
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_S0b_cruise

% ----------------------------------------------------------------------------
% Réglages du scénario
% ----------------------------------------------------------------------------
NOM = 'S0b_cruise';
DUREE = 120;            % durée simulée [s]
DT = 0.002;             % pas RK4 [s]
T_TRANSITOIRE = 20;     % les métriques ignorent les premières secondes [s]

if ~exist('init_params', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end

P = init_params('cruise');
P.sim.T = DUREE;
P.sim.dt = DT;
P = derive_params(P);
print_equilibrium(P);

X0 = init_state_equilibrium(P);
W = make_wind_series(P);
tic;
log_S0b = simulate_swarm(P, X0, W);
fprintf('Simulation %s : %.0f s simulées en %.1f s de calcul\n', NOM, DUREE, toc);

M_S0b = compute_metrics(log_S0b, P, T_TRANSITOIRE);
print_metrics(M_S0b, NOM);
figs = plot_results(log_S0b, P, M_S0b, NOM);
fprintf('Figures : %s\n', strjoin(figs, ', '));

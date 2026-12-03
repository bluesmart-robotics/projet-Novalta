%% S6 - Vent 8 m/s + rafales : balancement de la charge
% Même initialisation que S0 (équilibre sans vent), puis vent moyen de 8 m/s vers l'Est
% et rafales Dryden simplifiées. Le guidage connaît le vent moyen, pas les rafales.
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_S6_wind

% ----------------------------------------------------------------------------
% Réglages du scénario
% ----------------------------------------------------------------------------
NOM = 'S6_wind';
DUREE = 120;            % durée simulée [s]
DT = 0.002;             % pas RK4 [s]
T_TRANSITOIRE = 20;     % les métriques ignorent les premières secondes [s]
VENT = [8; 0; 0];       % vent moyen (monde, vers où il souffle) [m/s]
RAFALES = 1;            % 1 : rafales Dryden simplifiées
GRAINE = 1;             % graine des rafales

if ~exist('init_params', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end

P = init_params('wind');
P.sim.T = DUREE;
P.sim.dt = DT;
P.wind.const = VENT;
P.wind.gust_on = RAFALES;
P.wind.seed = GRAINE;
P = derive_params(P);

X0 = init_state_equilibrium(P);
W = make_wind_series(P);
fprintf('Vent : moyenne [%.1f %.1f %.1f] m/s, écarts-types des rafales [%.2f %.2f %.2f] m/s\n', ...
    mean(W, 2), std(W, 0, 2));
tic;
log_S6 = simulate_swarm(P, X0, W);
fprintf('Simulation %s : %.0f s simulées en %.1f s de calcul\n', NOM, DUREE, toc);

M_S6 = compute_metrics(log_S6, P, T_TRANSITOIRE);
print_metrics(M_S6, NOM);
figs = plot_results(log_S6, P, M_S6, NOM);
fprintf('Figures : %s\n', strjoin(figs, ', '));

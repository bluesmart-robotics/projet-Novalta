%% Compare le modèle Simulink swarm_payload.slx à la boucle MATLAB pur (simulate_swarm)
% Même scénario, même pas, même vent : on mesure l'écart maximal sur l'état et les tensions.
% La renormalisation du quaternion est coupée côté script pour avoir exactement le même
% schéma numérique que le solveur ode4 de Simulink.
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_simulink_vs_script

% ----------------------------------------------------------------------------
% Réglages
% ----------------------------------------------------------------------------
SCENARIOS = {'nominal', 'wind'};   % S0 et S6
DUREE = 120;                       % [s]
REBATIR_MODELE = true;             % reconstruit le .slx à partir du script

if ~exist('init_params', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end
if REBATIR_MODELE || ~exist('swarm_payload.slx', 'file')
    build_swarm_payload_model();
end
load_system('swarm_payload');

for k_sc = 1:numel(SCENARIOS)
    P = init_params(SCENARIOS{k_sc});
    P.sim.T = DUREE;
    P.sim.renorm_quat = 0;
    P = derive_params(P);
    X0 = init_state_equilibrium(P);
    W = make_wind_series(P);
    n = size(W, 2);
    wind_data.time = (0:n-1).'*P.sim.dt;
    wind_data.signals.values = W.';
    wind_data.signals.dimensions = 3;

    entree = Simulink.SimulationInput('swarm_payload');
    entree = entree.setVariable('P', P);
    entree = entree.setVariable('X0', X0);
    entree = entree.setVariable('wind_data', wind_data);
    tic;
    sortie = sim(entree);
    t_sl = toc;
    Xs = valeurs_journal(sortie.logsout, 'X', n);
    Ts = valeurs_journal(sortie.logsout, 'tension', n);

    tic;
    lg = simulate_swarm(P, X0, W);
    t_sc = toc;

    ec = abs(Xs - lg.X);
    idp = P.idx.drone(1:3, :);
    fprintf('===== %s : Simulink %.1f s de calcul, script %.1f s =====\n', SCENARIOS{k_sc}, t_sl, t_sc);
    fprintf('Écart max position drones   : %.3e m\n', max(ec(:, idp(:)), [], 'all'));
    fprintf('Écart max état drones (V,γ,χ): %.3e\n', max(ec(:, P.idx.drone(4:6, :)), [], 'all'));
    fprintf('Écart max position charge   : %.3e m\n', max(ec(:, P.idx.payload(1:3)), [], 'all'));
    fprintf('Écart max quaternion charge : %.3e\n', max(ec(:, P.idx.payload(7:10)), [], 'all'));
    fprintf('Écart max tensions          : %.3e N\n', max(abs(Ts - lg.tension), [], 'all'));
end

function v = valeurs_journal(logsout, nom, n)
% Extrait un signal journalisé sous la forme n x largeur.
ts = logsout.get(nom).Values;
d = squeeze(ts.Data);
if size(d, 1) ~= n
    d = d.';
end
v = d;
end

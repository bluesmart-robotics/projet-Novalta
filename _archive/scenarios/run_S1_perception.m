%% S1 - Approche basse altitude : capteurs de la charge et premiers traitements de perception
% Les drones descendent à 60 m : la charge passe à ~6,5 m du sol, à portée du LiDAR,
% de l'ultrason et (pour le poteau voisin) des ToF. Vent modéré + rafales pour faire bouger
% la charge. Chaîne : vol -> mesures capteurs -> estimation de pose -> carte d'élévation.
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_S1_perception

% ----------------------------------------------------------------------------
% Réglages du scénario
% ----------------------------------------------------------------------------
NOM = 'S1_perception';
DUREE = 60;                 % [s]
ALTITUDE_DRONES = 8;        % [m] au-dessus de la zone de dépose
VENT = [5; 0; 0];           % [m/s]
RAFALES = 1;
ERREUR_INIT_POS = [2; -1; 1];      % erreur initiale de position de l'estimateur [m]
ERREUR_INIT_LACET = deg2rad(10);   % erreur initiale de cap de l'estimateur [rad]
RESOLUTION_CARTE = 0.5;     % [m]
DEMI_COTE_CARTE = 40;       % la carte couvre [-40, 40] m en x et en y
N_MIN_POINTS = 3;           % points par cellule pour la considérer observée
SEUIL_OBSTACLE = 0.5;       % [m] au-dessus du terrain nu

if ~exist('init_params', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end

% ------------------------------------------------------------------ 1. Vol
P = init_params('nominal');
P.sim.T = DUREE;
P.swarm.h = ALTITUDE_DRONES;
P.wind.const = VENT;
P.wind.gust_on = RAFALES;
P = derive_params(P);
S = init_sensor_params();
world = init_world();
fprintf('Charge à l''équilibre : centre de masse à %.2f m du sol, dessous à %.2f m\n', ...
    P.eq.payload_z, P.eq.payload_z - P.payload.dims(3)/2);
X0 = init_state_equilibrium(P);
tic; lg = simulate_swarm(P, X0, make_wind_series(P)); fprintf('Vol : %.1f s\n', toc);

% ------------------------------------------------------------------ 2. Capteurs
tic; D = generate_sensor_data(lg, P, S, world); fprintf('Capteurs : %.1f s\n', toc);
nb_pts = cellfun(@(c) size(c, 1), D.lidar.pts_s);
fprintf('LiDAR : %d trames, %.0f points par trame en moyenne (sur %d tirés)\n', ...
    numel(nb_pts), mean(nb_pts), S.lidar.points_per_frame_sim);

% ------------------------------------------------------------------ 3. Estimation de pose
T0 = D.imu.truth;
init.pos = T0.pos(1, :) + ERREUR_INIT_POS.';
init.vel = T0.vel(1, :);
init.q = quat_multiply(quat_from_euler(0, 0, ERREUR_INIT_LACET), T0.q(1, :).').';
tic; E = estimate_payload_state(D, S, init); fprintf('Estimation : %.1f s\n', toc);
e_pos = E.pos - T0.pos;
e_vel = E.vel - T0.vel;
e_att = zeros(numel(E.t), 1);
for j = 1:numel(E.t)
    dq = quat_multiply([E.q(j, 1); -E.q(j, 2:4).'], T0.q(j, :).');
    e_att(j) = 2*acos(min(1, abs(dq(1))));
end
conv = E.t >= 10;               % après convergence
fprintf('===== Estimation de pose (t >= 10 s) =====\n');
fprintf('Position : RMS horizontale %.2f m, verticale %.2f m\n', ...
    sqrt(mean(sum(e_pos(conv, 1:2).^2, 2))), sqrt(mean(e_pos(conv, 3).^2)));
fprintf('Vitesse  : RMS %.3f m/s\n', sqrt(mean(sum(e_vel(conv, :).^2, 2))));
fprintf('Attitude : RMS %.2f deg, max %.2f deg\n', rad2deg(sqrt(mean(e_att(conv).^2))), ...
    rad2deg(max(e_att(conv))));

% ------------------------------------------------------------------ 4. Télémètres
Ts = D.sonar.truth;
h_vrai = zeros(numel(Ts.t), 1);
for j = 1:numel(Ts.t)
    h_vrai(j) = sensor_range(Ts.pos(j, :).', Ts.q(j, :).', S.sonar.r, S.sonar.dir, ...
        setfield(S.sonar, 'range_max', 100), world, 0); %#ok<SFLD>
end
ok = ~isnan(D.sonar.range);
fprintf('===== Télémètres =====\n');
fprintf('Ultrason : mesure valide %.0f %% du temps, erreur RMS %.3f m (hauteur vraie %.2f à %.2f m)\n', ...
    100*mean(ok), sqrt(mean((D.sonar.range(ok) - h_vrai(ok)).^2)), min(h_vrai), max(h_vrai));
noms_tof = {'avant', 'arrière', 'gauche', 'droite'};
for c = 1:4
    v = ~isnan(D.tof.range(:, c));
    if any(v)
        fprintf('ToF %-7s : écho %.1f %% du temps, distance min %.2f m\n', noms_tof{c}, ...
            100*mean(v), min(D.tof.range(v, c)));
    else
        fprintf('ToF %-7s : aucun écho\n', noms_tof{c});
    end
end

% ------------------------------------------------------------------ 5. Carte d'élévation
grille = struct('x_lim', DEMI_COTE_CARTE*[-1 1], 'y_lim', DEMI_COTE_CARTE*[-1 1], 'res', RESOLUTION_CARTE);
kl = round((D.lidar.t - E.t(1))/(E.t(2) - E.t(1))) + 1;      % échantillon IMU de chaque trame
Tl = D.lidar.truth;
M_vrai = build_elevation_map(D.lidar, Tl.pos, Tl.q, S.lidar, grille);
M_est = build_elevation_map(D.lidar, E.pos(kl, :), E.q(kl, :), S.lidar, grille);
R_vrai = evaluate_elevation_map(M_vrai, world, N_MIN_POINTS, SEUIL_OBSTACLE);
R_est = evaluate_elevation_map(M_est, world, N_MIN_POINTS, SEUIL_OBSTACLE);
fprintf('===== Carte d''élévation (%.1f m, zone %g x %g m) =====\n', RESOLUTION_CARTE, ...
    2*DEMI_COTE_CARTE, 2*DEMI_COTE_CARTE);
fprintf('Pose vraie   : couverture %.0f %%, RMSE %.3f m (95 %% < %.2f m), obstacles rappel %.0f %% précision %.0f %%\n', ...
    100*R_vrai.coverage, R_vrai.rmse, R_vrai.err_p95, 100*R_vrai.recall, 100*R_vrai.precision);
fprintf('Pose estimée : couverture %.0f %%, RMSE %.3f m (95 %% < %.2f m), obstacles rappel %.0f %% précision %.0f %%\n', ...
    100*R_est.coverage, R_est.rmse, R_est.err_p95, 100*R_est.recall, 100*R_est.precision);

% ------------------------------------------------------------------ 6. Figures
figs = plot_perception(NOM, D, E, e_pos, e_att, M_vrai, M_est, R_vrai, world, h_vrai);
fprintf('Figures : %s\n', strjoin(figs, ', '));

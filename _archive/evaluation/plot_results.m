function fichiers = plot_results(log, P, M, nom)
%PLOT_RESULTS  Figures d'un vol, enregistrées en PNG dans evaluation\figures.
%   fichiers = plot_results(log, P, M, nom)  ->  liste des PNG créés
%   1. vue 3D des trajectoires   2. tensions   3. balancement de la charge   4. tenue d'orbite
dossier = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~exist(dossier, 'dir'), mkdir(dossier); end
N = P.swarm.N;
t = log.t;
ip = P.idx.payload;
pp = log.X(:, ip(1:3));
coul = lines(N);
fichiers = {};
dec = max(1, round(0.1/P.sim.dt));      % un point toutes les 0,1 s pour les tracés 3D

% --- 1. Vue 3D -------------------------------------------------------------------
f = figure('Visible', 'off', 'Position', [100 100 900 700]);
hold on; grid on; axis equal; view(35, 25);
for i = 1:N
    id = P.idx.drone(:, i);
    plot3(log.X(1:dec:end, id(1)), log.X(1:dec:end, id(2)), log.X(1:dec:end, id(3)), ...
        '-', 'Color', coul(i, :), 'DisplayName', sprintf('drone %d', i));
end
plot3(pp(1:dec:end, 1), pp(1:dec:end, 2), pp(1:dec:end, 3), 'k-', 'LineWidth', 1.5, ...
    'DisplayName', 'charge');
% câbles à l'instant final
Xf = log.X(end, :).';
Rq = quat_to_rotmat(Xf(ip(7:10)));
for i = 1:N
    pd = Xf(P.idx.drone(1:3, i));
    pa = Xf(ip(1:3)) + Rq*P.payload.r_attach(:, i);
    plot3([pd(1) pa(1)], [pd(2) pa(2)], [pd(3) pa(3)], ':', 'Color', [0.4 0.4 0.4], ...
        'HandleVisibility', 'off');
end
xlabel('x Est [m]'); ylabel('y Nord [m]'); zlabel('z [m]');
title(sprintf('%s : trajectoires (câbles à t = %.0f s)', nom, t(end)), 'Interpreter', 'none');
legend('Location', 'northeastoutside');
fichiers{end+1} = enregistrer(f, dossier, [nom '_trajectoires_3d.png']);

% --- 2. Tensions -------------------------------------------------------------------
f = figure('Visible', 'off', 'Position', [100 100 900 450]);
hold on; grid on;
for i = 1:N
    plot(t, log.tension(:, i), 'Color', coul(i, :), 'DisplayName', sprintf('câble %d', i));
end
yline(P.eq.cable_tension, 'k--', 'DisplayName', 'équilibre');
xlabel('temps [s]'); ylabel('tension [N]');
title(sprintf('%s : tensions des câbles', nom), 'Interpreter', 'none');
legend('Location', 'best');
fichiers{end+1} = enregistrer(f, dossier, [nom '_tensions.png']);

% --- 3. Balancement de la charge --------------------------------------------------
c_t = P.swarm.center(:).' + t*P.swarm.center_vel(:).';
f = figure('Visible', 'off', 'Position', [100 100 900 650]);
subplot(3, 1, 1);
plot(t, M.swing_deg, 'k'); grid on; ylabel('balancement [deg]');
title(sprintf('%s : balancement de la charge', nom), 'Interpreter', 'none');
subplot(3, 1, 2);
plot(t, pp(:, 1) - c_t(:, 1), t, pp(:, 2) - c_t(:, 2)); grid on;
ylabel('écart au centre [m]'); legend('x', 'y', 'Location', 'best');
subplot(3, 1, 3);
plot(t, M.tilt_deg, 'b'); grid on; ylabel('inclinaison [deg]'); xlabel('temps [s]');
fichiers{end+1} = enregistrer(f, dossier, [nom '_balancement.png']);

% --- 4. Tenue d'orbite des drones -----------------------------------------------
f = figure('Visible', 'off', 'Position', [100 100 900 500]);
c = P.swarm.center(:).' + t*P.swarm.center_vel(:).';
subplot(2, 1, 1); hold on; grid on;
for i = 1:N
    pos = log.X(:, P.idx.drone(1:3, i));
    plot(t, hypot(pos(:, 1) - c(:, 1), pos(:, 2) - c(:, 2)) - P.swarm.R, 'Color', coul(i, :));
end
ylabel('erreur de rayon [m]');
title(sprintf('%s : tenue d''orbite', nom), 'Interpreter', 'none');
subplot(2, 1, 2); hold on; grid on;
for i = 1:N
    plot(t, log.X(:, P.idx.drone(3, i)) - P.swarm.h, 'Color', coul(i, :));
end
ylabel('erreur d''altitude [m]'); xlabel('temps [s]');
fichiers{end+1} = enregistrer(f, dossier, [nom '_orbite.png']);
end

function chemin = enregistrer(f, dossier, nom_fichier)
chemin = fullfile(dossier, nom_fichier);
exportgraphics(f, chemin, 'Resolution', 150);
close(f);
end

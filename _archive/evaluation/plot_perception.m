function fichiers = plot_perception(nom, D, E, e_pos, e_att, M_vrai, M_est, R_vrai, world, h_vrai)
%PLOT_PERCEPTION  Figures du scénario de perception (PNG dans evaluation\figures).
%   1. erreurs d'estimation de pose  2. cartes d'élévation (vérité, pose vraie, pose estimée)
%   3. une trame LiDAR en 3D         4. télémètres (ultrason, ToF)
dossier = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~exist(dossier, 'dir'), mkdir(dossier); end
fichiers = {};

% --- 1. Estimation de pose ----------------------------------------------------------
f = figure('Visible', 'off', 'Position', [100 100 900 600]);
subplot(2, 1, 1);
plot(E.t, e_pos); grid on; ylabel('erreur de position [m]'); legend('x', 'y', 'z');
title(sprintf('%s : estimation de pose (IMU + magnétomètre + GNSS, EKF)', nom), 'Interpreter', 'none');
subplot(2, 1, 2);
plot(E.t, rad2deg(e_att), 'k'); grid on; ylabel('erreur d''attitude [deg]'); xlabel('temps [s]');
fichiers{end+1} = enregistrer(f, dossier, [nom '_estimation_pose.png']);

% --- 2. Cartes d'élévation ------------------------------------------------------------
f = figure('Visible', 'off', 'Position', [100 100 1400 450]);
lim = [min(R_vrai.z_true(:)) - 0.5, max(R_vrai.z_true(:)) + 0.5];
titres = {'vérité (terrain + obstacles)', 'LiDAR, pose vraie', 'LiDAR, pose estimée'};
cartes = {R_vrai.z_true, M_vrai.z, M_est.z};
for c = 1:3
    subplot(1, 3, c);
    h = imagesc(M_vrai.x, M_vrai.y, cartes{c}); set(h, 'AlphaData', ~isnan(cartes{c}));
    axis xy equal tight; caxis(lim); colorbar; xlabel('x Est [m]'); ylabel('y Nord [m]');
    title(titres{c});
end
sgtitle(sprintf('%s : carte d''élévation [m]', nom), 'Interpreter', 'none');
fichiers{end+1} = enregistrer(f, dossier, [nom '_carte_elevation.png']);

% --- 3. Une trame LiDAR ----------------------------------------------------------------
f = figure('Visible', 'off', 'Position', [100 100 900 700]);
j = round(numel(D.lidar.pts_w)/2);
pw = D.lidar.pts_w{j};
scatter3(pw(:, 1), pw(:, 2), pw(:, 3), 4, pw(:, 3), 'filled'); hold on; grid on; axis equal;
p = D.lidar.truth.pos(j, :);
plot3(p(1), p(2), p(3), 'rp', 'MarkerSize', 14, 'MarkerFaceColor', 'r');
for b = 1:size(world.boxes, 1)
    dessiner_boite(world.boxes(b, :));
end
xlabel('x Est [m]'); ylabel('y Nord [m]'); zlabel('z [m]'); view(-35, 30); colorbar;
title(sprintf('%s : trame LiDAR à t = %.1f s (%d points simulés), étoile = charge', nom, ...
    D.lidar.t(j), size(pw, 1)), 'Interpreter', 'none');
fichiers{end+1} = enregistrer(f, dossier, [nom '_trame_lidar.png']);

% --- 4. Télémètres --------------------------------------------------------------------
f = figure('Visible', 'off', 'Position', [100 100 900 600]);
subplot(2, 1, 1);
plot(D.sonar.t, h_vrai, 'k-', D.sonar.t, D.sonar.range, 'r.'); grid on;
ylabel('distance [m]'); legend('vraie', 'ultrason', 'Location', 'best');
title(sprintf('%s : ultrason vers le sol', nom), 'Interpreter', 'none');
subplot(2, 1, 2);
plot(D.tof.t, D.tof.range, '.'); grid on; ylim([0 4.5]);
ylabel('distance [m]'); xlabel('temps [s]'); legend('avant', 'arrière', 'gauche', 'droite');
title('ToF latéraux (vide = pas d''écho)');
fichiers{end+1} = enregistrer(f, dossier, [nom '_telemetres.png']);
end

function dessiner_boite(b)
x = b([1 2 2 1 1]); y = b([3 3 4 4 3]);
plot3(x, y, b(5)*ones(1, 5), 'k-', x, y, b(6)*ones(1, 5), 'k-');
for c = 1:4
    plot3([x(c) x(c)], [y(c) y(c)], [b(5) b(6)], 'k-');
end
end

function chemin = enregistrer(f, dossier, nom_fichier)
chemin = fullfile(dossier, nom_fichier);
exportgraphics(f, chemin, 'Resolution', 150);
close(f);
end

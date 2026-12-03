function fichier = plot_world(world, nom, t, traj)
%PLOT_WORLD  Vue de dessus + profil le long du couloir (y = 0) d'un environnement.
%
%   fichier = plot_world(world, nom)            figure evaluation\figures\<nom>_monde.png
%   fichier = plot_world(world, nom, t, traj)   traj : 3 x K positions (trajectoire du centre)
if nargin < 3, t = 0; end
if nargin < 4, traj = []; end
coul = lines(6);
f = figure('Visible', 'off', 'Position', [100 100 1400 800]);
x = -350:10:850; y = -300:10:300;
[XX, YY] = meshgrid(x, y);
ZZ = terrain_height(XX, YY, world);

subplot(2, 1, 1); hold on;
if max(ZZ(:)) > min(ZZ(:)), contourf(XX, YY, ZZ, 12, 'LineStyle', 'none');
else, imagesc(x, y, ZZ); clim([ZZ(1) - 1, ZZ(1) + 1]); end
colormap(gca, summer); cb = colorbar; cb.Label.String = 'terrain [m]';
h = gobjects(1, 6);
for o = world.objects
    [p, ~] = obstacle_state(o, t);
    c = coul(o.class, :);
    switch o.shape
        case 'seg'
            q = p + (o.p2 - o.p);
            h(o.class) = plot([p(1) q(1)], [p(2) q(2)], '-', 'Color', c, 'LineWidth', 1.5);
        case 'box'
            h(o.class) = rectangle('Position', [p(1) - o.p2(1), p(2) - o.p2(2), 2*o.p2(1), 2*o.p2(2)], ...
                'EdgeColor', c, 'LineWidth', 1.5);
            h(o.class) = plot(p(1), p(2), 's', 'Color', c);
        otherwise
            h(o.class) = plot(p(1), p(2), 'o', 'Color', c, 'MarkerSize', 3 + 2*o.r, 'MarkerFaceColor', c);
    end
end
for k = 1:size(world.smoke_zones, 1)
    z = world.smoke_zones(k, :);
    th = linspace(0, 2*pi, 60);
    fill(z(1) + z(3)*cos(th), z(2) + z(3)*sin(th), [0.4 0.4 0.4], 'FaceAlpha', 0.3*z(4), 'EdgeColor', 'none');
end
if ~isempty(traj), plot(traj(1, :), traj(2, :), 'k-', 'LineWidth', 2); end
classes = {'arbre / terrain', 'pylône / mât', 'ligne', 'drone', 'oiseau', 'véhicule'};
ok = isgraphics(h);
if any(ok), legend(h(ok), classes(ok), 'Location', 'eastoutside'); end
axis equal tight; xlabel('x Est [m]'); ylabel('y Nord [m]');
title(sprintf('%s : vue de dessus (t = %.0f s), fumée globale %.1f, nuit %d', world.env, t, world.smoke, world.night));

subplot(2, 1, 2); hold on;
xs = -350:2:850;
plot(xs, terrain_height(xs, 0*xs, world), 'k-', 'LineWidth', 1.5);
for o = world.objects
    [p, ~] = obstacle_state(o, t);
    c = coul(o.class, :);
    if strcmp(o.shape, 'seg'), q = p + (o.p2 - o.p); ymin = min(p(2), q(2)); ymax = max(p(2), q(2));
        if ymin <= 0 && ymax >= 0 && q(2) ~= p(2)
            s = (0 - p(2))/(q(2) - p(2)); m = p + s*(q - p);
            plot(m(1), m(3), 'x', 'Color', c, 'MarkerSize', 8, 'LineWidth', 2); end
    elseif abs(p(2)) < 30
        switch o.shape
            case 'cyl', plot([p(1) p(1)], [p(3) p(3) + o.h], '-', 'Color', c, 'LineWidth', 2);
            case 'box', plot(p(1), p(3), 's', 'Color', c);
            otherwise, plot(p(1), p(3), 'o', 'Color', c, 'MarkerFaceColor', c);
        end
    end
end
if ~isempty(traj), plot(traj(1, :), traj(3, :), 'b-', 'LineWidth', 2); end
xlabel('x Est [m]'); ylabel('z [m]'); grid on; title('profil du couloir |y| < 30 m (x : conducteurs qui le traversent)');
dossier = fullfile(fileparts(mfilename('fullpath')), 'figures');
fichier = fullfile(dossier, [nom '_monde.png']);
exportgraphics(f, fichier, 'Resolution', 120); close(f);
end

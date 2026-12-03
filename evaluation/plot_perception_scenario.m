function figs = plot_perception_scenario(R)
%PLOT_PERCEPTION_SCENARIO  Figures d'un scénario de perception (vue de dessus, TTC, pistes).
%   figs = plot_perception_scenario(R)     R : sortie de run_perception_scenario
PF = R.PF; W = R.world; D = R.D; TR = R.TR; M = R.M;
nom = sprintf('%s_arch%s', R.cfg.name, R.S.arch.name);
dossier = fullfile(fileparts(mfilename('fullpath')), 'figures');
env = collision_envelope(PF);
coul = lines(6);
t = TR.t; c = PF.p0 + PF.vel*t.';               % trajet du centre du plateau

% ---------------------------------------------------------------- vue de dessus
f = figure('Visible', 'off', 'Position', [100 100 1400 650]); hold on;
x0 = min(c(1, :)) - 50; x1 = max(c(1, :)) + 250;
k = 1:max(1, round(numel(D.t)/20000)):numel(D.t);
plot(D.pos(k, 1), D.pos(k, 2), '.', 'Color', [0.75 0.75 0.75], 'MarkerSize', 2);
for o = W.objects
    [p, ~] = obstacle_state(o, t(end));
    if p(1) < x0 - 50 || p(1) > x1 + 50, continue, end
    cc = coul(o.class, :);
    switch o.shape
        case 'seg', q = p + (o.p2 - o.p); plot([p(1) q(1)], [p(2) q(2)], '-', 'Color', cc, 'LineWidth', 1.5);
        otherwise
            if o.dynamic
                pp = zeros(3, numel(t)); for j = 1:numel(t), pp(:, j) = obstacle_state(o, t(j)); end
                plot(pp(1, :), pp(2, :), '--', 'Color', cc, 'LineWidth', 1);
            end
            plot(p(1), p(2), 'o', 'Color', cc, 'MarkerFaceColor', cc, 'MarkerSize', 3 + min(o.r, 4));
    end
end
plot(c(1, :), c(2, :), 'k-', 'LineWidth', 2);
th = linspace(0, 2*pi, 60);
plot(c(1, end) + env.R*cos(th), c(2, end) + env.R*sin(th), 'k:');
% pistes confirmées colorées par niveau d'alerte
cn = [0.2 0.6 0.2; 0.9 0.7 0; 1 0.4 0; 0.85 0 0];
for kk = 1:2:numel(t)
    for s = TR.tracks{kk}
        [~, ~, niv] = assess_collision_risk(s.pos(:), s.vel(:), t(kk), PF, env);
        plot(s.pos(1), s.pos(2), '.', 'Color', cn(niv + 1, :), 'MarkerSize', 6);
    end
end
axis equal; xlim([x0 x1]); ylim([-200 200]); grid on;
xlabel('x Est [m]'); ylabel('y Nord [m]');
title(sprintf(['%s (%s, architecture %s) : détections (gris), pistes confirmées (vert : sûr, jaune : ' ...
    'info, orange : alerte, rouge : danger), trajet du plateau (noir)'], R.cfg.name, W.env, R.S.arch.name), ...
    'Interpreter', 'none');
figs{1} = fullfile(dossier, [nom '_vue_dessus.png']);
exportgraphics(f, figs{1}, 'Resolution', 120); close(f);

% ---------------------------------------------------------------- TTC des menaces
f = figure('Visible', 'off', 'Position', [100 100 1400 700]);
subplot(2, 1, 1); hold on;
leg = {}; h = [];
for m = M.menaces
    ttc_est = nan(numel(t), 1);
    for kk = 1:numel(t)
        for s = TR.tracks{kk}
            if s.truth == m.id
                tt = assess_collision_risk(s.pos(:), s.vel(:), t(kk), PF, env);
                ttc_est(kk) = min([ttc_est(kk), tt], [], 'omitnan');
            end
        end
    end
    ttc_vrai = max(m.t_entree - t, 0);
    hh = plot(t, ttc_est, '-', 'LineWidth', 1.5); h(end+1) = hh; leg{end+1} = [m.name ' (estimé)']; %#ok<AGROW>
    plot(t, ttc_vrai, ':', 'Color', hh.Color);
end
yline(env.t_danger, 'r--'); yline(env.t_alerte, '--', 'Color', [1 0.4 0]); yline(env.t_info, '--', 'Color', [0.9 0.7 0]);
ylim([0 env.horizon + 1]); grid on; xlabel('t [s]'); ylabel('TTC [s]');
if ~isempty(h), legend(h, leg, 'Location', 'eastoutside', 'Interpreter', 'none'); end
title('Temps avant entrée dans l''enveloppe : estimé par les pistes (trait plein) et vrai (pointillés)');
subplot(2, 1, 2); hold on;
plot(t, cellfun(@numel, TR.tracks), 'k-'); plot(t, TR.n_clusters, '-', 'Color', [0.5 0.5 0.5]);
grid on; xlabel('t [s]'); legend('pistes confirmées', 'groupes de détections / pas', 'Location', 'eastoutside');
title(sprintf('Fausses alertes : %d pistes (%.1f / min)', M.fausses_alertes_pistes, M.fausses_alertes_par_min));
figs{2} = fullfile(dossier, [nom '_ttc.png']);
exportgraphics(f, figs{2}, 'Resolution', 120); close(f);
fprintf('Figures : %s\n', strjoin(figs, ', '));
end

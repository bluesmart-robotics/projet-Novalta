function campaign_summary()
%CAMPAIGN_SUMMARY  Tableau récapitulatif et figure de la campagne (run_perception_campaign).
%   Sorties : écran, evaluation\figures\campagne_perception.png
ARCHS = 'ABCD';
dossier = fullfile(fileparts(mfilename('fullpath')));
load(fullfile(dossier, 'campagne_perception.mat'), 'res');% ----------------------------------------------------------------------------- récapitulatif
fprintf('\n================ RÉCAPITULATIF DE LA CAMPAGNE ================\n');
fprintf(['%-5s %-7s %-4s | %4s | %9s %9s %10s %8s | %5s %5s %5s %5s %5s | %7s | %6s %6s %6s\n'], ...
    'scén.', 'cond.', 'arch', 'nb', 'dét. méd', 'dét. min', 'alerte min', 'fréq', '>=30', '>=100', '20Hz', '2,2s', '7s', ...
    'FA fant', 'RMS', 'pr 1s', 'pr 3s');
tab = zeros(numel(res), 12);
for k = 1:numel(res)
    m = res(k).M.menaces; M = res(k).M;
    if isempty(m)
        v = nan(1, 9);
    else
        ta = [m.temps_alerte]; ta(~isfinite(ta)) = -Inf;
        v = [numel(m), median([m.d_det], 'omitnan'), min([m.d_det]), min(ta), mean([m.freq]), ...
            mean([m.ok_dist30]), mean([m.ok_dist100]), mean([m.ok_freq]), mean([m.ok_alerte])];
        v(10) = mean([m.ok_alerte7]);
    end
    tab(k, 1:10) = v(1:10);
    fprintf('%-5s %-7s %-4s | %4d | %7.0f m %7.0f m %8.1f s %5.0f Hz | %4.0f%% %4.0f%% %4.0f%% %4.0f%% %4.0f%% | %7d | %6.2f %6.2f %6.2f\n', ...
        res(k).scenario, res(k).condition, res(k).arch, v(1), v(2), v(3), v(4), v(5), 100*v(6), 100*v(7), ...
        100*v(8), 100*v(9), 100*v(10), M.fa_fantomes, M.rms_pos, M.pred1, M.pred3);
end
B = sensor_budget('all', 0, false);
fprintf('\nBilan du plateau (sans LiDAR 360°) : ');
for b = B, fprintf('%s %.2f kg / %.0f W ; ', b.arch, b.platform_mass, b.platform_power); end
fprintf('\n');
save(fullfile(dossier, 'campagne_perception.mat'), 'res', 'tab', 'B');

% ----------------------------------------------------------------------------- figure
f = figure('Visible', 'off', 'Position', [100 100 1400 600]);
groupes = {'S2 clair', 'S2 fumée', 'S2 nuit', 'S3 intrus', 'S3b oiseaux'};
sel = {{'S2', 'clair'}, {'S2', 'fumee'}, {'S2', 'nuit'}, {'S3', 'clair'}, {'S3b', 'clair'}};
Y = nan(numel(sel), 4); Z = Y;
for g = 1:numel(sel)
    for ia = 1:4
        k = find(strcmp({res.scenario}, sel{g}{1}) & strcmp({res.condition}, sel{g}{2}) & [res.arch] == ARCHS(ia));
        if ~isempty(k), Y(g, ia) = max(tab(k, 4), -1); Z(g, ia) = tab(k, 3); end
    end
end
subplot(1, 2, 1); bar(Y); hold on; yline(30/(50/3.6), 'r--'); yline(100/(50/3.6), 'g--');
set(gca, 'XTickLabel', groupes); ylabel('temps d''alerte minimal [s]'); grid on;
legend([cellstr(ARCHS.'); {'exigence 2,2 s'; 'cible 7 s'}], 'Location', 'northeast');
title('Temps d''alerte avant entrée dans l''enveloppe (pire menace)');
subplot(1, 2, 2); bar(Z); hold on; yline(30, 'r--'); yline(100, 'g--');
set(gca, 'XTickLabel', groupes); ylabel('distance de 1re détection minimale [m]'); grid on;
legend([cellstr(ARCHS.'); {'30 m'; '100 m'}], 'Location', 'northeast');
title('Distance de première détection (pire menace)');
fig = fullfile(dossier, 'figures', 'campagne_perception.png');
exportgraphics(f, fig, 'Resolution', 130); close(f);
fprintf('Figure : %s\n', fig);
end

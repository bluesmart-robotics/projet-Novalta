function T = mc_summary(campagne, tracer)
%MC_SUMMARY  Synthèse d'une campagne Monte-Carlo (run_mc_campaign) : moyenne et écart-type par
%   cas et par variante, tableau CSV (evaluation\mc\<campagne>_synthese.csv) et figure
%   (evaluation\figures\mc_<campagne>.png).
%
%   T = mc_summary('capteurs')     variantes de l'architecture C
%   T = mc_summary('radars')       C avec chaque radar réel (radar_variants)
%   T = mc_summary('mixtes')       architectures radar / mixtes R1 à R4
%   T = mc_summary('radars_detection')   radars réels au niveau détection, sans pisteur
%                                  (run_radar_detection_study, sans Sensor Fusion Toolbox)
%   T = mc_summary('cameras_detection')  architectures légères avec caméras réelles (V1 à V7),
%                                  niveau détection, sans pisteur (run_camera_detection_study)
%   T = mc_summary('algos')        algorithmes de suivi et de fusion
if nargin < 2, tracer = true; end
racine = fileparts(fileparts(mfilename('fullpath')));
dossier = fullfile(racine, 'evaluation', 'mc', campagne);
d = dir(fullfile(dossier, '*.mat'));
if isempty(d), error('mc_summary:vide', 'Aucun résultat dans %s', dossier); end
R = [];
for k = 1:numel(d)
    L = load(fullfile(dossier, d(k).name)); R = [R, rmfield(L.r, 'menaces')]; %#ok<AGROW>
end
cas = strcat({R.scenario}, '_', {R.cond});
switch campagne
    case 'capteurs'
        ordre_cas = {'S2_clair', 'S2_fumee', 'S3_clair', 'S3b_clair'};
        ordre_var = {'C', 'C_LARGE', 'C4_EXT', 'C4_2R', 'C_L360'};
        champs = {'frac_det', 'd_det_med', 'd_det_min', 'ta_med', 'ta_min', 'ok22', 'ok7', 'freq_med', ...
            'fantomes', 'fausses_pistes', 'rms_pos', 'pred3', 'kg_plateau', 'W_plateau'};
    case {'radars', 'mixtes'}
        ordre_cas = {'S2_clair', 'S2_fumee', 'S3_clair', 'S3b_clair'};
        ordre_var = radar_variants(campagne);
        champs = {'frac_det', 'd_det_med', 'd_det_min', 'ta_med', 'ta_min', 'ok22', 'ok7', 'freq_med', ...
            'fantomes', 'fausses_pistes', 'rms_pos', 'pred3', 'kg_plateau', 'W_plateau'};
    case 'radars_detection'
        ordre_cas = {'S2_clair', 'S2_fumee', 'S3_clair', 'S3b_clair'};
        ordre_var = radar_variants();
        champs = {'frac_det', 'd_det_med', 'd_det_min', 't_av_med', 't_av_min', 'ok22', 'ok7', ...
            'freq_med', 'fa_s', 'kg_plateau', 'W_plateau'};
    case 'cameras_detection'
        ordre_cas = {'S2_clair', 'S2_fumee', 'S3_clair', 'S3b_clair'};
        ordre_var = camera_variants();
        champs = {'frac_det', 'd_det_med', 'd_det_min', 't_av_med', 't_av_min', 'ok22', 'ok7', ...
            'freq_med', 'fa_s', 'vmax_emp_kmh', 'kg_plateau', 'W_plateau'};
    case 'algos'
        ordre_cas = {'S3_clair', 'S3b_clair', 'S2_clair'};
        ordre_var = {'GNN_CV', 'GNN_IMM', 'JPDA_IMM', 'CEN_GNN_IMM_fen', 'DEC_GNN_IMM_fen'};
        champs = {'rms_pos', 'rms_vel', 'pred1', 'pred3', 'gospa', 'fausses_pistes', 'fantomes', ...
            'ruptures', 'ta_min', 'ta_med', 'cpu_ms'};
    otherwise
        error('mc_summary:campagne', 'Campagne inconnue : %s', campagne);
end
% --- moyenne / écart-type
T = [];
for c = 1:numel(ordre_cas)
    for v = 1:numel(ordre_var)
        sel = strcmp(cas, ordre_cas{c}) & strcmp({R.variante}, ordre_var{v});
        if ~any(sel), continue, end
        t = struct('cas', ordre_cas{c}, 'variante', ordre_var{v}, 'n', nnz(sel));
        for f = champs
            x = [R(sel).(f{1})]; x = x(isfinite(x));
            if isempty(x), m = NaN; s = NaN; else, m = mean(x); s = std(x); end
            t.(f{1}) = m; t.([f{1} '_std']) = s;
        end
        T = [T, t]; %#ok<AGROW>
    end
end
% --- affichage et CSV
fprintf('\n===== Campagne Monte-Carlo « %s » : moyenne (écart-type) sur n tirages =====\n', campagne);
fid = fopen(fullfile(racine, 'evaluation', 'mc', [campagne '_synthese.csv']), 'w');
fprintf(fid, 'cas;variante;n;%s\n', strjoin(strcat(champs, ';', champs, '_std'), ';'));
fprintf('%-10s %-16s %2s', 'cas', 'variante', 'n');
for f = champs, fprintf(' %13s', f{1}); end
fprintf('\n');
for t = T
    fprintf('%-10s %-16s %2d', t.cas, t.variante, t.n);
    fprintf(fid, '%s;%s;%d', t.cas, t.variante, t.n);
    for f = champs
        fprintf(' %6.2f (%4.1f)', t.(f{1}), t.([f{1} '_std']));
        fprintf(fid, ';%.4g;%.4g', t.(f{1}), t.([f{1} '_std']));
    end
    fprintf('\n'); fprintf(fid, '\n');
end
fclose(fid);
if ~tracer, return, end
% --- figure
fig = figure('Visible', 'off', 'Position', [50 50 1500 850], 'Color', 'w');
if exist('theme', 'file'), theme(fig, 'light'); end       % lisible même si MATLAB est en thème sombre
switch campagne
    case {'capteurs', 'radars', 'mixtes'}
        P = {'d_det_med', '1re détection (médiane des menaces) [m]', [30 100]; ...
             'ta_min', 'Temps d''alerte, pire menace [s]', [2.16 7.2]; ...
             'freq_med', 'Fréquence effective par objet [Hz]', 20; ...
             'fantomes', 'Fausses alertes sur pistes fantômes', []; ...
             'ok22', 'Part des menaces alertées \geq 2,2 s', []; ...
             'W_plateau', 'Puissance capteurs + calcul du plateau [W]', []};
        noms_cas = {'S2 ligne HT', 'S2 fumée 0,7', 'S3 drone intrus', 'S3b oiseaux'};
    case 'radars_detection'
        P = {'d_det_med', '1re détection radar (médiane des menaces) [m]', [30 100]; ...
             't_av_min', 'Avance de la 1re détection, pire menace [s]', [2.16 7.2]; ...
             'freq_med', 'Fréquence de détection radar par objet [Hz]', 20; ...
             'fa_s', 'Fausses détections radar à moins de 250 m [1/s]', []; ...
             'frac_det', 'Part des menaces vues par le radar', []; ...
             'W_plateau', 'Puissance capteurs + calcul du plateau [W]', []};
        noms_cas = {'S2 ligne HT', 'S2 fumée 0,7', 'S3 drone intrus', 'S3b oiseaux'};
    case 'cameras_detection'
        P = {'d_det_min', '1re détection de la menace vue le plus tard [m]', [30 100]; ...
             't_av_min', 'Avance de la 1re détection, pire menace [s]', [2.16 7.2]; ...
             'vmax_emp_kmh', 'Vitesse max sûre déduite de la simulation [km/h]', 50; ...
             'freq_med', 'Fréquence de détection par objet [Hz]', 10; ...
             'fa_s', 'Fausses détections à moins de 250 m [1/s]', []; ...
             'W_plateau', 'Puissance capteurs + calcul du plateau [W]', []};
        noms_cas = {'S2 ligne HT', 'S2 fumée 0,7', 'S3 drone intrus', 'S3b oiseaux'};
    case 'algos'
        P = {'rms_pos', 'Erreur de suivi RMS (mobiles) [m]', []; ...
             'pred3', 'Erreur de prédiction à 3 s [m]', []; ...
             'gospa', 'GOSPA moyen (mobiles < 100 m) [m]', []; ...
             'fausses_pistes', 'Fausses pistes confirmées', []; ...
             'ruptures', 'Ruptures de piste (objets mobiles)', []; ...
             'cpu_ms', 'Calcul par pas de 50 ms [ms] (MATLAB)', 50};
        noms_cas = {'S3 drone intrus', 'S3b oiseaux', 'S2 forêt'};
end
nc = numel(ordre_cas); nv = numel(ordre_var);
for p = 1:size(P, 1)
    ax = subplot(2, 3, p); hold(ax, 'on'); grid(ax, 'on');
    M = nan(nc, nv); S = nan(nc, nv);
    for t = T
        c = find(strcmp(ordre_cas, t.cas)); v = find(strcmp(ordre_var, t.variante));
        M(c, v) = t.(P{p, 1}); S(c, v) = t.([P{p, 1} '_std']);
    end
    b = bar(ax, M, 'grouped');
    for v = 1:nv
        if any(isfinite(M(:, v)))
            errorbar(ax, b(v).XEndPoints, M(:, v), S(:, v), 'k.', 'LineWidth', 0.8, 'HandleVisibility', 'off');
        end
    end
    for y = P{p, 3}, yline(ax, y, 'r--', 'HandleVisibility', 'off'); end
    set(ax, 'XTick', 1:nc, 'XTickLabel', noms_cas); title(ax, P{p, 2}, 'Interpreter', 'tex');
    if p == 1
        if nv > 5   % beaucoup de variantes : légende en 3 colonnes en haut, avec de la place au-dessus des barres
            yl = ylim(ax); ylim(ax, [yl(1) yl(2) * (1 + 0.12 * ceil(nv / 3))]);
            legend(ax, strrep(ordre_var, '_', '\_'), 'Location', 'north', 'NumColumns', 3, 'FontSize', 7);
        else
            legend(ax, strrep(ordre_var, '_', '\_'), 'Location', 'best', 'FontSize', 8);
        end
    end
end
sgtitle(fig, sprintf('Campagne Monte-Carlo « %s » (barres : moyenne, traits : écart-type)', campagne), ...
    'Interpreter', 'none');
exportgraphics(fig, fullfile(racine, 'evaluation', 'figures', ['mc_' campagne '.png']), 'Resolution', 130);
close(fig);
end

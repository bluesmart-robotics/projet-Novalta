%% COMPARER_ARCHITECTURES  Compare des architectures légères : masse, puissance, prix, vitesse max sûre.
% Même calcul que les blocs « Bilan du plateau » et « Vitesse max sûre », sans Simulink et sans
% lancer de rayons : quelques secondes pour toute la liste. Pour voir une architecture en 3D,
% ouvrir un modèle exemple_*.slx (ou en composer un avec perception_charge_lib) et lancer Run.
%
% Chaque architecture est une liste de capteurs : clé du catalogue (montage par défaut, voir
% sl_montage_defaut) ou {clé, [x y z], lacet, site, roulis} (convention des blocs, voir
% sl_capteur_bloc ; roulis facultatif).
% Produit : tableau dans la fenêtre de commande, figures\comparaison_architectures.png et .csv

archs = {
    'Airy seul',                 {'lidar_rs_airy'}
    'Airy + caméra télé',        {'lidar_rs_airy', {'cam_tele', [0.6 0 0], 0, -5}}
    'Airy + caméra stéréo',      {'lidar_rs_airy', {'cam_stereo', [0.6 0 0], 0, -5}}
    'Airy + E2 frontal',         {'lidar_rs_airy', {'lidar_rs_e2', [0.6 0 0], 0, -5}}
    'Airy + Fairy 96',           {'lidar_rs_airy', 'lidar_rs_fairy96'}
    'Airy + MX frontal',         {'lidar_rs_airy', {'lidar_rs_mx', [0.6 0 0], 0, -5}}
    'Mid-360 seul',              {'lidar_mid360'}
    'Mid-360 + caméra télé',     {'lidar_mid360', {'cam_tele', [0.6 0 0], 0, -5}}
    'Fairy 96 seul',             {'lidar_rs_fairy96'}
    'MX frontal seul',           {{'lidar_rs_mx', [0.6 0 0], 0, -5}}
    'R3 : ARS 548 + 2 EMX',      {{'lidar_rs_emx', [0.6 0 0.05], 0, 6}, {'lidar_rs_emx', [0.6 0 -0.15], 0, -6}, ...
                                  {'radar_ars548', [0.5 0 -0.3], 0, -5}}
    % caméras et télémètres réels (feuille « Caméras », docs\cameras_reelles.md)
    'V1 : Airy + RPi GS 16 mm',  {'lidar_rs_airy', 'cam_rpi_gs16'}
    'V2 : Airy + Blackfly 25 mm', {'lidar_rs_airy', 'cam_bfs_51s5c_25'}
    'V3 : Airy + stéréo b 50 cm', {'lidar_rs_airy', 'cam_stereo_gs16_b50'}
    'V4 : V1 + télémètre TF03',  {'lidar_rs_airy', 'cam_rpi_gs16', {'telem_tf03_180', [0.6 0 -0.05], 0, 0}}
    'V5 : Airy + Hadron 640R',   {'lidar_rs_airy', 'cam_hadron640r'}
    'V6 : V1 + GenX320',         {'lidar_rs_airy', 'cam_rpi_gs16', {'cam_genx320', [0.6 0.06 0], 0, -5}}
    'V7 : V1 + ZED X 4 mm',      {'lidar_rs_airy', 'cam_rpi_gs16', {'cam_zedx_4mm', [0.6 0 -0.08], 0, -5}}
    'Airy + RPi HQ 16 mm',       {'lidar_rs_airy', 'cam_rpi_hq16'}
    'Airy + 2 RPi GS 16 (±8°)',  {'lidar_rs_airy', {'cam_rpi_gs16', [0.6 0.05 0], 8, 0}, {'cam_rpi_gs16', [0.6 -0.05 0], -8, 0}}
    'Airy + Boson 640 18°',      {'lidar_rs_airy', 'cam_boson640_18'}
    'Airy + ZED X 4 mm',         {'lidar_rs_airy', 'cam_zedx_4mm'}
    'Airy + SIYI A8 mini',       {'lidar_rs_airy', 'cam_siyi_a8'}
    'RPi GS 16 mm seule',        {'cam_rpi_gs16'}
    'Airy + TF03 seul',          {'lidar_rs_airy', 'telem_tf03_180'}
    };
opt = struct('f_min', 10, 't_reaction', 1, 'decel', 1.5, 'marge', 18);   % comme le bloc Vitesse max

na = size(archs, 1);
R = struct('nom', archs(:, 1), 'masse', 0, 'puissance', 0, 'prix', 0, 'vmax', 0, 'limite', '', ...
    'ligne', 0, 'pylone', 0, 'calculateur', '');
for a = 1:na
    liste = archs{a, 2};
    D = zeros(numel(liste), 7);
    for k = 1:numel(liste)
        c = liste{k};
        if ~iscell(c), c = {c}; end
        [pos, lacet, site] = sl_montage_defaut(c{1});
        roulis = 0;
        if numel(c) >= 2, pos = c{2}; end
        if numel(c) >= 3, lacet = c{3}; end
        if numel(c) >= 4, site = c{4}; end
        if numel(c) >= 5, roulis = c{5}; end
        D(k, :) = sl_capteur_bloc(c{1}, pos, lacet, site, false, roulis);
    end
    B = sl_bilan(sl_architecture(D), opt);
    R(a).masse = B.masse; R(a).puissance = B.puissance; R(a).prix = B.prix;
    R(a).vmax = 3.6 * B.vmax_globale; R(a).limite = B.classe_limitante;
    R(a).ligne = B.portee(strcmp(B.classes, 'ligne'));
    R(a).pylone = B.portee(strcmp(B.classes, 'pylone_mat'));
    R(a).calculateur = B.calculateur_ref;
end

fprintf('\n%-26s %8s %7s %8s %10s %8s %9s  %s\n', 'architecture', 'kg', 'W', 'k€', 'v max', 'ligne', ...
    'pylône', 'limite');
for a = 1:na
    fprintf('%-26s %8.2f %7.0f %8.1f %6.1f km/h %6.0f m %7.0f m  %s\n', R(a).nom, R(a).masse, ...
        R(a).puissance, R(a).prix / 1e3, R(a).vmax, R(a).ligne, R(a).pylone, R(a).limite);
end
fprintf(['Plateau complet : capteurs + calculateur (choisi selon le débit) + 20 %% ; vitesse max : arrêt ' ...
    'avant l''enveloppe de %g m (réaction %g s, %g m/s²), section de l''enveloppe vue à %g Hz ou plus.\n'], ...
    opt.marge, opt.t_reaction, opt.decel, opt.f_min);

ici = fileparts(mfilename('fullpath'));
if isempty(ici), ici = pwd; end
dossier = fullfile(ici, 'figures');
if ~isfolder(dossier), mkdir(dossier); end
T = struct2table(R);
writetable(T, fullfile(dossier, 'comparaison_architectures.csv'), 'Delimiter', ';');

% Figure : barres horizontales, triées par masse du plateau
[~, ordre] = sort([R.masse]);
Rs = R(ordre);
fig = figure('Color', 'w', 'Position', [60 60 1100 120 + 42 * na], 'Name', 'Comparaison des architectures');
try, theme(fig, 'light'); catch, end
ax = axes(fig, 'Position', [0.22 0.10 0.50 0.78]);
hold(ax, 'on');
v = [Rs.vmax];
coul = repmat([0.13 0.40 0.86], na, 1);
coul(v < 15, :) = repmat([0.85 0.20 0.15], nnz(v < 15), 1);
b = barh(ax, 1:na, v, 0.62, 'FaceColor', 'flat', 'EdgeColor', 'none');
b.CData = coul;
vmax_aff = max(90, max(v) * 1.08);
for a = 1:na
    text(ax, v(a) + 1, a, sprintf('%s km/h', strrep(sprintf('%.0f', v(a)), '.', ',')), ...
        'VerticalAlignment', 'middle', 'FontSize', 11, 'FontWeight', 'bold', 'Color', 0.7 * coul(a, :));
    if isnan(Rs(a).prix), px = 'prix ?'; else, px = sprintf('%s k€', strrep(sprintf('%.1f', Rs(a).prix / 1e3), '.', ',')); end
    text(ax, vmax_aff * 1.02, a, sprintf('%s kg · %s W · %s · ligne %s m', ...
        strrep(sprintf('%.2f', Rs(a).masse), '.', ','), sprintf('%.0f', Rs(a).puissance), px, ...
        sprintf('%.0f', Rs(a).ligne)), 'VerticalAlignment', 'middle', 'FontSize', 11, ...
        'Color', [0.25 0.25 0.25], 'Clipping', 'off');
end
set(ax, 'YTick', 1:na, 'YTickLabel', {Rs.nom}, 'YDir', 'reverse', 'XLim', [0 vmax_aff], ...
    'YLim', [0.4 na + 0.6], 'FontSize', 12, 'XColor', [0.3 0.3 0.3], 'YColor', [0.2 0.2 0.2], ...
    'TickLabelInterpreter', 'none');
grid(ax, 'on'); ax.YGrid = 'off'; box(ax, 'off');
xlabel(ax, 'vitesse max sûre [km/h]');
hold(ax, 'off');
annotation(fig, 'textbox', [0.01 0.93 0.98 0.06], 'String', ...
    'Architectures légères, de la plus légère à la plus lourde : vitesse max sûre et bilan du plateau', ...
    'EdgeColor', 'none', 'FontSize', 15, 'FontWeight', 'bold');
annotation(fig, 'textbox', [0.01 0.885 0.98 0.045], 'String', sprintf(['Arrêt avant l''enveloppe de %g m ' ...
    '(réaction %g s, %s m/s²), enveloppe entière vue à %g Hz ou plus ; plateau = capteurs + calculateur + ' ...
    '20 %% ; rouge : moins de 15 km/h'], opt.marge, opt.t_reaction, strrep(sprintf('%g', opt.decel), '.', ','), ...
    opt.f_min), 'EdgeColor', 'none', 'FontSize', 11, 'Color', [0.3 0.3 0.3]);
exportgraphics(fig, fullfile(dossier, 'comparaison_architectures.png'), 'Resolution', 200);
fprintf('Figure et tableau : %s\n', dossier);

function [T, Ts] = lidar_benchmark(varargin)
%LIDAR_BENCHMARK  Compare les LiDAR RoboSense du tableau sur les scénarios du simulateur.
%
%   [T, Ts] = lidar_benchmark()
%   [T, Ts] = lidar_benchmark('lidars', {'lidar_rs_m1p', 'lidar_rs_em4'}, 'scenarios', {'S2'})
%
%   Chaque LiDAR est monté SEUL sur le plateau (architecture 'LIDAR_<ID>', montage selon son
%   type, voir sensor_architecture) avec son modèle à lancer de rayons
%   (sensor_model_lidar_raycast). Pour chaque obstacle MENAÇANT du scénario (qui entre
%   réellement dans l'enveloppe du plateau, comme dans perception_metrics) :
%     - première détection (au moins min_pts impacts dans une trame) : instant, distance au
%       centre de l'enveloppe (même définition que perception_metrics, d_det) ;
%     - préavis maximal possible = entrée dans l'enveloppe - première détection (le suivi et
%       l'alerte ne peuvent que le réduire) ;
%     - fréquence de mise à jour effective : trames avec détection / durée [Hz] ;
%     - des_la_1re_trame : vu dès le début du scénario (la distance est alors limitée par la
%       géométrie du scénario, pas par le capteur).
%   Pas de suivi ni de localisation : pose VRAIE du plateau. Aucune toolbox n'est nécessaire
%   (la Sensor Fusion and Tracking Toolbox n'est pas utilisée). Pour la chaîne complète d'un
%   LiDAR (suivi, alerte) : run_perception_scenario(scenario_config('S2', 'arch', 'LIDAR_RS_EM4')).
%   Références (mêmes métriques, modèle de détection par défaut) : architectures C et B.
%
%   [T, Ts] = lidar_benchmark('lidars', 'aucun', 'ref', {'C', 'L1', 'L2', 'L3', 'L4'})
%       compare des architectures complètes (ici C et les architectures LiDAR L1 à L4)
%
%   Radars du tableau (feuille « Radar » de docs\specs_capteurs_lidar_camera.xlsx) : même banc,
%   chaque radar seul (architecture 'RADAR_<ID>') ; raccourci : radar_benchmark.
%   [T, Ts] = lidar_benchmark('lidars', 'aucun', 'radars', 'tous', 'nom', 'radar_benchmark')
%   [T, Ts] = lidar_benchmark('lidars', 'aucun', 'ref', {'C', 'C_ARS548', 'R1', 'R3', 'L1'}, 'nom', 'mixtes')
%
%   Options : 'lidars' (tous les lidar_rs_* du catalogue ; 'aucun'), 'radars' ({} : aucun ;
%   'tous' : tous les radar_* du tableau ; {'radar_ars548', ...}), 'cameras' ({} : aucune ; 'tous' :
%   toutes les caméras et tous les télémètres de la feuille « Caméras » ; {'cam_rpi_gs16', ...}),
%   'scenarios' ({'SU'} : scénario unique Novalta 16/12, exigences().scenario ; anciens :
%   {'S2', 'S3', 'S3b'}),
%   'ref' ({'C', 'B'} ; toute architecture de sensor_architecture, mixtes et '+' compris),
%   'smoke' (0 : fumée globale des scénarios), 'beam_div' (NaN : valeur du catalogue ;
%   1e-3 : 1 mrad), 'nom' ('lidar_benchmark' : dossier evaluation\<nom>\ et préfixe des
%   fichiers), 'save' (true : *.csv et figure), 'figures' (true), 'verbose' (true)
%   T  : une ligne par (scénario, menace, capteur) ; Ts : synthèse par capteur.
o = struct('lidars', {{}}, 'radars', {{}}, 'cameras', {{}}, 'scenarios', {{exigences().scenario}}, 'ref', {{'C', 'B'}}, ...
    'smoke', 0, 'beam_div', NaN, 'nom', 'lidar_benchmark', 'save', true, 'figures', true, 'verbose', true);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
C = sensor_catalog();
if ischar(o.lidars) && strcmpi(o.lidars, 'aucun')  % seulement les architectures de 'ref'
    o.lidars = {};
elseif isempty(o.lidars)
    f = fieldnames(C); o.lidars = f(strncmp(f, 'lidar_rs_', 9)).';
end
if ischar(o.radars) && strcmpi(o.radars, 'tous')    % radars du tableau (pas les radars génériques)
    o.radars = fieldnames(sensor_catalog_radar()).';
elseif ischar(o.radars) || isstring(o.radars)
    o.radars = cellstr(o.radars);
end
if ischar(o.cameras) && strcmpi(o.cameras, 'tous')  % caméras et télémètres du tableau (feuille Caméras)
    o.cameras = fieldnames(sensor_catalog_camera()).';
elseif ischar(o.cameras) || isstring(o.cameras)
    o.cameras = cellstr(o.cameras);
end
o.lidars = o.lidars(:).'; o.radars = o.radars(:).'; o.cameras = o.cameras(:).';
archs = [o.ref(:).', cellfun(@(s) ['LIDAR_' upper(s(7:end))], o.lidars, 'UniformOutput', false), ...
    cellfun(@(s) ['RADAR_' upper(s(7:end))], o.radars, 'UniformOutput', false), ...
    cellfun(@upper, o.cameras, 'UniformOutput', false)];   % 'cam_rpi_gs16' -> 'CAM_RPI_GS16'
noms = [o.ref(:).', o.lidars, o.radars, o.cameras];
DT = 0.05;                                         % pas de la vérité (comme le suivi)
lignes = {};
dossier = fullfile(fileparts(mfilename('fullpath')), o.nom);

for sc = 1:numel(o.scenarios)
    cfg = scenario_config(o.scenarios{sc}, 'smoke', o.smoke);
    PF = init_platform('p0', [cfg.center(:); cfg.h], 'V', cfg.V, 'cap', 0);
    world = init_world(cfg.env, cfg.world_opt{:});
    if ~isempty(cfg.objects)
        world.objects = [world.objects, cfg.objects];
    end
    world = prepare_world_arrays(world);
    [te, menaces] = entrees_(PF, world, cfg.T, DT);
    if isempty(menaces)
        warning('lidar_benchmark:menace', '%s : aucun obstacle menaçant.', cfg.name); continue
    end
    t1 = min(cfg.T, max(te(menaces)) + 0.5);       % inutile de simuler après la dernière entrée
    if o.verbose
        fprintf('\n[%s] %d menaces : %s\n', cfg.name, numel(menaces), strjoin({world.objects(menaces).name}, ', '));
    end
    for a = 1:numel(archs)
        S = init_sensor_params(archs{a}, 0);
        if isfinite(o.beam_div)
            for m = S.arch.mounts
                if isfield(S.catalog.(m.sensor), 'beam_div'), S.catalog.(m.sensor).beam_div = o.beam_div; end
            end
        end
        tic;
        D = platform_sensor_detections(PF, S, world, struct('seed', cfg.seed, 't1', t1, 'nav', [], 'lidar_pts', 2));
        tc = toc;
        for j = menaces(:).'
            k = D.truth == j & D.t <= te(j);
            td = min([D.t(k); Inf]);
            dd = NaN; fr = 0;
            if isfinite(td)
                dd = distance_centre_(PF, world, td, j);
                fr = numel(unique(D.t(k)))/max(te(j) - td, DT);
            end
            ob = world.objects(j);
            lignes(end+1, :) = {cfg.name, ob.name, ob.class_name, noms{a}, te(j), td, dd, te(j) - td, fr, ...
                td < 1/S.catalog.(S.arch.mounts(1).sensor).rate + 0.05}; %#ok<AGROW>
        end
        if o.verbose
            ds = cell2mat(lignes(end-numel(menaces)+1:end, 7));
            fprintf('  %-17s première détection la plus tardive : %5.0f m   (%.1f s de calcul)\n', noms{a}, min(ds), tc);
        end
    end
end
T = cell2table(lignes, 'VariableNames', {'scenario', 'menace', 'classe', 'capteur', 't_entree', ...
    't_det', 'd_det', 'preavis_max', 'freq_Hz', 'des_la_1re_trame'});
T.preavis_max(~isfinite(T.t_det)) = 0;

% ------------------------------------------------------------------ synthèse par capteur
Ts = table();
for a = 1:numel(noms)
    r = T(strcmp(T.capteur, noms{a}), :);
    if isempty(r), continue, end
    ligne = table(string(noms{a}), 'VariableNames', {'capteur'});
    if isfield(C, noms{a})
        c = C.(noms{a}); ligne.reference = string(c.ref);
        ligne.prix_eur = prix_(c); ligne.masse_kg = c.mass; ligne.puissance_W = c.power; ligne.rate_Hz = c.rate;
    else
        B = sensor_budget(noms{a}, 0, false);
        ligne.reference = string(sensor_architecture(noms{a}).label);
        ligne.prix_eur = B.cost_eur; ligne.masse_kg = B.platform_mass/1.2; ligne.puissance_W = B.platform_power/1.2;
        ligne.rate_Hz = max(B.rate);
    end
    for sc = unique(r.scenario).'
        rs_ = r(strcmp(r.scenario, sc{1}), :);
        champ = matlab.lang.makeValidName(['dmin_' char(sc{1})]);
        ligne.(champ) = min(rs_.d_det);               % menace vue le plus tard (NaN : jamais vue)
        ligne.(matlab.lang.makeValidName(['preavis_' char(sc{1})])) = min(rs_.preavis_max);
    end
    ligne.menaces_vues = string(sprintf('%d/%d', nnz(isfinite(r.t_det)), height(r)));
    ligne.preavis_min_s = min(r.preavis_max);
    ligne.ok_preavis_2s2 = all(r.preavis_max >= 30/(50/3.6));      % ancienne exigence (30 m à 50 km/h)
    E = exigences();
    ligne.ok_preavis = all(r.preavis_max >= E.t_preavis);           % Novalta 08/12 (≈ 2,2 s, latence comprise)
    ligne.ok_d40 = all(r.d_det >= E.d_id);                          % 1re détection à >= 40 m de la charge
    Ts = [Ts; ligne]; %#ok<AGROW>
end
if o.verbose
    fprintf('\n===== Banc capteurs (%s) : distance de la première détection de la menace vue le plus tard [m] =====\n', o.nom);
    disp(Ts);
end
if o.save
    if ~isfolder(dossier), mkdir(dossier); end
    suffixe = '';
    if isempty(o.lidars) && isempty(o.radars) && isempty(o.cameras), suffixe = ['_' strjoin(o.ref, '_')]; end
    if o.smoke > 0, suffixe = sprintf('%s_fumee%02.0f', suffixe, 10*o.smoke); end
    if isfinite(o.beam_div), suffixe = sprintf('%s_div%.1fmrad', suffixe, 1e3*o.beam_div); end
    writetable(T, fullfile(dossier, [o.nom '_details' suffixe '.csv']), 'Delimiter', ';');
    writetable(Ts, fullfile(dossier, [o.nom '_synthese' suffixe '.csv']), 'Delimiter', ';');
    if o.verbose, fprintf('Résultats : %s\n', dossier); end
end
if o.figures
    fig = trace_(Ts, o);
    if o.save
        exportgraphics(fig, fullfile(dossier, [o.nom suffixe '.png']), 'Resolution', 150);
    end
end
end

% =====================================================================================
function [te, menaces] = entrees_(PF, world, T, dt)
% Instant d'entrée réelle de chaque objet dans l'enveloppe (même test que perception_metrics)
env = collision_envelope(PF);
te = inf(numel(world.objects), 1);
for t = 0:dt:T
    c = platform_state(PF, t) + [0; 0; env.dz_mid]; zp = c(3) - env.dz_mid;
    [Cc, ~, ~, ids] = world_closest_points(world, t, c);
    dedans = hypot(Cc(1, :) - c(1), Cc(2, :) - c(2)) <= env.R & Cc(3, :) >= zp + env.dz_bas & Cc(3, :) <= zp + env.dz_haut;
    nouv = ids(dedans);
    nouv = nouv(~isfinite(te(nouv)));
    te(nouv) = t;
end
menaces = find(isfinite(te));
end

function d = distance_centre_(PF, world, t, j)
% Distance horizontale du centre de l'enveloppe au point le plus proche de l'objet j
env = collision_envelope(PF);
c = platform_state(PF, t) + [0; 0; env.dz_mid];
cp = obstacle_closest_point(world.objects(j), t, c);
d = hypot(cp(1) - c(1), cp(2) - c(2));
end

function p = prix_(c)
if isfield(c, 'price_eur'), p = c.price_eur; else, p = NaN; end
end

function fig = trace_(Ts, o)
% Distance de première détection (menace vue le plus tard) par scénario, et prix
vis = 'on'; if o.save, vis = 'off'; end
fig = figure('Color', 'w', 'Visible', vis, 'Position', [100 100 1300 680]);
try
    theme(fig, 'light');                          % thème clair (R2025a et suivantes)
catch
end
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'loose');
v = Ts.Properties.VariableNames;
cd_ = v(startsWith(v, 'dmin_'));
X = Ts{:, cd_}; X(isnan(X)) = 0;
etiq = regexprep(cellstr(Ts.capteur), '^(lidar_rs_|radar_|cam_|telem_)', '');
etiq = upper(strrep(etiq, '_', ' '));
coul = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.93 0.69 0.13; 0.47 0.67 0.19];
ax = nexttile(tl);
b = barh(ax, X, 'EdgeColor', 'none');
for k = 1:numel(b), b(k).FaceColor = coul(1 + mod(k - 1, 4), :); end
set(ax, 'YTick', 1:height(Ts), 'YTickLabel', etiq, 'YDir', 'reverse', 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
hold(ax, 'on');
xline(ax, 30, '--', 'Color', [0.8 0.1 0.1], 'LineWidth', 1.2, 'HandleVisibility', 'off');
xline(ax, 100, '--', 'Color', [0.1 0.5 0.1], 'LineWidth', 1.2, 'HandleVisibility', 'off');
yl = height(Ts) + 0.9;
text(ax, 31, yl, '30 m exigé', 'Color', [0.8 0.1 0.1], 'FontSize', 8, 'VerticalAlignment', 'top');
text(ax, 101, yl, '100 m visé', 'Color', [0.1 0.5 0.1], 'FontSize', 8, 'VerticalAlignment', 'top');
ylim(ax, [0.4 height(Ts) + 1.2]);
legend(ax, strrep(strrep(cd_, 'dmin_', ''), '_', ' '), 'Location', 'southeast', 'Color', 'w', 'TextColor', 'k');
xlabel(ax, {'Distance de première détection de la menace vue le plus tard [m]', '(0 : jamais vue ; pose vraie, sans suivi)'});
title(ax, 'Détection des menaces des scénarios', 'Color', 'k');
grid(ax, 'on');
ax2 = nexttile(tl);
barh(ax2, Ts.prix_eur/1e3, 'FaceColor', [0.55 0.35 0.15], 'EdgeColor', 'none');
set(ax2, 'YTick', 1:height(Ts), 'YTickLabel', etiq, 'YDir', 'reverse', 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
ylim(ax2, [0.4 height(Ts) + 1.2]);
xlabel(ax2, {'Prix unitaire indicatif [k€ HT]', '(architectures : capteurs + calculateur, hors intégration)'});
title(ax2, 'Prix indicatifs (tableau des specs, date de relevé par ligne)', 'Color', 'k');
grid(ax2, 'on');
for k = 1:height(Ts)
    if isnan(Ts.prix_eur(k)), text(ax2, 0.2, k, 'prix non publié', 'FontSize', 8, 'Color', 'k'); end
end
end

%% DEMO_DRONE_3D
% Charge en vol portée par l'essaim de drones : comparaison 3D des LiDAR du tableau
% dans deux scènes, une forêt et un chantier BTP (MATLAB pur, sans toolbox).
%
% Produit dans le dossier figures_drone :
%   - une figure par LiDAR (forêt à gauche, BTP à droite) : NN_<id>.png
%   - une planche par scène avec les 17 LiDAR : planche_foret.png, planche_btp.png
%   - une synthèse chiffrée : synthese_drone.png et resultats_drone.csv
%
% Montage sur la charge (modifiable dans pose_charge, en bas du script) :
%   - capteurs frontaux (M, EM, E) : face à l'avant, inclinés de 10° vers le bas
%   - capteurs 360° (Ruby Plus, Helios, Fairy) : à plat
%   - capteurs hémisphériques (Bpearl, Airy) : dôme vers l'avant, incliné de 30° vers le bas
%
% Pour regarder un ou deux LiDAR en 3D interactif : selection = {'RS_M1P','RS_E1R'};
% garder_ouvertes = true;

% --- Réglages ---------------------------------------------------------------
selection       = {};             % {} = tous les LiDAR du tableau, sinon liste d'identifiants
garder_ouvertes = false;          % true : laisse les figures ouvertes (rotation à la souris)
exporter        = true;           % enregistre les PNG et le CSV
tangage_avant   = 10;             % ° vers le bas pour les capteurs frontaux
portee          = 'reflectivite'; % 'max', '10pct' ou 'reflectivite'
divergence_mrad = 0;              % divergence du faisceau (non publiée) : 0 = rayons idéaux
bande_vol       = 3;              % ± m autour de l'altitude de vol pour « obstacles à hauteur de vol »
rng(1);

% --- Données ----------------------------------------------------------------
ici = fileparts(mfilename('fullpath'));
if isempty(ici), ici = pwd; end
dossier = fullfile(ici, 'figures_drone');
if exporter && ~isfolder(dossier), mkdir(dossier); end

lidars = charger_capteurs();
if ~isempty(selection)
    lidars = lidars(ismember({lidars.id}, selection));
end
scenes = {scene_foret(), scene_btp()};
C = scenes{1}.classes;
critique = [C.critique];
iCable = find(strcmp({C.nom}, 'Câble'));
n = numel(lidars);
nS = numel(scenes);
vis = 'off';
if garder_ouvertes, vis = 'on'; end

% --- Simulation -------------------------------------------------------------
nuages = cell(n, nS);
lignes = cell(n * nS, 9);
for k = 1:n
    L = lidars(k);
    for s = 1:nS
        sc = scenes{s};
        pose = pose_charge(L, [0 0 sc.altitude], tangage_avant);
        [pts, info] = simuler_lidar(L, pose, sc, 'Portee', portee, 'Divergence_mrad', divergence_mrad);
        P = reshape(pts, [], 3);
        cl = info.classe(:);
        ok = isfinite(cl);
        P = P(ok, :);
        cl = cl(ok);
        rng_m = sqrt(sum((P - pose.position).^2, 2));
        estCrit = critique(cl).';
        estCable = cl == iCable;
        horsSol = cl ~= 1;
        hauteurVol = horsSol & abs(P(:, 3) - sc.altitude) <= bande_vol & P(:, 1) > 1;
        nuages{k, s} = struct('P', P, 'classe', cl, 'pose', pose);
        lignes(nS * (k - 1) + s, :) = {string(L.Modele), string(pose.montage), string(sc.nom), ...
            size(P, 1), nnz(estCable), max_ou_nan(rng_m(estCable)), nnz(estCrit), ...
            nnz(hauteurVol), max_ou_nan(rng_m(estCrit))};
    end
    fprintf('%-20s simulé\n', L.Modele);
end
resultats = cell2table(lignes, 'VariableNames', {'Modele', 'Montage', 'Scene', 'Points', ...
    'Points_cables', 'Distance_cable_max_m', 'Points_obstacles_critiques', ...
    'Points_hauteur_vol', 'Portee_obstacle_max_m'});
disp(resultats);
if exporter
    writetable(resultats, fullfile(dossier, 'resultats_drone.csv'), 'Delimiter', ';');
end

% --- Une figure par LiDAR ---------------------------------------------------
for k = 1:n
    L = lidars(k);
    fig = figure('Visible', vis, 'Color', 'w', 'Position', [40 40 1900 760], 'Name', L.Modele);
    clair(fig);
    tl = tiledlayout(fig, 1, nS, 'TileSpacing', 'compact', 'Padding', 'loose');
    for s = 1:nS
        ax = nexttile(tl);
        tracer_nuage(ax, nuages{k, s}, scenes{s});
        r = resultats(nS * (k - 1) + s, :);
        title(ax, {sprintf('%s – %s points', scenes{s}.nom, fmt_milliers(r.Points)), ...
            sprintf('câbles : %s  ·  obstacles à ±%d m du vol : %s pts', ...
            txt_cables(r.Points_cables, r.Distance_cable_max_m), bande_vol, fmt_milliers(r.Points_hauteur_vol))}, ...
            'FontSize', 10, 'FontWeight', 'normal', 'Color', 'k');
    end
    title(tl, {L.Modele, sprintf('%g Hz · %g° × %g° · montage %s', L.sim.UpdateRate, ...
        diff(L.sim.AzimuthLimits), diff(L.sim.ElevationLimits), nuages{k, 1}.pose.court)}, ...
        'FontWeight', 'bold', 'FontSize', 13, 'Color', 'k');
    annotation(fig, 'textbox', [0.005 0.005 0.7 0.04], 'String', sprintf('%s – %s. Une trame, portée %s, montage : %s.', ...
        L.Modele, L.Technologie, lib_portee(portee), nuages{k, 1}.pose.montage), 'EdgeColor', 'none', ...
        'FontSize', 9, 'Color', [0.3 0.3 0.3], 'Interpreter', 'none');
    if exporter
        exportgraphics(fig, fullfile(dossier, sprintf('%02d_%s.png', k, L.id)), 'Resolution', 110);
    end
    if ~garder_ouvertes, close(fig); end
end

% --- Planches : tous les LiDAR par scène ------------------------------------
if n > 1
    fichiers = {'planche_foret.png', 'planche_btp.png'};
    nc = ceil(sqrt(n + 1));
    nr = ceil((n + 1) / nc);
    for s = 1:nS
        fig = figure('Visible', vis, 'Color', 'w', 'Position', [20 20 2600 1600], ...
            'Name', ['Planche ' scenes{s}.nom]);
        clair(fig);
        tl = tiledlayout(fig, nr, nc, 'TileSpacing', 'tight', 'Padding', 'loose');
        for k = 1:n
            ax = nexttile(tl);
            tracer_nuage(ax, nuages{k, s}, scenes{s}, 'Legende', false, 'Taille', 1, ...
                'TailleCritique', 4, 'MaxSol', 2.5e4, 'MaxAutres', 6e4);
            r = resultats(nS * (k - 1) + s, :);
            title(ax, sprintf('%s – %s pts, câbles %d', lidars(k).Modele, fmt_milliers(r.Points), ...
                r.Points_cables), 'FontSize', 9);
            xlabel(ax, ''); ylabel(ax, ''); zlabel(ax, '');
        end
        ax = nexttile(tl);                       % case légende
        hold(ax, 'on');
        for c = 1:numel(C)
            scatter3(ax, NaN, NaN, NaN, 40, C(c).couleur, 'filled', 'DisplayName', C(c).nom);
        end
        plot3(ax, NaN, NaN, NaN, 'p', 'MarkerSize', 12, 'MarkerFaceColor', [1 0.9 0], ...
            'MarkerEdgeColor', 'k', 'DisplayName', 'Charge + capteur');
        axis(ax, 'off');
        legend(ax, 'Location', 'west', 'FontSize', 11);
        title(tl, sprintf('%s – charge à %g m, une trame par LiDAR, portée %s', ...
            scenes{s}.nom, scenes{s}.altitude, lib_portee(portee)), 'FontWeight', 'bold', 'FontSize', 14, 'Color', 'k');
        if exporter
            exportgraphics(fig, fullfile(dossier, fichiers{s}), 'Resolution', 100);
        end
        if ~garder_ouvertes, close(fig); end
    end
end

% --- Synthèse chiffrée ----------------------------------------------------------
noms = categorical(string({lidars.Modele}), string({lidars.Modele}));
parScene = @(var) reshape(resultats.(var), nS, n).';
fig = figure('Visible', vis, 'Color', 'w', 'Position', [40 40 1700 1150], 'Name', 'Synthèse drone');
clair(fig);
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);
bar(ax, noms, parScene('Points_hauteur_vol'));
set(ax, 'YScale', 'log'); grid(ax, 'on');
ylabel(ax, 'points / trame (log)');
title(ax, sprintf('Obstacles à ±%d m de l''altitude de vol, devant la charge', bande_vol));
legend(ax, cellfun(@(x) x.nom, scenes, 'UniformOutput', false), 'Location', 'northeast');
ax = nexttile(tl);
bar(ax, noms, parScene('Points_cables'));
set(ax, 'YScale', 'log'); grid(ax, 'on');
ylabel(ax, 'points / trame (log)');
title(ax, 'Points sur câbles (lignes électriques, câble de levage, élingues)');
ax = nexttile(tl);
bar(ax, noms, parScene('Distance_cable_max_m'));
grid(ax, 'on');
ylabel(ax, 'm');
title(ax, 'Distance du point de câble le plus lointain détecté (0 / vide = câble non vu)');
title(tl, sprintf('Synthèse – une trame par LiDAR, portée %s, divergence %g mrad', ...
    lib_portee(portee), divergence_mrad), 'FontWeight', 'bold', 'Color', 'k');
if exporter
    exportgraphics(fig, fullfile(dossier, 'synthese_drone.png'), 'Resolution', 110);
end
if ~garder_ouvertes, close(fig); end
if exporter
    fprintf('Figures enregistrées dans %s\n', dossier);
end

% =============================================================================
function pose = pose_charge(L, position, tangage_avant)
% Montage du capteur sur la charge selon son champ de vue.
pose.position = position;
if L.sim.ElevationLimits(1) >= 0
    pose.orientation = [0 120 0];              % hémisphérique : dôme avant, 30° vers le bas
    pose.montage = 'dôme vers l''avant, incliné 30° vers le bas';
    pose.court = 'dôme avant −30°';
elseif diff(L.sim.AzimuthLimits) >= 360 - 1e-6
    pose.orientation = [0 0 0];                % 360° : à plat
    pose.montage = 'à plat (360°)';
    pose.court = 'à plat';
else
    pose.orientation = [0 tangage_avant 0];    % frontal
    pose.montage = sprintf('frontal, incliné %g° vers le bas', tangage_avant);
    pose.court = sprintf('frontal −%g°', tangage_avant);
end
end

function clair(fig)
% Thème clair (MATLAB R2025a+ peut être en thème sombre par défaut).
try
    theme(fig, 'light');
catch
end
end

function s = lib_portee(portee)
switch lower(portee)
    case 'reflectivite', s = 'selon la réflectivité des objets';
    case '10pct',        s = 'à 10 % de réflectivité';
    otherwise,           s = 'maximale';
end
end

function v = max_ou_nan(x)
if isempty(x), v = NaN; else, v = max(x); end
end

function s = fmt_milliers(n)
s = regexprep(sprintf('%d', round(n)), '\d(?=(\d{3})+$)', '$0 ');
end

function s = txt_cables(n, dmax)
if n == 0
    s = 'non vus';
else
    s = sprintf('%s pts (jusqu''à %.0f m)', fmt_milliers(n), dmax);
end
end

function fichiers = sl_trace3d(A, S, opt)
%SL_TRACE3D  Vue 3D et vue de côté d'une architecture capteurs dans une scène de l'étude LiDAR.
%
%   fichiers = sl_trace3d(A, S, opt)
%   A   : sl_architecture (bloc « Plateau capteurs ») ou sensor_architecture
%   S   : [code altitude] (bloc « Scène ») ; altitude NaN = altitude prévue par la scène
%   opt : long_cone (55 m)       longueur maximale des cônes tracés ; un capteur qui porte moins
%                                loin sur une ligne (réflectivité 10 %) a un cône plus court
%         vue_cote (true)        trace aussi la vue de côté (site couvert par chaque capteur)
%         enregistrer (true)     PNG dans opt.dossier : <nom>_3d.png, <nom>_cote.png
%         nom ('architecture'), dossier (simulink\figures), visible ('on'), max_rayons (4e5)
%
%   LiDAR : une trame simulée par lancer de rayons (simuler_lidar, portée selon la réflectivité
%   de la classe touchée) ; les points sont colorés par LiDAR, les câbles touchés en rouge.
%   Radar, caméras et télémètres : niveau objet, comme sensor_model_objet : une détection par
%   élément de la scène (point le plus proche) dans le champ et à portée pour sa classe ; pas de
%   masquage. Marqueurs : radar losange, caméra carré, thermique triangle, événementielle rond,
%   télémètre étoile (scène immobile : la caméra événementielle est tracée comme une caméra).
%   Le sol n'est pas tracé pour le radar et la caméra. Orientation des capteurs : lacet, site et
%   roulis des blocs (sl_rotation). Fonctions communes : sl_capteurs_3d, sl_detecter, sl_cone,
%   sl_dessiner_scene (aussi utilisées par sl_vol_anime et sl_schema_champs).

if nargin < 3, opt = struct(); end
def = struct('long_cone', 55, 'vue_cote', true, 'enregistrer', true, 'nom', 'architecture', ...
    'dossier', fullfile(fileparts(mfilename('fullpath')), 'figures'), 'visible', 'on', ...
    'max_rayons', 4e5);
opt = completer(opt, def);
fichiers = {};
SC = sl_scenes();
S = double(S(:).');
code_scene = round(S(1));
sc = SC(code_scene).fabrique();
alt = sc.altitude;
if numel(S) > 1 && isfinite(S(2)), alt = S(2); end
P0 = [0 0 alt];
lim = sc.limites;
lim(1) = max(lim(1), -12);
rng(1);

% --- Capteurs et simulation : LiDAR par lancer de rayons, radar et caméra au niveau objet ---
cap = sl_capteurs_3d(A, P0);
n = numel(cap);
res = cell(1, n);
for k = 1:n
    if strcmp(cap(k).genre, 'lidar')
        res{k} = sl_detecter(cap(k), sc, sl_lidar_sim(cap(k).cle, cap(k).s, opt.max_rayons));
    else
        res{k} = sl_detecter(cap(k), sc);
    end
end

% --- Figure 3D -----------------------------------------------------------------------
fig = figure('Visible', opt.visible, 'Color', 'w', 'Position', [40 40 1250 660], ...
    'Name', ['Vue 3D : ' A.label]);
clair(fig);
ax = axes(fig, 'Position', [0.03 0.12 0.96 0.82]);
hold(ax, 'on');
patch(ax, lim([1 2 2 1]), lim([3 3 4 4]), zeros(1, 4), [0.94 0.93 0.90], ...
    'EdgeColor', 'none', 'FaceAlpha', 0.7, 'HandleVisibility', 'off');
sl_dessiner_scene(ax, sc);
for k = 1:n
    sl_cone(ax, cap(k), lim, min(opt.long_cone, cap(k).s.range(3)));   % pas plus loin que la portée sur une ligne
end
stats = {};
for k = 1:n
    c = cap(k); r = res{k};
    if strcmp(c.genre, 'lidar')
        sol = r.classe == 1;
        Ps = r.P(sol, :);
        if size(Ps, 1) > 30000, Ps = Ps(randperm(size(Ps, 1), 30000), :); end
        if ~isempty(Ps)
            scatter3(ax, Ps(:, 1), Ps(:, 2), Ps(:, 3), 0.6, 0.45 * c.couleur + 0.55, 'filled', ...
                'HandleVisibility', 'off');
        end
        Po = r.P(~sol & r.classe ~= 5, :);
        if size(Po, 1) > 120000, Po = Po(randperm(size(Po, 1), 120000), :); end
        scatter3(ax, Po(:, 1), Po(:, 2), Po(:, 3), 1.6, c.couleur, 'filled', ...
            'DisplayName', sprintf('Vu par le %s', c.court));
        txt = sprintf('%s : %s points, dont %s sur les câbles', c.court, milliers(size(r.P, 1)), ...
            milliers(nnz(r.classe == 5)));
        if r.allege > 1, txt = [txt ' (grille allégée pour l''affichage)']; end
        stats{end+1} = txt; %#ok<AGROW>
    elseif strcmp(c.genre, 'radar')
        scatter3(ax, r.P(:, 1), r.P(:, 2), r.P(:, 3), 20, c.couleur, 'd', 'filled', ...
            'MarkerEdgeColor', 0.5 * c.couleur, 'LineWidth', 0.5, 'DisplayName', ...
            sprintf('Échos %s', c.court));
        stats{end+1} = sprintf('%s : %d échos, dont %d sur les câbles', c.court, size(r.P, 1), ...
            nnz(r.classe == 5)); %#ok<AGROW>
    else
        scatter3(ax, r.P(:, 1), r.P(:, 2), r.P(:, 3), 22, c.couleur, marqueur(c.genre), 'filled', ...
            'MarkerEdgeColor', 0.5 * c.couleur, 'LineWidth', 0.5, 'DisplayName', ...
            sprintf('Détections %s', c.court));
        stats{end+1} = sprintf('%s : %d détections, dont %d sur les câbles', c.court, size(r.P, 1), ...
            nnz(r.classe == 5)); %#ok<AGROW>
    end
end
Pc = zeros(0, 3);
for k = 1:n
    if strcmp(cap(k).genre, 'lidar'), Pc = [Pc; res{k}.P(res{k}.classe == 5, :)]; end %#ok<AGROW>
end
if ~isempty(Pc)
    scatter3(ax, Pc(:, 1), Pc(:, 2), Pc(:, 3), 5, [0.85 0.05 0.05], 'filled', ...
        'DisplayName', 'Câbles vus par les LiDAR');
end
plot3(ax, P0(1), P0(2), P0(3), 'p', 'MarkerSize', 15, 'MarkerFaceColor', [1 0.88 0], ...
    'MarkerEdgeColor', 'k', 'DisplayName', sprintf('Charge + capteurs (%g m)', alt));
if code_scene == 1
    etiquette(ax, [27 -50 25], 'ligne électrique');
    etiquette(ax, [60 -22 47], 'grue');
    etiquette(ax, [101 8 17], 'bâtiment');
    etiquette(ax, [124 -45 23], 'arbres');
end
axis(ax, lim);
set(ax, 'DataAspectRatio', [1 1 1], 'FontSize', 11, 'Color', 'w', ...
    'XColor', [0.3 0.3 0.3], 'YColor', [0.3 0.3 0.3], 'ZColor', [0.3 0.3 0.3], ...
    'GridColor', [0.6 0.6 0.6], 'Projection', 'perspective');
view(ax, -42, 17);
grid(ax, 'on'); box(ax, 'on');
xlabel(ax, 'x, sens de vol [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
lg = legend(ax, 'Location', 'northeast', 'FontSize', 13, 'Color', 'w', 'TextColor', 'k', ...
    'EdgeColor', [0.75 0.75 0.75]);
lg.ItemTokenSize = [14 14];
annotation(fig, 'textbox', [0.01 0.945 0.98 0.05], 'String', sprintf('%s · %s, charge à %g m', ...
    A.label, SC(code_scene).court, alt), 'EdgeColor', 'none', 'FontSize', 15, 'FontWeight', 'bold', ...
    'Interpreter', 'none');
annotation(fig, 'textbox', [0.01 0.0 0.98 0.045], 'String', strjoin(stats, '   ·   '), ...
    'EdgeColor', 'none', 'FontSize', 11, 'Color', [0.25 0.25 0.25], 'Interpreter', 'none');
hold(ax, 'off');
if opt.enregistrer
    if ~isfolder(opt.dossier), mkdir(opt.dossier); end
    f = fullfile(opt.dossier, [opt.nom '_3d.png']);
    exportgraphics(fig, f, 'Resolution', 200);
    fichiers{end+1} = f;
end

% --- Vue de côté -------------------------------------------------------------------------
if ~opt.vue_cote, return, end
fig2 = figure('Visible', opt.visible, 'Color', 'w', 'Position', [60 60 860 420], ...
    'Name', ['Vue de côté : ' A.label]);
clair(fig2);
ax = axes(fig2, 'Position', [0.075 0.30 0.91 0.66]);
hold(ax, 'on');
xl = [-3 min(130, lim(2))];
zl = [0 lim(6)];
zsol = -4;
patch(ax, [xl(1) xl(2) xl(2) xl(1)], [zsol zsol 0 0], [0.88 0.85 0.79], 'EdgeColor', 'none', ...
    'HandleVisibility', 'off');
ang = (-90:0.5:90).';
libs = cell(1, n);
for k = n:-1:1
    c = cap(k);
    w = [cosd(ang), zeros(size(ang)), sind(ang)];
    v = w * c.R;
    a = atan2(v(:, 2), v(:, 1));
    e = atan2(v(:, 3), hypot(v(:, 1), v(:, 2)));
    vis = dans_champ(a, e, c);
    plages = suites(vis);
    o = c.O([1 3]);
    portee = c.s.range(3);                 % portée sur une ligne (réflectivité 10 %)
    lib = {};
    for p = 1:size(plages, 1)
        a1 = ang(plages(p, 1)); a2 = ang(plages(p, 2));
        arc = linspace(a1, a2, 60);
        pts = zeros(numel(arc), 2);
        for q = 1:numel(arc)
            pts(q, :) = o + min(longueur_2d(o, arc(q), xl, zl), portee) * [cosd(arc(q)) sind(arc(q))];
        end
        patch(ax, [o(1); pts(:, 1)], [o(2); pts(:, 2)], c.couleur, 'FaceAlpha', 0.10, ...
            'EdgeColor', 'none', 'HandleVisibility', 'off');
        for s1 = [a1 a2]
            Lr = min(longueur_2d(o, s1, xl, zl), portee);
            plot(ax, o(1) + [0 Lr * cosd(s1)], o(2) + [0 Lr * sind(s1)], '-', 'Color', c.couleur, ...
                'LineWidth', 1.8, 'HandleVisibility', 'off');
        end
        lib{end+1} = sprintf('%s° à %s°', signe(a1), signe(a2)); %#ok<AGROW>
    end
    if c.s.fov_v < deg2rad(2)              % faisceau étroit (télémètre) : plus fin que la grille
        lib = {sprintf('faisceau de %s° à %s°', deg_txt(rad2deg(c.s.fov_v)), signe(c.pitch))};
    end
    if isempty(lib), lib = {'ne voit pas devant'}; end
    libs{k} = sprintf('%s : %s, ligne à %.0f m', c.court, strjoin(lib, ', '), portee);
end
for k = 1:n
    plot(ax, NaN, NaN, '-', 'Color', cap(k).couleur, 'LineWidth', 4, 'DisplayName', libs{k});
end
for k = 1:n
    c = cap(k); r = res{k};
    m = abs(r.P(:, 2)) < 12;
    if strcmp(c.genre, 'lidar')
        sol = r.classe == 1;
        scatter(ax, r.P(m & sol, 1), r.P(m & sol, 3), 2, 0.45 * c.couleur + 0.55, 'filled', ...
            'HandleVisibility', 'off');
        scatter(ax, r.P(m & ~sol, 1), r.P(m & ~sol, 3), 3, c.couleur, 'filled', 'HandleVisibility', 'off');
    else
        mk = marqueur(c.genre);
        scatter(ax, r.P(m, 1), r.P(m, 3), 26, c.couleur, mk, 'filled', 'MarkerEdgeColor', 0.5 * c.couleur, ...
            'HandleVisibility', 'off');
    end
end
plot(ax, xl, [alt alt], ':', 'Color', [0.35 0.35 0.35], 'LineWidth', 1, 'HandleVisibility', 'off');
text(ax, xl(2) - 1, alt + 0.8, 'altitude de vol', 'FontSize', 13, 'Color', [0.3 0.3 0.3], ...
    'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom');
plot(ax, P0(1), P0(3), 'p', 'MarkerSize', 16, 'MarkerFaceColor', [1 0.88 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
axis(ax, [xl zsol zl(2)]);
set(ax, 'DataAspectRatio', [1 1 1], 'FontSize', 13, 'Color', 'w', 'Layer', 'top', ...
    'XColor', [0.3 0.3 0.3], 'YColor', [0.3 0.3 0.3]);
grid(ax, 'on'); box(ax, 'on');
xlabel(ax, 'x, sens de vol [m]'); ylabel(ax, 'z [m]');
if n > 0
    legend(ax, 'Location', 'southoutside', 'Orientation', 'horizontal', 'NumColumns', min(n, 2), ...
        'FontSize', 13, 'Box', 'off');
end
hold(ax, 'off');
if opt.enregistrer
    f = fullfile(opt.dossier, [opt.nom '_cote.png']);
    exportgraphics(fig2, f, 'Resolution', 200);
    fichiers{end+1} = f;
end
end

% =========================================================================================
function v = dans_champ(a, e, c)
if c.tour
    vaz = true(size(a));
else
    vaz = a >= c.az_lim(1) - 1e-9 & a <= c.az_lim(2) + 1e-9;
end
v = vaz & e >= c.el_lim(1) - 1e-9 & e <= c.el_lim(2) + 1e-9;
end

function p = suites(vis)
% indices [début fin] des suites de valeurs vraies
d = diff([false; vis(:); false]);
p = [find(d == 1), find(d == -1) - 1];
end

function L = longueur_2d(o, s, xl, zl)
dx = cosd(s); dz = sind(s);
L = inf;
if dx > 0, L = min(L, (xl(2) - o(1)) / dx); end
if dx < 0, L = min(L, (xl(1) - o(1)) / dx); end
if dz > 0, L = min(L, (zl(2) - o(2)) / dz); end
if dz < 0, L = min(L, (zl(1) - o(2)) / dz); end
end

function etiquette(ax, p, s)
text(ax, p(1), p(2), p(3), s, 'FontSize', 15, 'Color', [0.15 0.15 0.15], ...
    'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 1], ...
    'Margin', 1, 'EdgeColor', 'none');
end

function s = signe(a)
a = round(a * 10) / 10;
if a > 0
    s = sprintf('+%g', a);
elseif a < 0
    s = sprintf('−%g', -a);
else
    s = '0';
end
end

function s = milliers(x)
s = sprintf('%d', round(x));
if numel(s) > 3, s = [s(1:end-3) ' ' s(end-2:end)]; end
end

function clair(fig)
try
    theme(fig, 'light');
catch
end
end

function o = completer(o, d)
f = fieldnames(d);
for k = 1:numel(f)
    if ~isfield(o, f{k}) || isempty(o.(f{k})), o.(f{k}) = d.(f{k}); end
end
end

function mk = marqueur(genre)
switch genre
    case 'radar',          mk = 'd';
    case 'thermique',      mk = '^';
    case 'evenementielle', mk = 'o';
    case 'telemetre',      mk = 'p';
    otherwise,             mk = 's';
end
end

function t = deg_txt(x)
% angle en degrés : entier, une décimale pour les faisceaux étroits
if x < 5, t = strrep(sprintf('%.1f', x), '.', ','); else, t = sprintf('%.0f', x); end
end

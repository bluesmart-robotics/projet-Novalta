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
%   Le sol n'est pas tracé pour le radar et la caméra.

if nargin < 3, opt = struct(); end
def = struct('long_cone', 55, 'vue_cote', true, 'enregistrer', true, 'nom', 'architecture', ...
    'dossier', fullfile(fileparts(mfilename('fullpath')), 'figures'), 'visible', 'on', ...
    'max_rayons', 4e5);
opt = completer(opt, def);
fichiers = {};
C = sensor_catalog();
K = sl_catalogue();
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

% --- Capteurs ------------------------------------------------------------------------
pal_lidar = [0.13 0.40 0.86; 0.58 0.22 0.74; 0.00 0.55 0.60; 0.20 0.20 0.55; 0.75 0.20 0.45];
pal_radar = [0.93 0.45 0.05; 0.75 0.30 0.00; 0.95 0.65 0.10];
pal_cam   = [0.10 0.60 0.30; 0.40 0.68 0.10; 0.05 0.42 0.25];
pal_th    = [0.85 0.15 0.35; 0.65 0.10 0.20];
pal_ev    = [0.45 0.25 0.80; 0.30 0.15 0.60];
pal_tel   = [0.25 0.25 0.25; 0.50 0.50 0.50];
nl = 0; nr = 0; nc = 0; nt = 0; ne = 0; nd = 0;
n = numel(A.mounts);
if isfield(A, 'courts'), courts = A.courts; else, courts = {A.mounts.sensor}; end
cap = struct('cle', {}, 's', {}, 'court', {}, 'genre', {}, 'O', {}, 'R', {}, 'couleur', {}, ...
    'az_lim', {}, 'el_lim', {}, 'tour', {}, 'yaw', {}, 'pitch', {});
for k = 1:n
    m = A.mounts(k);
    s = C.(m.sensor);
    g = K.genres{strcmp(K.cles, m.sensor)};
    switch g
        case 'lidar',  nl = nl + 1; coul = pal_lidar(mod(nl - 1, size(pal_lidar, 1)) + 1, :);
        case 'radar',  nr = nr + 1; coul = pal_radar(mod(nr - 1, size(pal_radar, 1)) + 1, :);
        case 'thermique',      nt = nt + 1; coul = pal_th(mod(nt - 1, size(pal_th, 1)) + 1, :);
        case 'evenementielle', ne = ne + 1; coul = pal_ev(mod(ne - 1, size(pal_ev, 1)) + 1, :);
        case 'telemetre',      nd = nd + 1; coul = pal_tel(mod(nd - 1, size(pal_tel, 1)) + 1, :);
        otherwise,     nc = nc + 1; coul = pal_cam(mod(nc - 1, size(pal_cam, 1)) + 1, :);
    end
    if isfield(s, 'az_lim')
        al = s.az_lim; el = s.el_lim;
    else
        al = [-1 1] * s.fov_h / 2; el = [-1 1] * s.fov_v / 2;
    end
    yaw = rad2deg(m.yaw); pitch = rad2deg(m.pitch);
    cap(k) = struct('cle', m.sensor, 's', s, 'court', courts{k}, 'genre', g, 'O', P0 + m.r(:).', ...
        'R', rotz_(yaw) * roty_(-pitch), 'couleur', coul, 'az_lim', al, 'el_lim', el, ...
        'tour', al(2) - al(1) >= 2*pi - 1e-6, 'yaw', yaw, 'pitch', pitch);
end

% --- Simulation : LiDAR par lancer de rayons, radar et caméra au niveau objet ---------------
classe_cat = [1 1 1 1 3 1 2 2 6 2];     % classes de la scène -> classes du catalogue
%            sol tronc feuil. branche câble béton grue échaf. engin poteau
res = cell(1, n);
for k = 1:n
    c = cap(k);
    if strcmp(c.genre, 'lidar')
        L = lidar_sim(c.cle, c.s, opt.max_rayons);
        pose.position = c.O;
        pose.orientation = [0 -c.pitch c.yaw];
        [pts, info] = simuler_lidar(L, pose, sc, 'Portee', 'reflectivite');
        P = reshape(pts, [], 3);
        cl = info.classe(:);
        ok = isfinite(cl);
        res{k} = struct('P', P(ok, :), 'classe', cl(ok), 'allege', L.allege);
    else
        [Pe, Ce] = points_proches(sc, c.O);
        v = (Pe - c.O) * c.R;
        a = atan2(v(:, 2), v(:, 1));
        e = atan2(v(:, 3), hypot(v(:, 1), v(:, 2)));
        dist = sqrt(sum(v .^ 2, 2));
        rc = c.s.range(classe_cat(Ce));
        vu = dans_champ(a, e, c) & dist <= rc(:) & dist > 1 & Ce(:) ~= 1;
        Pe = Pe(vu, :); Ce = Ce(vu);
        [~, iu] = unique(round(Pe / 1.5), 'rows', 'stable');
        res{k} = struct('P', Pe(iu, :), 'classe', Ce(iu), 'allege', 1);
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
tracer_scene(ax, sc);
for k = 1:n
    tracer_cone(ax, cap(k), lim, min(opt.long_cone, cap(k).s.range(3)));   % pas plus loin que la portée sur une ligne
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
function L = lidar_sim(cle, s, max_rayons)
% Paramètres de simuler_lidar (lidar_study) à partir d'une entrée du catalogue
L.id = cle;
if isfield(s, 'az_lim_deg')
    sim.AzimuthLimits = s.az_lim_deg;
    sim.ElevationLimits = s.el_lim_deg;
    sim.AzimuthResolution = s.res_az_deg;
    sim.ElevationResolution = s.res_el_deg;
    sim.NbLignes = s.n_lines;
    sim.MaxRange = s.range_max;
    sim.MaxRange10 = s.range10;
    sim.MinRange = s.range_min;
    sim.RangeAccuracy = s.sigma_range;
else
    % LiDAR générique (Livox) : grille uniforme déduite du débit de points
    fh = rad2deg(s.fov_h); fv = rad2deg(s.fov_v);
    pas = sqrt(fh * fv / (s.points_per_s / s.rate));
    sim.AzimuthLimits = [-fh/2 fh/2];
    sim.ElevationLimits = [-fv/2 fv/2];
    sim.AzimuthResolution = pas;
    sim.ElevationResolution = pas;
    sim.NbLignes = NaN;
    sim.MaxRange = max(s.range);
    sim.MaxRange10 = s.range(3);          % classe ligne : réflectivité 10 %
    sim.MinRange = 0.1;
    sim.RangeAccuracy = s.sigma_r(1);
end
sim.UpdateRate = s.rate;
% nombre de rayons d'une trame, allégé au-delà de max_rayons (affichage seulement)
nAz = max(1, round(diff(sim.AzimuthLimits) / sim.AzimuthResolution));
if isfinite(sim.NbLignes) && sim.NbLignes >= 2
    nEl = sim.NbLignes;
else
    nEl = max(2, round(diff(sim.ElevationLimits) / sim.ElevationResolution) + 1);
end
L.allege = max(1, sqrt(nAz * nEl / max_rayons));
if L.allege > 1
    sim.AzimuthResolution = sim.AzimuthResolution * L.allege;
    if isfinite(sim.NbLignes) && sim.NbLignes >= 2
        sim.NbLignes = max(2, round(sim.NbLignes / L.allege));
    else
        sim.ElevationResolution = sim.ElevationResolution * L.allege;
    end
end
L.sim = sim;
end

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

function tracer_cone(ax, c, lim, Lmax)
% Champ de vue tronqué à Lmax et aux limites de la scène, sol compris
if c.tour
    az = linspace(-pi, pi, 73);
    el = linspace(c.el_lim(1), c.el_lim(2), 13);
    [AZ, EL] = meshgrid(az, el);
    d = [cos(EL(:)) .* cos(AZ(:)), cos(EL(:)) .* sin(AZ(:)), sin(EL(:))] * c.R.';
    t = min(sortie_boite(c.O, d, lim), Lmax);
    E = c.O + t .* d;
    X = reshape(E(:, 1), size(AZ)); Y = reshape(E(:, 2), size(AZ)); Z = reshape(E(:, 3), size(AZ));
    surf(ax, X, Y, Z, 'FaceColor', c.couleur, 'FaceAlpha', 0.07, 'EdgeColor', 'none', ...
        'HandleVisibility', 'off');
    plot3(ax, X(1, :), Y(1, :), Z(1, :), '-', 'Color', c.couleur, 'LineWidth', 1.4, 'HandleVisibility', 'off');
    if c.el_lim(2) < pi/2 - 1e-3
        plot3(ax, X(end, :), Y(end, :), Z(end, :), '-', 'Color', c.couleur, 'LineWidth', 1.4, ...
            'HandleVisibility', 'off');
    end
    for j = 1:18:numel(az)
        plot3(ax, [c.O(1) X(1, j)], [c.O(2) Y(1, j)], [c.O(3) Z(1, j)], '-', 'Color', c.couleur, ...
            'LineWidth', 1.0, 'HandleVisibility', 'off');
    end
    champ = sprintf('%.0f° × %.0f°, axe %s°, ligne à %.0f m', 360, rad2deg(diff(c.el_lim)), ...
        signe(c.pitch + 90), c.s.range(3));
else
    nb = 40;
    a1 = c.az_lim(1); a2 = c.az_lim(2); e1 = c.el_lim(1); e2 = c.el_lim(2);
    bord = [linspace(a1, a2, nb).' e2 + zeros(nb, 1);
            a2 + zeros(nb, 1) linspace(e2, e1, nb).';
            linspace(a2, a1, nb).' e1 + zeros(nb, 1);
            a1 + zeros(nb, 1) linspace(e1, e2, nb).'];
    d = [cos(bord(:, 2)) .* cos(bord(:, 1)), cos(bord(:, 2)) .* sin(bord(:, 1)), sin(bord(:, 2))];
    d = d * c.R.';
    t = min(sortie_boite(c.O, d, lim), Lmax);
    E = c.O + t .* d;
    V = [c.O; E];
    mE = size(E, 1);
    F = [ones(mE - 1, 1), (2:mE).', (3:mE + 1).'];
    patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', c.couleur, 'FaceAlpha', 0.07, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
    plot3(ax, E([1:end 1], 1), E([1:end 1], 2), E([1:end 1], 3), '-', 'Color', c.couleur, ...
        'LineWidth', 1.4, 'HandleVisibility', 'off');
    for j = [1 nb 2 * nb 3 * nb]
        plot3(ax, [c.O(1) E(j, 1)], [c.O(2) E(j, 2)], [c.O(3) E(j, 3)], '-', 'Color', c.couleur, ...
            'LineWidth', 1.1, 'HandleVisibility', 'off');
    end
    champ = sprintf('%s° × %s°, site %s°, ligne à %.0f m', deg_txt(rad2deg(a2 - a1)), deg_txt(rad2deg(e2 - e1)), ...
        signe(c.pitch), c.s.range(3));
end
plot3(ax, NaN, NaN, NaN, '-', 'Color', c.couleur, 'LineWidth', 3, ...
    'DisplayName', sprintf('Champ %s : %s', c.court, champ));
end

function tracer_scene(ax, sc)
% Géométrie de la scène en gris clair (repère visuel ; les points montrent ce qui est vu)
gris = [0.80 0.80 0.80];
B = sc.boites;
fb = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
for k = 1:size(B, 1)
    b = B(k, :);
    V = [b(1) b(3) b(5); b(2) b(3) b(5); b(2) b(4) b(5); b(1) b(4) b(5);
         b(1) b(3) b(6); b(2) b(3) b(6); b(2) b(4) b(6); b(1) b(4) b(6)];
    patch(ax, 'Vertices', V, 'Faces', fb, 'FaceColor', gris, 'FaceAlpha', 0.18, ...
        'EdgeColor', gris * 0.92, 'EdgeAlpha', 0.5, 'HandleVisibility', 'off');
end
Cy = sc.cylindres;
if ~isempty(Cy)
    fins = Cy(:, 7) < 0.1;
    if any(fins)
        X = [Cy(fins, 1) Cy(fins, 4) nan(nnz(fins), 1)].';
        Y = [Cy(fins, 2) Cy(fins, 5) nan(nnz(fins), 1)].';
        Z = [Cy(fins, 3) Cy(fins, 6) nan(nnz(fins), 1)].';
        plot3(ax, X(:), Y(:), Z(:), '-', 'Color', gris * 0.9, 'LineWidth', 0.6, 'HandleVisibility', 'off');
    end
    [xc, yc, zc] = cylinder(1, 12);
    for k = find(~fins).'
        a = Cy(k, 1:3); b = Cy(k, 4:6); r = Cy(k, 7);
        w = b - a; h = norm(w); w = w / h;
        u = cross(w, [0 0 1]);
        if norm(u) < 1e-6, u = [1 0 0]; end
        u = u / norm(u); v = cross(w, u);
        X = a(1) + r * (u(1) * xc + v(1) * yc) + h * w(1) * zc;
        Y = a(2) + r * (u(2) * xc + v(2) * yc) + h * w(2) * zc;
        Z = a(3) + r * (u(3) * xc + v(3) * yc) + h * w(3) * zc;
        surf(ax, X, Y, Z, 'FaceColor', gris, 'FaceAlpha', 0.35, 'EdgeColor', 'none', ...
            'HandleVisibility', 'off');
    end
end
E = sc.ellipsoides;
[xe, ye, ze] = sphere(16);
for k = 1:size(E, 1)
    e = E(k, :);
    surf(ax, e(1) + e(4) * xe, e(2) + e(5) * ye, e(3) + e(6) * ze, 'FaceColor', gris, ...
        'FaceAlpha', 0.12, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end

function [P, C] = points_proches(sc, o)
% Point de chaque élément de la scène le plus proche de o (boîtes, cylindres, ellipsoïdes)
P = zeros(0, 3); C = zeros(0, 1);
B = sc.boites;
if ~isempty(B)
    Q = [min(max(o(1), B(:, 1)), B(:, 2)), min(max(o(2), B(:, 3)), B(:, 4)), ...
         min(max(o(3), B(:, 5)), B(:, 6))];
    P = [P; Q]; C = [C; sc.boites_classe(:)];
end
Cy = sc.cylindres;
if ~isempty(Cy)
    a = Cy(:, 1:3); b = Cy(:, 4:6); ab = b - a;
    u = sum((o - a) .* ab, 2) ./ max(sum(ab .^ 2, 2), eps);
    u = min(max(u, 0), 1);
    P = [P; a + u .* ab]; C = [C; sc.cylindres_classe(:)];
end
E = sc.ellipsoides;
if ~isempty(E)
    ctr = E(:, 1:3); ax3 = E(:, 4:6);
    w = (o - ctr) ./ ax3;
    w = w ./ sqrt(sum(w .^ 2, 2));
    P = [P; ctr + w .* ax3]; C = [C; sc.ellipsoides_classe(:)];
end
end

function t = sortie_boite(o, d, lim)
t = inf(size(d, 1), 1);
for k = 1:3
    lo = lim(2 * k - 1); hi = lim(2 * k);
    dk = d(:, k);
    tk = inf(size(dk));
    tk(dk > 0) = (hi - o(k)) ./ dk(dk > 0);
    tk(dk < 0) = (lo - o(k)) ./ dk(dk < 0);
    t = min(t, tk);
end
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

function R = roty_(a)
R = [cosd(a) 0 sind(a); 0 1 0; -sind(a) 0 cosd(a)];
end

function R = rotz_(a)
R = [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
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

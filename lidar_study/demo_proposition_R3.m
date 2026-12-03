%% DEMO_PROPOSITION_R3
% Visuel 3D de l'architecture proposée R3 : radar ARS 548 + 2 LiDAR EMX empilés
% (+6° / -6°), montés sur le plateau de la charge, dans une scène de l'étude 3D
% (chantier BTP par défaut : ligne électrique, grue, bâtiment ; ou forêt).
% MATLAB pur, sans toolbox. Réutilise charger_capteurs, simuler_lidar, scene_btp.
%
% Produit dans figures_drone :
%   proposition_R3_3d.png      vue 3D : cônes des 3 capteurs, points vus par chaque
%                              LiDAR, échos radar
%   proposition_R3_cote.png    vue de côté : site couvert par chaque capteur
%   proposition_R3.mat         nuages simulés (réutilisés si reutiliser = true)
%
% Montage (repris de sensor_architecture('R3'), repère plateau x avant, z haut) :
%   EMX haut  : r = [0.60 0  0.05] m, site +6°   -> champ 120° x 20°, de -4° à +16°
%   EMX bas   : r = [0.60 0 -0.15] m, site -6°   -> champ 120° x 20°, de -16° à +4°
%   ARS 548   : r = [0.50 0 -0.30] m, site -5°   -> champ 100° x 28°, de -19° à +9°
%
% Échos radar : illustration au niveau objet, comme sensor_model_objet : un écho par
% élément de la scène (point le plus proche) s'il est dans le champ et à portée pour sa
% classe, R = 300 m x (SER / 10 m²)^(1/4) (ligne 95 m, arbre / mât 239 m, engin 300 m).
% Pas de masquage, pas de fausses alarmes ; le sol n'est pas tracé.

% --- Réglages ---------------------------------------------------------------
nom_scene   = 'btp';        % 'btp' ou 'foret'
reutiliser  = true;         % reprend proposition_R3.mat s'il existe (même scène)
exporter    = true;
portee      = 'reflectivite';
long_cone   = 55;           % longueur des cônes tracés [m] (portée réelle : EMX 200 m, ARS 548 95 m sur une ligne)
rng(1);

ici = fileparts(mfilename('fullpath'));
if isempty(ici), ici = pwd; end
dossier = fullfile(ici, 'figures_drone');
if ~isfolder(dossier), mkdir(dossier); end
fmat = fullfile(dossier, 'proposition_R3.mat');

switch nom_scene
    case 'btp',   sc = scene_btp();
    otherwise,    sc = scene_foret();
end
alt = sc.altitude;
P0  = [0 0 alt];

% Montage R3
clear cap
cap(1) = struct('nom', 'LiDAR EMX haut', 'court', 'EMX haut', 'r', [0.60 0  0.05], 'site', 6, ...
    'az', [-60 60], 'el', [-10 10], 'couleur', [0.13 0.40 0.86]);
cap(2) = struct('nom', 'LiDAR EMX bas', 'court', 'EMX bas', 'r', [0.60 0 -0.15], 'site', -6, ...
    'az', [-60 60], 'el', [-10 10], 'couleur', [0.58 0.22 0.74]);
cap(3) = struct('nom', 'Radar ARS 548', 'court', 'ARS 548', 'r', [0.50 0 -0.30], 'site', -5, ...
    'az', [-50 50], 'el', [-14 14], 'couleur', [0.93 0.45 0.05]);
for i = 1:3
    cap(i).O = P0 + cap(i).r;
    cap(i).R = rotz_(0) * roty_(-cap(i).site) * rotx_(0);   % tangage > 0 = vers le bas
end

% --- Simulation des deux LiDAR ------------------------------------------------
charge = false;
if reutiliser && isfile(fmat)
    S = load(fmat);
    charge = isfield(S, 'nom_scene') && strcmp(S.nom_scene, nom_scene);
end
if charge
    nuages = S.nuages;
    fprintf('Nuages repris de %s\n', fmat);
else
    lidars = charger_capteurs();
    L = lidars(strcmp({lidars.id}, 'RS_EMX'));
    nuages = cell(1, 2);
    for i = 1:2
        pose.position = cap(i).O;
        pose.orientation = [0 -cap(i).site 0];
        [pts, info] = simuler_lidar(L, pose, sc, 'Portee', portee);
        P = reshape(pts, [], 3);
        cl = info.classe(:);
        ok = isfinite(cl);
        nuages{i} = struct('P', P(ok, :), 'classe', cl(ok));
        fprintf('%s : %d points\n', cap(i).nom, nnz(ok));
    end
    save(fmat, 'nuages', 'nom_scene');
end

% --- Échos radar (niveau objet) ---------------------------------------------
SER_classe = [4 4 4 4 0.1 10 4 4 10 4];   % sol, tronc, feuillage, branche, câble, béton,
                                          % grue, échafaudage, engin, poteau  [m²]
Rclasse = 300 * (SER_classe / 10) .^ 0.25;
[Pe, Ce] = points_proches(sc, cap(3).O);
v = (Pe - cap(3).O) * cap(3).R;                 % repère radar
az = atan2d(v(:, 2), v(:, 1));
el = atan2d(v(:, 3), hypot(v(:, 1), v(:, 2)));
dist = sqrt(sum(v .^ 2, 2));
vu = abs(az) <= 50 & abs(el) <= 14 & dist <= Rclasse(Ce).' & dist > 1;
Pe = Pe(vu, :);  Ce = Ce(vu);
[~, iu] = unique(round(Pe / 1.5), 'rows', 'stable');   % 1 écho par case de 1,5 m
Pe = Pe(iu, :);  Ce = Ce(iu);
fprintf('Échos radar : %d (dont %d sur les câbles)\n', size(Pe, 1), nnz(Ce == 5));

% --- Figure 3D ----------------------------------------------------------------
lim = [-12 135 -50 50 0 52];
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [20 20 1250 660]);
clair(fig);
ax = axes(fig, 'Position', [0.03 0.05 0.96 0.94]);
hold(ax, 'on');
patch(ax, lim([1 2 2 1]), lim([3 3 4 4]), zeros(1, 4), [0.94 0.93 0.90], ...
    'EdgeColor', 'none', 'FaceAlpha', 0.7, 'HandleVisibility', 'off');
tracer_scene(ax, sc);                          % géométrie de la scène, en gris clair
% cônes
for i = [3 2 1]
    tracer_cone(ax, cap(i), lim, long_cone);
end
% points LiDAR
for i = 1:2
    N = nuages{i};
    c = cap(i).couleur;
    sol = N.classe == 1;
    Ps = N.P(sol, :);
    if size(Ps, 1) > 30000, Ps = Ps(randperm(size(Ps, 1), 30000), :); end
    if ~isempty(Ps)
        scatter3(ax, Ps(:, 1), Ps(:, 2), Ps(:, 3), 0.6, 0.45 * c + 0.55, 'filled', ...
            'HandleVisibility', 'off');
    end
    Po = N.P(~sol & N.classe ~= 5, :);
    if size(Po, 1) > 120000, Po = Po(randperm(size(Po, 1), 120000), :); end
    scatter3(ax, Po(:, 1), Po(:, 2), Po(:, 3), 1.6, c, 'filled', ...
        'DisplayName', sprintf('Vu par le %s', cap(i).court));
end
Pc = [nuages{1}.P(nuages{1}.classe == 5, :); nuages{2}.P(nuages{2}.classe == 5, :)];
scatter3(ax, Pc(:, 1), Pc(:, 2), Pc(:, 3), 5, [0.85 0.05 0.05], 'filled', ...
    'DisplayName', 'Câbles vus par les LiDAR');
scatter3(ax, Pe(:, 1), Pe(:, 2), Pe(:, 3), 20, cap(3).couleur, 'd', 'filled', ...
    'MarkerEdgeColor', [0.45 0.2 0], 'LineWidth', 0.5, 'DisplayName', 'Échos radar ARS 548');
plot3(ax, P0(1), P0(2), P0(3), 'p', 'MarkerSize', 15, 'MarkerFaceColor', [1 0.88 0], ...
    'MarkerEdgeColor', 'k', 'DisplayName', sprintf('Charge + capteurs (%g m)', alt));
% repères de la scène
if strcmp(nom_scene, 'btp')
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
lg = legend(ax, 'Location', 'northeast', 'FontSize', 15, 'Color', 'w', 'TextColor', 'k', ...
    'EdgeColor', [0.75 0.75 0.75]);
lg.ItemTokenSize = [14 14];
hold(ax, 'off');
if exporter
    exportgraphics(fig, fullfile(dossier, 'proposition_R3_3d.png'), 'Resolution', 200);
end
close(fig);

% --- Vue de côté (site couvert) -------------------------------------------------
fig = figure('Visible', 'off', 'Color', 'w', 'Position', [20 20 860 400]);
clair(fig);
ax = axes(fig, 'Position', [0.075 0.15 0.91 0.83]);
hold(ax, 'on');
xl = [-3 130];  zl = [0 48];  zsol = -4;
patch(ax, [xl(1) xl(2) xl(2) xl(1)], [zsol zsol 0 0], [0.88 0.85 0.79], 'EdgeColor', 'none', ...
    'HandleVisibility', 'off');
for i = [3 1 2]
    o = cap(i).O([1 3]);
    s1 = cap(i).site + cap(i).el(1);  s2 = cap(i).site + cap(i).el(2);
    a = linspace(s1, s2, 60);
    pts = zeros(numel(a), 2);
    for k = 1:numel(a)
        pts(k, :) = o + longueur_2d(o, a(k), xl, zl) * [cosd(a(k)) sind(a(k))];
    end
    patch(ax, [o(1); pts(:, 1)], [o(2); pts(:, 2)], cap(i).couleur, 'FaceAlpha', 0.10, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
    for s = [s1 s2]
        Lr = longueur_2d(o, s, xl, zl);
        plot(ax, o(1) + [0 Lr * cosd(s)], o(2) + [0 Lr * sind(s)], '-', 'Color', cap(i).couleur, ...
            'LineWidth', 1.8, 'HandleVisibility', 'off');
    end
end
for i = 1:2
    N = nuages{i};
    m = abs(N.P(:, 2)) < 12;                   % tranche centrale |y| < 12 m
    Pm = N.P(m, :);  cm = N.classe(m);
    sol = cm == 1;
    scatter(ax, Pm(sol, 1), Pm(sol, 3), 2, 0.45 * cap(i).couleur + 0.55, 'filled', ...
        'HandleVisibility', 'off');
    scatter(ax, Pm(~sol, 1), Pm(~sol, 3), 3, cap(i).couleur, 'filled', 'HandleVisibility', 'off');
end
me = abs(Pe(:, 2)) < 12;
scatter(ax, Pe(me, 1), Pe(me, 3), 26, cap(3).couleur, 'd', 'filled', 'MarkerEdgeColor', [0.45 0.2 0], ...
    'HandleVisibility', 'off');
plot(ax, xl, [alt alt], ':', 'Color', [0.35 0.35 0.35], 'LineWidth', 1, 'HandleVisibility', 'off');
% étiquettes directes
fs = 16;
lib = @(i) sprintf('%s : %s° à %s°', cap(i).court, signe(cap(i).site + cap(i).el(1)), ...
    signe(cap(i).site + cap(i).el(2)));
s = cap(1).site + cap(1).el(2);
text(ax, 52, cap(1).O(3) + 52 * tand(s) + 1.2, lib(1), 'FontSize', fs, 'FontWeight', 'bold', ...
    'Color', cap(1).couleur * 0.85, 'Rotation', s, 'HorizontalAlignment', 'center', ...
    'VerticalAlignment', 'bottom');
s = cap(3).site + cap(3).el(2);
text(ax, 100, cap(3).O(3) + 100 * tand(s) + 0.8, lib(3), 'FontSize', fs, 'FontWeight', 'bold', ...
    'Color', cap(3).couleur * 0.85, 'Rotation', s, 'HorizontalAlignment', 'center', ...
    'VerticalAlignment', 'bottom');
s = cap(2).site + cap(2).el(1);
text(ax, 41, cap(2).O(3) + 41 * tand(s) + 0.6, lib(2), 'FontSize', fs, 'FontWeight', 'bold', ...
    'Color', cap(2).couleur * 0.85, 'Rotation', s, 'HorizontalAlignment', 'center', ...
    'VerticalAlignment', 'bottom');
text(ax, 66, alt, '2 LiDAR de −4° à +4° : 20 Hz', 'FontSize', fs - 1, 'FontWeight', 'bold', ...
    'Color', [0.3 0.12 0.4], 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
    'BackgroundColor', [1 1 1], 'Margin', 1);
text(ax, 129, alt + 0.8, 'altitude de vol', 'FontSize', fs - 3, 'Color', [0.3 0.3 0.3], ...
    'HorizontalAlignment', 'right', 'VerticalAlignment', 'bottom');
cotes = {'left', 'right'};
for j = 1:2
    i = j + 1;                                % 2 = EMX bas, 3 = radar
    s1 = cap(i).site + cap(i).el(1);
    xs = cap(i).O(1) + cap(i).O(3) / tand(-s1);
    dx = 1.0 * (1 - 2 * (j == 2));
    plot(ax, xs, 0, 'v', 'MarkerSize', 8, 'MarkerFaceColor', cap(i).couleur, ...
        'MarkerEdgeColor', 'none', 'HandleVisibility', 'off');
    text(ax, xs + dx, zsol / 2, sprintf('sol à %.0f m', xs), 'FontSize', fs - 3, ...
        'Color', cap(i).couleur * 0.75, 'HorizontalAlignment', cotes{j}, ...
        'VerticalAlignment', 'middle', 'FontWeight', 'bold');
end
plot(ax, P0(1), P0(3), 'p', 'MarkerSize', 16, 'MarkerFaceColor', [1 0.88 0], ...
    'MarkerEdgeColor', 'k', 'HandleVisibility', 'off');
axis(ax, [xl zsol zl(2)]);
set(ax, 'DataAspectRatio', [1 1 1], 'FontSize', fs - 3, 'Color', 'w', 'Layer', 'top', ...
    'XColor', [0.3 0.3 0.3], 'YColor', [0.3 0.3 0.3], 'XTick', 0:20:120, 'YTick', 0:10:40);
grid(ax, 'on'); box(ax, 'on');
xlabel(ax, 'x, sens de vol [m]'); ylabel(ax, 'z [m]');
hold(ax, 'off');
if exporter
    exportgraphics(fig, fullfile(dossier, 'proposition_R3_cote.png'), 'Resolution', 200);
    fprintf('Figures enregistrées dans %s\n', dossier);
end
close(fig);

% =============================================================================
function tracer_cone(ax, c, lim, Lmax)
% Cône de vue (pyramide) tronqué à Lmax et aux limites de la scène, sol compris.
n = 40;
a1 = c.az(1); a2 = c.az(2); e1 = c.el(1); e2 = c.el(2);
bord = [linspace(a1, a2, n).' e2 + zeros(n, 1);       % haut
        a2 + zeros(n, 1) linspace(e2, e1, n).';       % côté
        linspace(a2, a1, n).' e1 + zeros(n, 1);       % bas
        a1 + zeros(n, 1) linspace(e1, e2, n).'];      % côté
d = [cosd(bord(:, 2)) .* cosd(bord(:, 1)), cosd(bord(:, 2)) .* sind(bord(:, 1)), sind(bord(:, 2))];
d = d * c.R.';
t = min(sortie_boite(c.O, d, lim), Lmax);
E = c.O + t .* d;
V = [c.O; E];
m = size(E, 1);
F = [ones(m - 1, 1), (2:m).', (3:m + 1).'];
patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', c.couleur, 'FaceAlpha', 0.07, ...
    'EdgeColor', 'none', 'HandleVisibility', 'off');
plot3(ax, E([1:end 1], 1), E([1:end 1], 2), E([1:end 1], 3), '-', 'Color', c.couleur, ...
    'LineWidth', 1.4, 'HandleVisibility', 'off');
coins = [1 n 2 * n 3 * n];
for k = coins
    plot3(ax, [c.O(1) E(k, 1)], [c.O(2) E(k, 2)], [c.O(3) E(k, 3)], '-', 'Color', c.couleur, ...
        'LineWidth', 1.1, 'HandleVisibility', 'off');
end
plot3(ax, NaN, NaN, NaN, '-', 'Color', c.couleur, 'LineWidth', 3, ...
    'DisplayName', sprintf('Cône %s : %g° × %g°, site %s°', c.court, diff(c.az), diff(c.el), signe(c.site)));
end

function tracer_scene(ax, sc)
% Géométrie de la scène en gris clair (repère visuel ; les points montrent ce qui est vu).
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
fins = Cy(:, 7) < 0.1;
if any(fins)
    X = [Cy(fins, 1) Cy(fins, 4) nan(nnz(fins), 1)].';
    Y = [Cy(fins, 2) Cy(fins, 5) nan(nnz(fins), 1)].';
    Z = [Cy(fins, 3) Cy(fins, 6) nan(nnz(fins), 1)].';
    plot3(ax, X(:), Y(:), Z(:), '-', 'Color', gris * 0.9, 'LineWidth', 0.6, 'HandleVisibility', 'off');
end
[xc, yc, zc] = cylinder(1, 12);
for k = find(~fins).'
    a = Cy(k, 1:3);  b = Cy(k, 4:6);  r = Cy(k, 7);
    w = b - a;  h = norm(w);  w = w / h;
    u = cross(w, [0 0 1]);
    if norm(u) < 1e-6, u = [1 0 0]; end
    u = u / norm(u);  v = cross(w, u);
    X = a(1) + r * (u(1) * xc + v(1) * yc) + h * w(1) * zc;
    Y = a(2) + r * (u(2) * xc + v(2) * yc) + h * w(2) * zc;
    Z = a(3) + r * (u(3) * xc + v(3) * yc) + h * w(3) * zc;
    surf(ax, X, Y, Z, 'FaceColor', gris, 'FaceAlpha', 0.35, 'EdgeColor', 'none', ...
        'HandleVisibility', 'off');
end
E = sc.ellipsoides;
[xe, ye, ze] = sphere(16);
for k = 1:size(E, 1)
    e = E(k, :);
    surf(ax, e(1) + e(4) * xe, e(2) + e(5) * ye, e(3) + e(6) * ze, 'FaceColor', gris, ...
        'FaceAlpha', 0.12, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end

function t = sortie_boite(o, d, lim)
% Distance de sortie de la boîte lim = [xmin xmax ymin ymax zmin zmax] (o à l'intérieur).
t = inf(size(d, 1), 1);
for k = 1:3
    lo = lim(2 * k - 1);  hi = lim(2 * k);
    dk = d(:, k);
    tk = inf(size(dk));
    tk(dk > 0) = (hi - o(k)) ./ dk(dk > 0);
    tk(dk < 0) = (lo - o(k)) ./ dk(dk < 0);
    t = min(t, tk);
end
end

function L = longueur_2d(o, s, xl, zl)
dx = cosd(s);  dz = sind(s);
L = inf;
if dx > 0, L = min(L, (xl(2) - o(1)) / dx); end
if dz > 0, L = min(L, (zl(2) - o(2)) / dz); end
if dz < 0, L = min(L, (zl(1) - o(2)) / dz); end
end

function [P, C] = points_proches(sc, o)
% Point de chaque primitive le plus proche de o (boîtes, cylindres, ellipsoïdes).
P = zeros(0, 3);  C = zeros(0, 1);
B = sc.boites;
if ~isempty(B)
    Q = [min(max(o(1), B(:, 1)), B(:, 2)), min(max(o(2), B(:, 3)), B(:, 4)), ...
         min(max(o(3), B(:, 5)), B(:, 6))];
    P = [P; Q];  C = [C; sc.boites_classe(:)];
end
Cy = sc.cylindres;
if ~isempty(Cy)
    a = Cy(:, 1:3);  b = Cy(:, 4:6);
    ab = b - a;
    u = sum((o - a) .* ab, 2) ./ max(sum(ab .^ 2, 2), eps);
    u = min(max(u, 0), 1);
    P = [P; a + u .* ab];  C = [C; sc.cylindres_classe(:)];
end
E = sc.ellipsoides;
if ~isempty(E)
    ctr = E(:, 1:3);  ax3 = E(:, 4:6);
    w = (o - ctr) ./ ax3;
    w = w ./ sqrt(sum(w .^ 2, 2));
    P = [P; ctr + w .* ax3];  C = [C; sc.ellipsoides_classe(:)];
end
end

function etiquette(ax, p, s)
text(ax, p(1), p(2), p(3), s, 'FontSize', 15, 'Color', [0.15 0.15 0.15], ...
    'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 1], ...
    'Margin', 1, 'EdgeColor', 'none');
end

function s = signe(a)
if a > 0
    s = sprintf('+%g', a);
elseif a < 0
    s = sprintf('−%g', -a);
else
    s = '0';
end
end

function clair(fig)
try
    theme(fig, 'light');
catch
end
end

function R = rotx_(a)
R = [1 0 0; 0 cosd(a) -sind(a); 0 sind(a) cosd(a)];
end

function R = roty_(a)
R = [cosd(a) 0 sind(a); 0 1 0; -sind(a) 0 cosd(a)];
end

function R = rotz_(a)
R = [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
end

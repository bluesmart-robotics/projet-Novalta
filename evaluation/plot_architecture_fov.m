function fig = plot_architecture_fov(archs, fichier)
%PLOT_ARCHITECTURE_FOV  Champs des capteurs d'architectures du plateau : vue de dessus et de profil.
%
%   plot_architecture_fov({'C', 'L1', 'L2', 'L3', 'L4'})
%   plot_architecture_fov(archs, 'evaluation\figures\architectures_lidar.png')   (enregistre)
%
%   Une colonne par architecture :
%     - en haut, vue de dessus (site 0) : secteur de chaque capteur jusqu'à sa portée sur un
%       conducteur de ligne HT (classe « ligne »), enveloppe de collision (cercle) ;
%     - en bas, profil dans l'axe (azimut 0) : site couvert par chaque capteur jusqu'à la même
%       portée, tranche de vol de l'enveloppe (bande grise), repères 30 m et 100 m.
%   Les champs viennent des montages réels (lacet, site) et des limites de champ du catalogue.
if nargin < 1 || isempty(archs), archs = {'C', 'L1', 'L2', 'L3', 'L4'}; end
if ischar(archs), archs = {archs}; end
C = sensor_catalog();
env = collision_envelope(init_platform());
RMAX = 320;                                            % limite des tracés [m]
iL = find(strcmp(C.classes, 'ligne'));
vis = 'on'; if nargin >= 2, vis = 'off'; end
fig = figure('Color', 'w', 'Visible', vis, 'Position', [60 60 330*numel(archs) 760]);
try
    theme(fig, 'light');
catch
end
tl = tiledlayout(fig, 2, numel(archs), 'TileSpacing', 'compact', 'Padding', 'compact');
couleurs = lines(7);
az = deg2rad(-180:0.5:180); el = deg2rad(-60:0.25:60);
for a = 1:numel(archs)
    A = sensor_architecture(archs{a});
    noms = {A.mounts.sensor};
    [uniq, ~, iu] = unique(noms, 'stable');
    % ---------------------------------------------------------- vue de dessus
    ax = nexttile(tl, a); hold(ax, 'on'); axis(ax, 'equal');
    for k = 1:numel(A.mounts)
        s = C.(A.mounts(k).sensor); R = min(s.range(iL), RMAX);
        v = voit_(s, A.mounts(k), az, zeros(size(az)));
        secteurs_(ax, az, v, R, couleurs(iu(k), :));
    end
    th = linspace(0, 2*pi, 100);
    plot(ax, env.R*cos(th), env.R*sin(th), 'k-', 'LineWidth', 1);
    plot(ax, [0 RMAX], [0 0], 'k:');
    xlim(ax, [-RMAX RMAX]*0.75); ylim(ax, [-RMAX RMAX]*0.75);
    title(ax, [{A.name}, cellstr(etiquette_(A.label))], 'FontSize', 9, 'Color', 'k', 'Interpreter', 'none');
    xlabel(ax, 'x avant [m]'); ylabel(ax, 'y gauche [m]');
    set(ax, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'FontSize', 8); grid(ax, 'on');
    h = gobjects(1, numel(uniq));
    for u = 1:numel(uniq)
        h(u) = patch(ax, NaN, NaN, couleurs(u, :), 'FaceAlpha', 0.35, 'EdgeColor', couleurs(u, :));
    end
    lg = strrep(uniq, 'lidar_rs_', 'LiDAR ');
    nb = accumarray(iu(:), 1);
    for u = 1:numel(uniq), if nb(u) > 1, lg{u} = sprintf('%d x %s', nb(u), lg{u}); end, end
    legend(ax, h, lg, 'Location', 'southoutside', 'FontSize', 7, 'Interpreter', 'none', 'Color', 'w', 'TextColor', 'k');
    % ---------------------------------------------------------- profil dans l'axe
    ax2 = nexttile(tl, numel(archs) + a); hold(ax2, 'on');
    patch(ax2, [0 RMAX RMAX 0], [env.dz_bas env.dz_bas env.dz_haut env.dz_haut], [0.6 0.6 0.6], ...
        'FaceAlpha', 0.35, 'EdgeColor', 'none');
    for k = 1:numel(A.mounts)
        s = C.(A.mounts(k).sensor); R = min(s.range(iL), RMAX);
        v = voit_(s, A.mounts(k), zeros(size(el)), el);
        if ~any(v), continue, end
        z0 = A.mounts(k).r(3);
        secteurs_profil_(ax2, el, v, R, z0, couleurs(iu(k), :));
    end
    xline(ax2, 30, '--', 'Color', [0.8 0.1 0.1]); xline(ax2, 100, '--', 'Color', [0.1 0.5 0.1]);
    xlim(ax2, [0 RMAX]); ylim(ax2, [-60 60]);
    xlabel(ax2, 'distance devant [m]'); ylabel(ax2, 'hauteur / plateau [m]');
    title(ax2, 'Profil (azimut 0), portée sur conducteur', 'FontSize', 8, 'Color', 'k');
    set(ax2, 'Color', 'w', 'XColor', 'k', 'YColor', 'k', 'FontSize', 8); grid(ax2, 'on');
end
title(tl, ['Champs des capteurs sur le plateau (portée tracée : conducteur de ligne HT, ' ...
    'réflectivité 0,10) ; gris : enveloppe / tranche de vol ; tirets : 30 m et 100 m'], 'FontSize', 9);
if nargin >= 2
    exportgraphics(fig, fichier, 'Resolution', 150);
end
end

% -----------------------------------------------------------------------------------
function v = voit_(s, m, az, el)
Rm = [cos(m.yaw) -sin(m.yaw) 0; sin(m.yaw) cos(m.yaw) 0; 0 0 1]* ...
     [cos(-m.pitch) 0 sin(-m.pitch); 0 1 0; -sin(-m.pitch) 0 cos(-m.pitch)];
V = Rm.'*[cos(el).*cos(az); cos(el).*sin(az); sin(el)];
a = atan2(V(2, :), V(1, :)); e = atan2(V(3, :), hypot(V(1, :), V(2, :)));
if isfield(s, 'az_lim'), al = s.az_lim; elim = s.el_lim; else, al = [-1 1]*s.fov_h/2; elim = [-1 1]*s.fov_v/2; end
if al(2) - al(1) >= 2*pi - 1e-6, vaz = true(size(a)); else, vaz = a >= al(1) - 1e-9 & a <= al(2) + 1e-9; end
v = vaz & e >= elim(1) - 1e-9 & e <= elim(2) + 1e-9;
end

function secteurs_(ax, az, v, R, c)
% Secteurs contigus de v (azimut, circulaire) dessinés jusqu'au rayon R
if all(v)
    patch(ax, R*cos(az), R*sin(az), c, 'FaceAlpha', 0.25, 'EdgeColor', c); return
end
d = diff([0 v 0]); i1 = find(d == 1); i2 = find(d == -1) - 1;
for q = 1:numel(i1)
    t = az(i1(q):i2(q));
    patch(ax, [0 R*cos(t) 0], [0 R*sin(t) 0], c, 'FaceAlpha', 0.25, 'EdgeColor', c);
end
end

function secteurs_profil_(ax, el, v, R, z0, c)
d = diff([0 v 0]); i1 = find(d == 1); i2 = find(d == -1) - 1;
for q = 1:numel(i1)
    t = el(i1(q):i2(q));
    patch(ax, [0 R*cos(t) 0], z0 + [0 R*sin(t) 0], c, 'FaceAlpha', 0.25, 'EdgeColor', c);
end
end

function t = etiquette_(label)
% Libellé court (après le tiret), sur deux lignes si besoin
p = strfind(label, ' - ');
if ~isempty(p), t = label(p(1) + 3:end); else, t = label; end
if numel(t) > 40
    e = strfind(t, ' '); [~, q] = min(abs(e - numel(t)/2));
    t = {t(1:e(q) - 1), t(e(q) + 1:end)};
end
end

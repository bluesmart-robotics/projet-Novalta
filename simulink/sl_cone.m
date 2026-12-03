function h = sl_cone(ax, c, lim, Lmax, legende, alpha)
%SL_CONE  Trace le champ de vue d'un capteur (cône tronqué à Lmax et aux limites de la scène).
%
%   h = sl_cone(ax, c, lim, Lmax)                 c : un élément de sl_capteurs_3d
%   h = sl_cone(ax, c, lim, Lmax, legende, alpha)
%   lim     : [xmin xmax ymin ymax zmin zmax] (le sol z = zmin arrête le cône)
%   legende : ajoute une entrée de légende « Champ <capteur> : … » (true par défaut)
%   alpha   : transparence de la surface (0,07 par défaut)
%   h       : objets graphiques créés (à supprimer pour redessiner le cône ailleurs)

if nargin < 5 || isempty(legende), legende = true; end
if nargin < 6 || isempty(alpha), alpha = 0.07; end
h = gobjects(0);
if c.tour
    az = linspace(-pi, pi, 73);
    el = linspace(c.el_lim(1), c.el_lim(2), 13);
    [AZ, EL] = meshgrid(az, el);
    d = [cos(EL(:)) .* cos(AZ(:)), cos(EL(:)) .* sin(AZ(:)), sin(EL(:))] * c.R.';
    t = min(sortie_boite(c.O, d, lim), Lmax);
    E = c.O + t .* d;
    X = reshape(E(:, 1), size(AZ)); Y = reshape(E(:, 2), size(AZ)); Z = reshape(E(:, 3), size(AZ));
    h(end+1) = surf(ax, X, Y, Z, 'FaceColor', c.couleur, 'FaceAlpha', alpha, 'EdgeColor', 'none', ...
        'HandleVisibility', 'off');
    h(end+1) = plot3(ax, X(1, :), Y(1, :), Z(1, :), '-', 'Color', c.couleur, 'LineWidth', 1.4, ...
        'HandleVisibility', 'off');
    if c.el_lim(2) < pi/2 - 1e-3
        h(end+1) = plot3(ax, X(end, :), Y(end, :), Z(end, :), '-', 'Color', c.couleur, 'LineWidth', 1.4, ...
            'HandleVisibility', 'off');
    end
    for j = 1:18:numel(az)
        h(end+1) = plot3(ax, [c.O(1) X(1, j)], [c.O(2) Y(1, j)], [c.O(3) Z(1, j)], '-', ...
            'Color', c.couleur, 'LineWidth', 1.0, 'HandleVisibility', 'off'); %#ok<AGROW>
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
    h(end+1) = patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', c.couleur, 'FaceAlpha', alpha, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
    h(end+1) = plot3(ax, E([1:end 1], 1), E([1:end 1], 2), E([1:end 1], 3), '-', 'Color', c.couleur, ...
        'LineWidth', 1.4, 'HandleVisibility', 'off');
    for j = [1 nb 2 * nb 3 * nb]
        h(end+1) = plot3(ax, [c.O(1) E(j, 1)], [c.O(2) E(j, 2)], [c.O(3) E(j, 3)], '-', ...
            'Color', c.couleur, 'LineWidth', 1.1, 'HandleVisibility', 'off'); %#ok<AGROW>
    end
    champ = sprintf('%s° × %s°, site %s°, ligne à %.0f m', deg_txt(rad2deg(a2 - a1)), ...
        deg_txt(rad2deg(e2 - e1)), signe(c.pitch), c.s.range(3));
    if isfield(c, 'roll') && c.roll ~= 0
        champ = strrep(champ, ', ligne', sprintf(', roulis %s°, ligne', signe(c.roll)));
    end
end
if isfield(c, 'yaw') && round(c.yaw * 10) ~= 0
    champ = strrep(champ, ', ligne', sprintf(', lacet %s°, ligne', signe(c.yaw)));
end
if legende
    h(end+1) = plot3(ax, NaN, NaN, NaN, '-', 'Color', c.couleur, 'LineWidth', 3, ...
        'DisplayName', sprintf('Champ %s : %s', c.court, champ));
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

function t = deg_txt(x)
if x < 5, t = strrep(sprintf('%.1f', x), '.', ','); else, t = sprintf('%.0f', x); end
end

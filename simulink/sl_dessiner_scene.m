function h = sl_dessiner_scene(ax, sc)
%SL_DESSINER_SCENE  Géométrie d'une scène de l'étude LiDAR en gris clair (boîtes, cylindres,
%   ellipsoïdes) : repère visuel, les points montrent ce qui est vu. h : objets créés.
h = gobjects(0);
gris = [0.80 0.80 0.80];
B = sc.boites;
fb = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
for k = 1:size(B, 1)
    b = B(k, :);
    V = [b(1) b(3) b(5); b(2) b(3) b(5); b(2) b(4) b(5); b(1) b(4) b(5);
         b(1) b(3) b(6); b(2) b(3) b(6); b(2) b(4) b(6); b(1) b(4) b(6)];
    h(end+1) = patch(ax, 'Vertices', V, 'Faces', fb, 'FaceColor', gris, 'FaceAlpha', 0.18, ...
        'EdgeColor', gris * 0.92, 'EdgeAlpha', 0.5, 'HandleVisibility', 'off');
end
Cy = sc.cylindres;
if ~isempty(Cy)
    fins = Cy(:, 7) < 0.1;
    if any(fins)
        X = [Cy(fins, 1) Cy(fins, 4) nan(nnz(fins), 1)].';
        Y = [Cy(fins, 2) Cy(fins, 5) nan(nnz(fins), 1)].';
        Z = [Cy(fins, 3) Cy(fins, 6) nan(nnz(fins), 1)].';
        h(end+1) = plot3(ax, X(:), Y(:), Z(:), '-', 'Color', gris * 0.9, 'LineWidth', 0.6, 'HandleVisibility', 'off');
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
        h(end+1) = surf(ax, X, Y, Z, 'FaceColor', gris, 'FaceAlpha', 0.35, 'EdgeColor', 'none', ...
            'HandleVisibility', 'off');
    end
end
E = sc.ellipsoides;
[xe, ye, ze] = sphere(16);
for k = 1:size(E, 1)
    e = E(k, :);
    h(end+1) = surf(ax, e(1) + e(4) * xe, e(2) + e(5) * ye, e(3) + e(6) * ze, 'FaceColor', gris, ...
        'FaceAlpha', 0.12, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end

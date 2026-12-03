function tracer_nuage(ax, N, scene, varargin)
%TRACER_NUAGE  Affiche en 3D un nuage simulé, coloré par classe d'objet.
%
%   tracer_nuage(ax, N, scene)
%   tracer_nuage(ax, N, scene, 'Legende', true, 'Taille', 2, 'MaxSol', 6e4)
%
%   N     : .P (n x 3, repère monde), .classe (n x 1), .pose (.position)
%   scene : scène (limites, classes)
%   Les obstacles critiques (câbles, troncs, grue…) sont tracés plus gros ;
%   le sol et le feuillage sont sous-échantillonnés pour la lisibilité.

p = inputParser;
addParameter(p, 'Legende', true);
addParameter(p, 'Taille', 2);
addParameter(p, 'TailleCritique', 7);
addParameter(p, 'MaxSol', 6e4);
addParameter(p, 'MaxAutres', 1.5e5);
addParameter(p, 'Vue', [-52 26]);
parse(p, varargin{:});
o = p.Results;

C = scene.classes;
hold(ax, 'on');
lim = scene.limites;
patch(ax, lim([1 2 2 1]), lim([3 3 4 4]), zeros(1, 4), [0.92 0.91 0.87], ...
    'EdgeColor', 'none', 'FaceAlpha', 0.6, 'HandleVisibility', 'off');   % plan du sol (repère)
for c = 1:numel(C)
    m = N.classe == c;
    n = nnz(m);
    if n == 0, continue; end
    Pc = N.P(m, :);
    cap = o.MaxAutres;
    if c == 1, cap = o.MaxSol; end
    if size(Pc, 1) > cap
        Pc = Pc(randperm(size(Pc, 1), round(cap)), :);
    end
    taille = o.Taille;
    if C(c).critique, taille = o.TailleCritique; end
    scatter3(ax, Pc(:, 1), Pc(:, 2), Pc(:, 3), taille, C(c).couleur, 'filled', ...
        'DisplayName', sprintf('%s (%s)', C(c).nom, fmt_milliers(n)));
end
q = N.pose.position;
plot3(ax, q(1), q(2), q(3), 'p', 'MarkerSize', 14, 'MarkerFaceColor', [1 0.9 0], ...
    'MarkerEdgeColor', 'k', 'DisplayName', 'Charge + capteur');
quiver3(ax, q(1), q(2), q(3), 15, 0, 0, 0, 'k', 'LineWidth', 1.5, 'MaxHeadSize', 0.6, ...
    'HandleVisibility', 'off');
axis(ax, lim);
set(ax, 'DataAspectRatio', [1 1 1], 'FontSize', 8, 'Color', 'w', ...
    'XColor', [0.2 0.2 0.2], 'YColor', [0.2 0.2 0.2], 'ZColor', [0.2 0.2 0.2], ...
    'GridColor', [0.55 0.55 0.55]);
view(ax, o.Vue(1), o.Vue(2));
grid(ax, 'on');
box(ax, 'on');
xlabel(ax, 'x [m]');
ylabel(ax, 'y [m]');
zlabel(ax, 'z [m]');
if o.Legende
    legend(ax, 'Location', 'eastoutside', 'FontSize', 8, 'Color', 'w', 'TextColor', 'k', ...
        'EdgeColor', [0.7 0.7 0.7]);
end
hold(ax, 'off');
end

function s = fmt_milliers(n)
s = regexprep(sprintf('%d', n), '\d(?=(\d{3})+$)', '$0 ');
end

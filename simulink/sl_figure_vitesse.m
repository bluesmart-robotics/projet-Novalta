function fichier = sl_figure_vitesse(B, opt)
%SL_FIGURE_VITESSE  Portée utile et vitesse max sûre par classe d'obstacle (sl_bilan).
%   fichier = sl_figure_vitesse(B, opt) ; opt.enregistrer (true), opt.nom ('architecture'),
%   opt.dossier (simulink\figures), opt.visible ('on')
if nargin < 2, opt = struct(); end
def = struct('enregistrer', true, 'nom', 'architecture', 'visible', 'on', ...
    'dossier', fullfile(fileparts(mfilename('fullpath')), 'figures'));
f = fieldnames(def);
for k = 1:numel(f)
    if ~isfield(opt, f{k}) || isempty(opt.(f{k})), opt.(f{k}) = def.(f{k}); end
end
fichier = '';
noms = {'terrain / arbre', 'pylône / mât', 'ligne', 'drone', 'oiseau', 'véhicule'};
fig = figure('Visible', opt.visible, 'Color', 'w', 'Position', [80 80 860 430], ...
    'Name', ['Vitesse max : ' B.label]);
try, theme(fig, 'light'); catch, end
ax = axes(fig, 'Position', [0.09 0.16 0.88 0.64]);
hold(ax, 'on');
compte = ismember(B.classes, B.opt.classes);
couleurs = repmat([0.13 0.40 0.86], numel(B.classes), 1);
couleurs(~compte, :) = repmat([0.70 0.74 0.80], nnz(~compte), 1);
couleurs(strcmp(B.classes, B.classe_limitante), :) = [0.85 0.20 0.15];
b = bar(ax, 1:numel(B.classes), B.portee, 0.6, 'FaceColor', 'flat', 'EdgeColor', 'none');
b.CData = couleurs;
yl = max([B.portee, B.opt.marge]) * 1.22 + 5;
plot(ax, [0.4 numel(B.classes) + 0.6], [B.opt.marge B.opt.marge], '--', 'Color', [0.3 0.3 0.3], 'LineWidth', 1.2);
for c = 1:numel(B.classes)
    text(ax, c, B.portee(c) + 0.02 * yl, {sprintf('%.0f m', B.portee(c)), ...
        sprintf('%s km/h', strrep(sprintf('%.0f', 3.6 * B.vmax(c)), '.', ','))}, ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 12, ...
        'FontWeight', 'bold', 'Color', 0.7 * couleurs(c, :));
end
set(ax, 'XTick', 1:numel(B.classes), 'XTickLabel', noms, 'FontSize', 12, 'YLim', [0 yl], ...
    'XLim', [0.4 numel(B.classes) + 0.6], 'XColor', [0.3 0.3 0.3], 'YColor', [0.3 0.3 0.3]);
ylabel(ax, 'portée utile [m]');
grid(ax, 'on'); ax.XGrid = 'off'; box(ax, 'off');
hold(ax, 'off');
v = strrep(sprintf('%.1f', 3.6 * B.vmax_globale), '.', ',');
annotation(fig, 'textbox', [0.02 0.90 0.96 0.09], 'String', sprintf('%s : vitesse max sûre %s km/h', ...
    B.label, v), 'EdgeColor', 'none', 'FontSize', 15, 'FontWeight', 'bold', 'Interpreter', 'none');
annotation(fig, 'textbox', [0.02 0.83 0.96 0.07], 'String', sprintf(['arrêt avant l''enveloppe de %s m ' ...
    '(tirets) : réaction %s s, %s m/s² ; enveloppe entière vue à %s Hz ou plus ; rouge : classe qui limite'], ...
    fr(B.opt.marge), fr(B.opt.t_reaction), fr(B.opt.decel), fr(B.opt.f_min)), ...
    'EdgeColor', 'none', 'FontSize', 11, 'Color', [0.3 0.3 0.3], 'Interpreter', 'none');
annotation(fig, 'textbox', [0.02 0.0 0.96 0.06], 'String', sprintf(['Plateau : %s kg, %s W, %s k€ ' ...
    '(capteurs + %s + %s %%)'], fr(round(B.masse, 2)), fr(round(B.puissance)), fr(round(B.prix / 1e3, 1)), ...
    B.calculateur_ref, fr(100 * B.opt.frais)), 'EdgeColor', 'none', 'FontSize', 11, 'Color', [0.3 0.3 0.3], ...
    'Interpreter', 'none');
if opt.enregistrer
    if ~isfolder(opt.dossier), mkdir(opt.dossier); end
    fichier = fullfile(opt.dossier, [opt.nom '_vitesse.png']);
    exportgraphics(fig, fichier, 'Resolution', 200);
end
end

function t = fr(x)
t = strrep(sprintf('%g', x), '.', ',');
end

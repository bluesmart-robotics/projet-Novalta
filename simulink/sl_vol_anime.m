function R = sl_vol_anime(A, S, opt)
%SL_VOL_ANIME  Vol du plateau dans une scène 3D : ce que voient les capteurs, image par image, et vidéo.
%
%   R = sl_vol_anime(A, S)
%   R = sl_vol_anime(A, S, opt)
%   A   : sl_architecture (bloc « Plateau capteurs ») ou sensor_architecture
%   S   : [code altitude] (bloc « Scène ») ; altitude NaN = altitude prévue par la scène
%   opt : vitesse_kmh (50)      vitesse de vol, en palier et en ligne droite le long de x
%         x_depart (-40), x_arrivee (25)   début et fin de la trajectoire [m] (la ligne
%                               électrique de la scène BTP croise l'axe vers x = 31 m)
%         y (0)                 décalage latéral de la trajectoire [m]
%         cadence (10)          images par seconde (une trame LiDAR par image)
%         persistance (1)       durée pendant laquelle les points restent affichés, en plus
%                               pâle [s] ; 0 : seulement ceux de l'image courante
%         camera ('ensemble')   'ensemble' : vue fixe de toute la scène (comme le bloc Vue 3D) ;
%                               'suit' : caméra qui suit la charge, derrière et au-dessus
%         temps_reel (true)     ralentit l'affichage pour suivre le temps réel quand le calcul
%                               va plus vite
%         video (true)          enregistre <nom>_vol.mp4 dans opt.dossier (simulink\figures)
%         nom ('architecture'), dossier, visible ('on'), max_rayons (6e4 par LiDAR et par image),
%         long_cone (55 m)
%
%   À chaque image : position de la charge, cônes de vue, points vus par chaque LiDAR (une trame
%   par lancer de rayons), détections au niveau objet des radars, caméras et télémètres, câbles
%   vus en rouge, et un bandeau avec le temps, la position et la distance à laquelle chaque
%   capteur voit les câbles pour la première fois. Scène immobile : la caméra événementielle est
%   traitée comme une caméra.
%
%   R.fichier (vidéo, '' sans vidéo), R.images, R.duree_calcul [s], R.premieres : par capteur,
%   court, d_cable (distance de la charge au câble vu le plus proche à la 1re détection [m],
%   NaN : jamais), t_cable [s].

if nargin < 3, opt = struct(); end
def = struct('vitesse_kmh', 50, 'x_depart', -40, 'x_arrivee', 25, 'y', 0, 'cadence', 10, ...
    'persistance', 1, 'camera', 'ensemble', 'temps_reel', true, 'video', true, ...
    'nom', 'architecture', 'dossier', fullfile(fileparts(mfilename('fullpath')), 'figures'), ...
    'visible', 'on', 'max_rayons', 6e4, 'long_cone', 55);
opt = completer(opt, def);
SC = sl_scenes();
S = double(S(:).');
code_scene = round(S(1));
sc = SC(code_scene).fabrique();
alt = sc.altitude;
if numel(S) > 1 && isfinite(S(2)), alt = S(2); end
v = opt.vitesse_kmh / 3.6;
if v <= 0 || opt.x_arrivee <= opt.x_depart
    error('sl:vol', 'Vitesse > 0 et arrivée après le départ (x_arrivee > x_depart) exigées');
end
t_fin = (opt.x_arrivee - opt.x_depart) / v;
temps = 0:1 / opt.cadence:t_fin;
ni = numel(temps);
rng(1);

cap = sl_capteurs_3d(A, [opt.x_depart opt.y alt]);
n = numel(cap);
L = cell(1, n);
for k = 1:n
    if strcmp(cap(k).genre, 'lidar'), L{k} = sl_lidar_sim(cap(k).cle, cap(k).s, opt.max_rayons); end
end
lim = sc.limites;
lim(1) = min(lim(1), opt.x_depart - 8);
lim(2) = max(lim(2), opt.x_arrivee + 10);

% --- figure et décor fixe --------------------------------------------------------------------
fig = figure('Visible', opt.visible, 'Color', 'w', 'Position', [40 40 1280 720], ...
    'Name', ['Vol 3D : ' A.label], 'NumberTitle', 'off');
try
    theme(fig, 'light');
catch
end
ax = axes(fig, 'Position', [0.01 0.02 0.98 0.86]);
hold(ax, 'on');
patch(ax, lim([1 2 2 1]), lim([3 3 4 4]), zeros(1, 4), [0.94 0.93 0.90], ...
    'EdgeColor', 'none', 'FaceAlpha', 0.7, 'HandleVisibility', 'off');
sl_dessiner_scene(ax, sc);
plot3(ax, [opt.x_depart opt.x_arrivee], opt.y + [0 0], alt + [0 0], ':', 'Color', [0.2 0.2 0.2], ...
    'LineWidth', 1.4, 'DisplayName', sprintf('Trajectoire (%g km/h, %g m)', opt.vitesse_kmh, alt));
if code_scene == 1
    etiquette(ax, [27 -50 25], 'ligne électrique');
    etiquette(ax, [60 -22 47], 'grue');
    etiquette(ax, [101 8 17], 'bâtiment');
end
h_hist = gobjects(1, n); h_cur = gobjects(1, n); h_sol = gobjects(1, n);
for k = 1:n
    c = cap(k);
    pale = 0.35 * c.couleur + 0.65;
    if strcmp(c.genre, 'lidar')
        h_sol(k) = scatter3(ax, NaN, NaN, NaN, 0.8, 0.45 * c.couleur + 0.55, 'filled', 'HandleVisibility', 'off');
        h_hist(k) = scatter3(ax, NaN, NaN, NaN, 1, pale, 'filled', 'HandleVisibility', 'off');
        h_cur(k) = scatter3(ax, NaN, NaN, NaN, 3, c.couleur, 'filled', ...
            'DisplayName', sprintf('Vu par le %s', c.court));
    else
        mk = marqueur(c.genre);
        h_hist(k) = scatter3(ax, NaN, NaN, NaN, 12, pale, mk, 'filled', 'HandleVisibility', 'off');
        h_cur(k) = scatter3(ax, NaN, NaN, NaN, 34, c.couleur, mk, 'filled', ...
            'MarkerEdgeColor', 0.5 * c.couleur, 'DisplayName', sprintf('Détections %s', c.court));
    end
end
h_cab = scatter3(ax, NaN, NaN, NaN, 9, [0.85 0.05 0.05], 'filled', 'DisplayName', 'Câbles vus');
h_pl = plot3(ax, NaN, NaN, NaN, 'p', 'MarkerSize', 17, 'MarkerFaceColor', [1 0.88 0], ...
    'MarkerEdgeColor', 'k', 'DisplayName', 'Charge + capteurs');
for k = 1:n
    plot3(ax, NaN, NaN, NaN, '-', 'Color', cap(k).couleur, 'LineWidth', 3, ...
        'DisplayName', sprintf('Champ %s', cap(k).court));
end
axis(ax, lim);
set(ax, 'DataAspectRatio', [1 1 1], 'FontSize', 10, 'Color', 'w', 'XColor', [0.3 0.3 0.3], ...
    'YColor', [0.3 0.3 0.3], 'ZColor', [0.3 0.3 0.3], 'GridColor', [0.6 0.6 0.6], ...
    'Projection', 'perspective', 'Clipping', 'on');
grid(ax, 'on'); box(ax, 'on');
xlabel(ax, 'x, sens de vol [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
if strcmpi(opt.camera, 'suit')
    set(ax, 'CameraViewAngleMode', 'manual', 'CameraViewAngle', 42);
else
    view(ax, -42, 17);
end
lg = legend(ax, 'Location', 'northeast', 'FontSize', 10, 'Color', 'w', 'EdgeColor', [0.75 0.75 0.75]);
lg.ItemTokenSize = [14 14];
annotation(fig, 'textbox', [0.01 0.935 0.98 0.06], 'String', sprintf('%s · %s · vol à %g km/h, %g m', ...
    A.label, SC(code_scene).court, opt.vitesse_kmh, alt), 'EdgeColor', 'none', 'FontSize', 15, ...
    'FontWeight', 'bold', 'Interpreter', 'none');
hh = 0.034 * (n + 1) + 0.012;                % hauteur du bandeau : une ligne par capteur
h_txt = annotation(fig, 'textbox', [0.01 0.925 - hh 0.40 hh], 'String', '', 'EdgeColor', [0.8 0.8 0.8], ...
    'BackgroundColor', [1 1 1], 'FaceAlpha', 0.85, 'FontSize', 10.5, 'Interpreter', 'none', ...
    'VerticalAlignment', 'top', 'FitBoxToText', 'off');

% --- vidéo -------------------------------------------------------------------------------------
R = struct('fichier', '', 'images', 0, 'duree_calcul', 0, 'premieres', ...
    struct('court', {cap.court}, 'd_cable', NaN, 't_cable', NaN));
vw = [];
if opt.video
    if ~isfolder(opt.dossier), mkdir(opt.dossier); end
    R.fichier = fullfile(opt.dossier, [opt.nom '_vol.mp4']);
    vw = VideoWriter(R.fichier, 'MPEG-4');
    vw.FrameRate = opt.cadence;
    vw.Quality = 90;
    open(vw);
end
fermer = onCleanup(@() fermer_video(vw));

% --- boucle des images ---------------------------------------------------------------------------
hist = repmat({zeros(0, 4)}, 1, n);          % [x y z temps] des points récents
h_cone = cell(1, n);
taille = [];
t0 = tic;
for i = 1:ni
    ti = tic;
    t = temps(i);
    P = [opt.x_depart + v * t, opt.y, alt];
    Pcab = zeros(0, 3);
    lignes = cell(1, n);
    for k = 1:n
        c = cap(k);
        c.O = P + c.r;
        res = sl_detecter(c, sc, L{k});
        cab = res.classe == 5;
        if any(cab)
            Pcab = [Pcab; res.P(cab, :)]; %#ok<AGROW>
            if isnan(R.premieres(k).d_cable)
                R.premieres(k).d_cable = min(sqrt(sum((res.P(cab, :) - P) .^ 2, 2)));
                R.premieres(k).t_cable = t;
            end
        end
        if strcmp(c.genre, 'lidar')
            sol = res.classe == 1;
            Ps = res.P(sol, :);
            if size(Ps, 1) > 20000, Ps = Ps(randperm(size(Ps, 1), 20000), :); end
            set(h_sol(k), 'XData', Ps(:, 1), 'YData', Ps(:, 2), 'ZData', Ps(:, 3));
            Pk = res.P(~sol & ~cab, :);
            if size(Pk, 1) > 40000, Pk = Pk(randperm(size(Pk, 1), 40000), :); end
            nb = sprintf('%s points', milliers(size(res.P, 1)));
        else
            Pk = res.P;
            nb = sprintf('%d détection%s', size(res.P, 1), pluriel(size(res.P, 1)));
        end
        set(h_cur(k), 'XData', Pk(:, 1), 'YData', Pk(:, 2), 'ZData', Pk(:, 3));
        if opt.persistance > 0
            H = [hist{k}; Pk, t + zeros(size(Pk, 1), 1)];
            H = H(H(:, 4) > t - opt.persistance & H(:, 4) < t, :);
            if size(H, 1) > 60000, H = H(randperm(size(H, 1), 60000), :); end
            set(h_hist(k), 'XData', H(:, 1), 'YData', H(:, 2), 'ZData', H(:, 3));
            hist{k} = [H; Pk, t + zeros(size(Pk, 1), 1)];
        end
        if ~isempty(h_cone{k}), delete(h_cone{k}(isvalid(h_cone{k}))); end
        h_cone{k} = sl_cone(ax, c, lim, min(opt.long_cone, c.s.range(3)), false);
        if isnan(R.premieres(k).d_cable)
            vu = 'câbles pas encore vus';
        else
            vu = sprintf('câbles vus à %.0f m (t = %s s)', R.premieres(k).d_cable, fr(R.premieres(k).t_cable));
        end
        lignes{k} = sprintf('%s : %s · %s', c.court, nb, vu);
    end
    set(h_cab, 'XData', Pcab(:, 1), 'YData', Pcab(:, 2), 'ZData', Pcab(:, 3));
    set(h_pl, 'XData', P(1), 'YData', P(2), 'ZData', P(3));
    if strcmpi(opt.camera, 'suit')
        set(ax, 'CameraPosition', P + [-42 -30 16], 'CameraTarget', P + [32 0 -6], 'CameraUpVector', [0 0 1]);
    end
    d_ligne = distance_ligne(sc, P, code_scene);
    entete = sprintf('t = %s s   ·   x = %.0f m   ·   %g km/h', fr(t), P(1), opt.vitesse_kmh);
    if isfinite(d_ligne), entete = sprintf('%s   ·   ligne électrique à %.0f m', entete, d_ligne); end
    set(h_txt, 'String', [{entete}, lignes]);
    drawnow;
    if ~isempty(vw)
        F = capture(fig);
        if isempty(taille), taille = size(F); end
        G = 255 * ones(taille, 'uint8');            % même taille pour toutes les images
        m1 = min(taille(1), size(F, 1)); m2 = min(taille(2), size(F, 2));
        G(1:m1, 1:m2, :) = F(1:m1, 1:m2, :);
        writeVideo(vw, G);
    end
    if opt.temps_reel
        reste = 1 / opt.cadence - toc(ti);
        if reste > 0, pause(reste); end
    end
end
R.images = ni;
R.duree_calcul = toc(t0);
if ~isempty(vw)
    close(vw);
    fprintf('Vidéo enregistrée : %s (%d images, %.1f s de vol, calcul %.0f s)\n', R.fichier, ni, ...
        t_fin, R.duree_calcul);
end
for k = 1:n
    if isnan(R.premieres(k).d_cable)
        fprintf('  %s : câbles jamais vus pendant le vol\n', cap(k).court);
    else
        fprintf('  %s : câbles vus pour la première fois à %.0f m (t = %.1f s)\n', cap(k).court, ...
            R.premieres(k).d_cable, R.premieres(k).t_cable);
    end
end
hold(ax, 'off');
end

% =========================================================================================
function F = capture(fig)
% image de la figure, dimensions paires (exigé par le codeur MPEG-4)
try
    fr_ = getframe(fig);
    F = fr_.cdata;
catch
    F = print(fig, '-RGBImage', '-r0');
end
F = F(1:2 * floor(end / 2), 1:2 * floor(end / 2), :);
end

function fermer_video(vw)
if ~isempty(vw)
    try
        close(vw);
    catch
    end
end
end

function d = distance_ligne(sc, P, code_scene)
% distance horizontale de la charge à la ligne électrique de la scène BTP (repère pour le bandeau)
d = NaN;
if code_scene ~= 1 || isempty(sc.cylindres), return, end
cab = sc.cylindres_classe(:) == 5 & sc.cylindres(:, 3) < 25;
if ~any(cab), return, end
Cy = sc.cylindres(cab, :);
m = (Cy(:, 1:2) + Cy(:, 4:5)) / 2;
proche = abs(m(:, 2) - P(2)) < 8;
if ~any(proche), return, end
d = min(m(proche, 1)) - P(1);
if d < 0, d = NaN; end
end

function etiquette(ax, p, s)
text(ax, p(1), p(2), p(3), s, 'FontSize', 13, 'Color', [0.15 0.15 0.15], ...
    'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'BackgroundColor', [1 1 1], ...
    'Margin', 1, 'EdgeColor', 'none');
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

function s = milliers(x)
s = sprintf('%d', round(x));
if numel(s) > 3, s = [s(1:end-3) ' ' s(end-2:end)]; end
end

function t = fr(x)
t = strrep(sprintf('%.1f', x), '.', ',');
end

function s = pluriel(n)
if n > 1, s = 's'; else, s = ''; end
end

function o = completer(o, d)
f = fieldnames(d);
for k = 1:numel(f)
    if ~isfield(o, f{k}) || isempty(o.(f{k})), o.(f{k}) = d.(f{k}); end
end
end

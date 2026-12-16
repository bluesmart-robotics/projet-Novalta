function varargout = sl_schema_champs(cible, opt)
%SL_SCHEMA_CHAMPS  Schéma des champs de vue des capteurs, avant toute simulation.
%
%   fig = sl_schema_champs(modele)        lit les blocs capteurs du modèle Simulink (nom ou
%                                         handle) et trace le schéma ; la figure est réutilisée et
%                                         se met à jour toute seule quand on règle un capteur
%   fig = sl_schema_champs(A)             architecture (sl_architecture ou sensor_architecture)
%   fig = sl_schema_champs(..., opt)      opt.enregistrer (false) : PNG <nom>_champs.png dans
%                                         simulink\figures ; opt.nom ; opt.visible ('on')
%   [D, noms] = sl_schema_champs('lire', modele)   descripteurs [code x y z lacet site roulis]
%                                         des blocs capteurs actifs du modèle, et leurs noms
%   sl_schema_champs('signal', bloc)      appelé par le masque des blocs capteurs : si le schéma
%                                         du modèle est ouvert, il est redessiné (0,4 s plus tard,
%                                         une seule fois pour plusieurs réglages)
%
%   Le schéma montre, dans le repère du plateau (x avant, y à gauche, z en haut) :
%     - la vue de dessus (plan horizontal, avant en haut) et la vue de côté (plan vertical de
%       l'axe de vol, avant à droite) : secteurs vus par chaque capteur, rayon = portée sur une
%       ligne électrique (échelle en racine carrée), cercles de 40 m (exigence Novalta 08/12 :
%       identification à 30 m du bord du volume) et 100 m (information) ;
%     - la carte de toutes les directions (azimut × site) : champ de chaque capteur, angles
%       morts en gris, champ exigé (H ±60°, V -30° / +10°), section du volume protégé
%       (R 10 m, H 15 m) vue à 40 m et à 100 m ; valeurs : exigences ;
%     - le montage sur le plateau en 3D (position et orientation de chaque capteur) ;
%     - la liste des capteurs avec leurs angles, leur champ et leur portée.

if nargin < 2, opt = struct(); end
if (ischar(cible) || isstring(cible)) && any(strcmp(cible, {'signal', 'lire'}))
    switch char(cible)
        case 'signal'
            signal(opt);
        case 'lire'
            [varargout{1}, varargout{2}] = lire_modele(opt);
    end
    return
end
def = struct('enregistrer', false, 'nom', '', 'visible', 'on', ...
    'dossier', fullfile(fileparts(mfilename('fullpath')), 'figures'));
opt = completer(opt, def);
fig = [];
if isstruct(cible)
    A = cible;
    titre = A.label;
    if isempty(opt.nom), opt.nom = 'architecture'; end
else
    if (ischar(cible) || isstring(cible)) && ~bdIsLoaded(char(cible)), load_system(char(cible)); end
    mdl = get_param(cible, 'Name');
    [D, noms] = lire_modele(mdl);
    A = sl_architecture(D, noms);
    titre = mdl;
    if isempty(opt.nom), opt.nom = mdl; end
    fig = figure_modele(mdl);
end
if isempty(fig) || ~isvalid(fig)
    fig = figure('Visible', opt.visible, 'Color', 'w', 'Position', [40 40 1600 930], ...
        'Name', ['Champs de vue : ' titre], 'NumberTitle', 'off');
    if ~isstruct(cible)
        set(fig, 'Tag', 'sl_schema_champs', 'DeleteFcn', @fermeture);
        setappdata(fig, 'modele', mdl);
    end
else
    clf(fig);
    set(fig, 'Name', ['Champs de vue : ' titre]);
end
try
    theme(fig, 'light');
catch
end
dessiner(fig, A, titre);
if opt.enregistrer
    if ~isfolder(opt.dossier), mkdir(opt.dossier); end
    f = fullfile(opt.dossier, [opt.nom '_champs.png']);
    exportgraphics(fig, f, 'Resolution', 130);
    fprintf('Schéma des champs de vue enregistré : %s\n', f);
end
if nargout > 0, varargout{1} = fig; end
end

% =========================================================================================
function dessiner(fig, A, titre)
cap = sl_capteurs_3d(A, [0 0 0]);
n = numel(cap);
E = exigences();
env = struct('marge', E.R_vol, 'haut', E.H_vol/2, 'bas', -E.H_vol/2, 'd', [E.d_id 100], ...
    'champ_az', E.champ_az, 'champ_el', E.champ_el);
annotation(fig, 'textbox', [0.01 0.955 0.98 0.045], 'String', sprintf( ...
    'Champs de vue des capteurs · %s · %d capteur%s', titre, n, pluriel(n)), 'EdgeColor', 'none', ...
    'FontSize', 16, 'FontWeight', 'bold', 'Interpreter', 'none', 'VerticalAlignment', 'middle');
annotation(fig, 'textbox', [0.01 0.925 0.98 0.03], 'String', ['Repère du plateau : x vers l''avant, ' ...
    'y vers la gauche, z vers le haut. Double-clic sur un bloc capteur pour changer sa direction ; ' ...
    'ce schéma se met à jour tout seul.'], 'EdgeColor', 'none', 'FontSize', 11, ...
    'Color', [0.35 0.35 0.35], 'Interpreter', 'none', 'VerticalAlignment', 'middle');

% --- vues de dessus et de côté ---------------------------------------------------------
ang = (-180:0.25:180).';
ax1 = axes(fig, 'Position', [0.01 0.47 0.24 0.41]);
W = [cosd(ang), sind(ang), zeros(size(ang))];
secteurs(ax1, cap, W, ang, @(r, a) [-r .* sind(a), r .* cosd(a)], ...
    'Vue de dessus (plan horizontal)', {'avant', 'gauche', 'droite', 'arrière'});
ax2 = axes(fig, 'Position', [0.265 0.47 0.24 0.41]);
W = [cosd(ang), zeros(size(ang)), sind(ang)];
secteurs(ax2, cap, W, ang, @(r, a) [r .* cosd(a), r .* sind(a)], ...
    'Vue de côté (plan vertical de l''axe de vol)', {'haut', 'arrière', 'avant', 'bas'});

% --- montage 3D ----------------------------------------------------------------------------
ax3 = axes(fig, 'Position', [0.545 0.52 0.215 0.37]);
montage_3d(ax3, cap);

% --- carte azimut × site -------------------------------------------------------------------
ax4 = axes(fig, 'Position', [0.045 0.07 0.555 0.35]);
st = carte(ax4, cap, env);

% --- liste ---------------------------------------------------------------------------------
ax5 = axes(fig, 'Position', [0.785 0.05 0.21 0.86]);
liste(ax5, cap, st);
end

% -----------------------------------------------------------------------------------------
function secteurs(ax, cap, W, ang, xy, titre, reperes)
hold(ax, 'on');
axis(ax, 'equal'); axis(ax, 'off');
rmax = sqrt(200);
places = zeros(0, 2);                        % étiquettes déjà posées [angle rayon]
for p = [10 40 100 200]
    a = linspace(0, 360, 361);
    q = sqrt(p) * [cosd(a); sind(a)];
    switch p
        case 40,  st = {'--', [0.80 0.15 0.15], 1.1};
        case 100, st = {'--', [0.10 0.55 0.25], 1.1};
        otherwise, st = {':', [0.6 0.6 0.6], 0.8};
    end
    plot(ax, q(1, :), q(2, :), st{1}, 'Color', st{2}, 'LineWidth', st{3}, 'HandleVisibility', 'off');
    text(ax, sqrt(p) * cosd(57), sqrt(p) * sind(57), sprintf('%d m', p), 'FontSize', 8, ...
        'Color', st{2}, 'HorizontalAlignment', 'left', 'VerticalAlignment', 'bottom');
end
for k = 1:numel(cap)
    c = cap(k);
    v = sl_dans_champ(c.s, c.R, W);
    r = sqrt(max(c.s.range(3), 1));
    if all(v)
        P = xy(r + zeros(size(ang)), ang);
        patch(ax, P(:, 1), P(:, 2), c.couleur, 'FaceAlpha', 0.13, 'EdgeColor', c.couleur, ...
            'LineWidth', 1.4, 'HandleVisibility', 'off');
        continue
    end
    for pl = plages(v).'
        a = ang(pl(1):pl(2));
        if numel(a) < 5                                  % faisceau étroit : un trait épais
            P = xy([0; r], mean(a) + [0; 0]);
            plot(ax, P(:, 1), P(:, 2), '-', 'Color', c.couleur, 'LineWidth', 3, 'HandleVisibility', 'off');
            [re, places] = rayon_libre(places, mean(a), r * 1.07);
            Q = xy(re, mean(a));
            text(ax, Q(1), Q(2), sprintf('%s°', signe(mean(a))), 'Color', c.couleur, 'FontSize', 8, ...
                'HorizontalAlignment', 'center');
            continue
        end
        P = [0 0; xy(r + zeros(size(a)), a); 0 0];
        patch(ax, P(:, 1), P(:, 2), c.couleur, 'FaceAlpha', 0.13, 'EdgeColor', c.couleur, ...
            'LineWidth', 1.4, 'HandleVisibility', 'off');
        for bord = [a(1) a(end)]
            if abs(abs(bord) - 180) < 0.3, continue, end  % suite coupée à ±180° : pas un bord
            [re, places] = rayon_libre(places, bord, r * 1.08);
            Q = xy(re, bord);
            text(ax, Q(1), Q(2), sprintf('%s°', signe(bord)), 'Color', c.couleur, 'FontSize', 8.5, ...
                'HorizontalAlignment', 'center', 'FontWeight', 'bold');
        end
    end
end
plot(ax, 0, 0, 'p', 'MarkerSize', 12, 'MarkerFaceColor', [1 0.88 0], 'MarkerEdgeColor', 'k', ...
    'HandleVisibility', 'off');
L = rmax * 1.1;
pos = [0 L; -L 0; L 0; 0 -L];                % haut, gauche, droite, bas du dessin
al = {'center', 'center', 'center', 'center'};
va = {'bottom', 'bottom', 'bottom', 'top'};
rot = [0 90 -90 0];
for i = 1:4
    text(ax, pos(i, 1), pos(i, 2), reperes{i}, 'FontSize', 10, 'FontWeight', 'bold', ...
        'Color', [0.3 0.3 0.3], 'HorizontalAlignment', al{i}, 'VerticalAlignment', va{i}, ...
        'Rotation', rot(i));
end
xlim(ax, [-1 1] * rmax * 1.25); ylim(ax, [-1.3 1.36] * rmax);
text(ax, 0, rmax * 1.3, titre, 'FontSize', 12, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', ...
    'VerticalAlignment', 'bottom');
text(ax, 0, -rmax * 1.27, 'rayon : portée sur une ligne électrique (échelle en racine)', ...
    'FontSize', 8, 'Color', [0.45 0.45 0.45], 'HorizontalAlignment', 'center');
hold(ax, 'off');
end

function montage_3d(ax, cap)
hold(ax, 'on');
R = zeros(0, 3);
for k = 1:numel(cap), R(end+1, :) = cap(k).r; end %#ok<AGROW>
lo = min([R; -0.5 -0.4 0], [], 1) - 0.15;
hi = max([R; 0.5 0.4 0], [], 1) + 0.15;
b = [lo(1) hi(1) lo(2) hi(2) -0.03 0.03];
V = [b(1) b(3) b(5); b(2) b(3) b(5); b(2) b(4) b(5); b(1) b(4) b(5);
     b(1) b(3) b(6); b(2) b(3) b(6); b(2) b(4) b(6); b(1) b(4) b(6)];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', [0.85 0.83 0.78], 'FaceAlpha', 0.35, ...
    'EdgeColor', [0.6 0.6 0.6]);
L = 0.35;
quiver3(ax, 0, 0, 0, L, 0, 0, 0, 'Color', [0.8 0.2 0.2], 'LineWidth', 2, 'MaxHeadSize', 0.6);
quiver3(ax, 0, 0, 0, 0, L, 0, 0, 'Color', [0.2 0.6 0.2], 'LineWidth', 2, 'MaxHeadSize', 0.6);
quiver3(ax, 0, 0, 0, 0, 0, L, 0, 'Color', [0.2 0.3 0.8], 'LineWidth', 2, 'MaxHeadSize', 0.6);
text(ax, L * 1.15, 0, 0, 'x avant', 'Color', [0.8 0.2 0.2], 'FontSize', 9, 'FontWeight', 'bold');
text(ax, 0, L * 1.15, 0, 'y gauche', 'Color', [0.2 0.6 0.2], 'FontSize', 9, 'FontWeight', 'bold');
text(ax, 0, 0, L * 1.15, 'z haut', 'Color', [0.2 0.3 0.8], 'FontSize', 9, 'FontWeight', 'bold');
grand = [-50 50 -50 50 -50 50];
for k = 1:numel(cap)
    c = cap(k);
    c.O = c.r;
    if c.tour, a3 = 0.07; else, a3 = 0.18; end
    sl_cone(ax, c, grand, 0.4, false, a3);
    plot3(ax, c.r(1), c.r(2), c.r(3), 'o', 'MarkerSize', 7, 'MarkerFaceColor', c.couleur, ...
        'MarkerEdgeColor', 'k');
end
axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
view(ax, -38, 22);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
title(ax, {'Montage sur le plateau', '(cônes de 40 cm ; couleurs de la liste)'}, 'FontSize', 11);
set(ax, 'FontSize', 9);
hold(ax, 'off');
end

function st = carte(ax, cap, env)
az = -180:1:180; el = -90:1:90;
[AZ, EL] = meshgrid(az, el);
W = [cosd(EL(:)) .* cosd(AZ(:)), cosd(EL(:)) .* sind(AZ(:)), sind(EL(:))];
n = numel(cap);
M = false(numel(el), numel(az), n);
for k = 1:n
    M(:, :, k) = reshape(sl_dans_champ(cap(k).s, cap(k).R, W), size(AZ));
end
U = any(M, 3);
hold(ax, 'on');
image(ax, az, el, repmat(reshape([0.55 0.55 0.55], 1, 1, 3), size(U)), 'AlphaData', 0.35 * ~U);
for k = 1:n
    col = reshape(cap(k).couleur, 1, 1, 3);
    image(ax, az, el, repmat(col, size(U)), 'AlphaData', 0.30 * M(:, :, k));
end
for k = 1:n
    if any(M(:, :, k), 'all') && ~all(M(:, :, k), 'all')
        contour(ax, AZ, EL, double(M(:, :, k)), [0.5 0.5], 'LineColor', cap(k).couleur, 'LineWidth', 1.6, ...
            'HandleVisibility', 'off');
    end
    plot(ax, NaN, NaN, 's', 'MarkerSize', 10, 'MarkerFaceColor', cap(k).couleur, ...
        'MarkerEdgeColor', 'none', 'DisplayName', nom(cap(k)));
end
% champ exigé (Novalta 08/12) et part vue
ca = env.champ_az; ce = env.champ_el;
plot(ax, [ca(1) ca(2) ca(2) ca(1) ca(1)], [ce(1) ce(1) ce(2) ce(2) ce(1)], '-', 'Color', [0.1 0.1 0.1], ...
    'LineWidth', 1.8, 'DisplayName', sprintf('champ exigé (H %+g/%+g°, V %+g/%+g°)', ca, ce));
dans_champ = AZ >= ca(1) & AZ <= ca(2) & EL >= ce(1) & EL <= ce(2);
st.champ = mean(U(dans_champ));
% section du volume protégé vue à 40 m et à 100 m
st.env = zeros(1, 2);
dd = env.d;
cols = {[0.80 0.15 0.15], [0.10 0.55 0.25]};
for i = 1:2
    d = dd(i);
    a = atand(env.marge / d); h = atand(env.haut / d); b = atand(env.bas / d);
    plot(ax, [a -a -a a a], [b b h h b], '--', 'Color', cols{i}, 'LineWidth', 1.6, ...
        'DisplayName', sprintf('volume protégé (±%g m × %g à +%g m) vu à %d m', env.marge, env.bas, env.haut, d));
    dedans = abs(AZ) <= a & EL >= b & EL <= h;
    portee = arrayfun(@(c) c.s.range(3), cap) >= d;
    vu = any(M(:, :, portee), 3);
    st.env(i) = mean(vu(dedans));
    if isempty(cap), st.env(i) = 0; end
end
poids = cosd(EL);
st.sphere = sum(poids(U)) / sum(poids(:));
st.horizon = mean(U(el == 0, :));
st.dessous = any(U(el == -90, :));
set(ax, 'XDir', 'reverse', 'YDir', 'normal', 'Layer', 'top', 'FontSize', 10, ...
    'XTick', -180:30:180, 'YTick', -90:30:90);
xlim(ax, [-180 180]); ylim(ax, [-90 90]);
grid(ax, 'on'); box(ax, 'on');
xlabel(ax, 'azimut [°] (+ vers la gauche)'); ylabel(ax, 'site [°] (+ vers le haut)');
for p = {0, 'avant'; 90, 'gauche'; -90, 'droite'; 180, 'arrière'; -180, 'arrière'}.'
    text(ax, p{1}, 84, p{2}, 'FontSize', 10, 'FontWeight', 'bold', 'Color', [0.3 0.3 0.3], ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'BackgroundColor', 'w', 'Margin', 1);
end
title(ax, sprintf(['Toutes les directions vues (gris : angles morts) · %s %% de la sphère, ' ...
    'horizon vu à %s %%'], pct(st.sphere), pct(st.horizon)), 'FontSize', 12);
lg = legend(ax, 'Location', 'eastoutside', 'FontSize', 9, 'Interpreter', 'none');
lg.ItemTokenSize = [12 12];
hold(ax, 'off');
end

function liste(ax, cap, st)
axis(ax, 'off');
hold(ax, 'on');
xlim(ax, [0 1]); ylim(ax, [0 1]);
y = 1;
text(ax, 0, y, 'Capteurs', 'FontSize', 13, 'FontWeight', 'bold', 'VerticalAlignment', 'top');
y = y - 0.045;
pas = min(0.085, 0.70 / max(numel(cap), 1));
for k = 1:numel(cap)
    c = cap(k);
    rectangle(ax, 'Position', [0 y - 0.022 0.03 0.018], 'FaceColor', c.couleur, 'EdgeColor', 'none');
    if any(strcmp(c.montage, {'dome', '360'})), site = c.pitch + 90; axe = 'axe'; else, site = c.pitch; axe = 'site'; end
    [al, el] = sl_limites_champ(c.s);
    l1 = nom(c);
    l2 = sprintf('lacet %s°, %s %s°, roulis %s°', signe(c.yaw), axe, signe(site), signe(c.roll));
    l3 = sprintf('champ %s° × %s° · ligne vue à %.0f m', deg(rad2deg(diff(al))), deg(rad2deg(diff(el))), ...
        c.s.range(3));
    text(ax, 0.045, y, l1, 'FontSize', 9.5, 'FontWeight', 'bold', 'VerticalAlignment', 'top', ...
        'Interpreter', 'none');
    text(ax, 0.045, y - pas * 0.36, {l2, l3}, 'FontSize', 8.5, 'Color', [0.3 0.3 0.3], ...
        'VerticalAlignment', 'top', 'Interpreter', 'none');
    y = y - pas;
end
if isempty(cap)
    text(ax, 0.045, y, 'aucun capteur actif dans le modèle', 'FontSize', 10, 'VerticalAlignment', 'top');
end
oui = {'non', 'oui'};
l = {'Couverture', ...
    sprintf('sphère vue : %s %%', pct(st.sphere)), ...
    sprintf('horizon vu : %s %%', pct(st.horizon)), ...
    sprintf('dessous vu : %s', oui{st.dessous + 1}), ...
    sprintf('champ exigé vu : %s %%', pct(st.champ)), ...
    'volume protégé vu par des capteurs', 'qui voient une ligne jusque-là :', ...
    sprintf('  à 40 m : %s %%   ·   à 100 m : %s %%', pct(st.env(1)), pct(st.env(2)))};
h = text(ax, 0, 0.02, l, 'FontSize', 10, 'VerticalAlignment', 'bottom', 'Color', [0.15 0.15 0.15]);
h.String{1} = '\bfCouverture\rm';
hold(ax, 'off');
end

function [r, places] = rayon_libre(places, a, r)
% éloigne une étiquette d'angle a si une autre est déjà posée tout près
for essai = 1:4
    proche = abs(mod(places(:, 1) - a + 180, 360) - 180) < 7 & abs(places(:, 2) - r) < 1.4;
    if ~any(proche), break, end
    r = r + 1.5;
end
places(end+1, :) = [a r];
end

% -----------------------------------------------------------------------------------------
function [D, noms] = lire_modele(mdl)
if (ischar(mdl) || isstring(mdl)) && ~bdIsLoaded(char(mdl)), load_system(char(mdl)); end
mdl = get_param(mdl, 'Name');
b = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'RegExp', 'on', ...
    'MaskType', '^Capteur');
D = zeros(0, 7); noms = {};
for k = 1:numel(b)
    if ~strcmp(get_param(b{k}, 'Commented'), 'off'), continue, end
    v = vec_bloc(b{k});
    if isempty(v) || round(v(1)) < 1, continue, end
    if numel(v) == 6, v(7) = 0; end
    D(end+1, :) = v(:).'; %#ok<AGROW>
    noms{end+1} = strrep(get_param(b{k}, 'Name'), newline, ' '); %#ok<AGROW>
end
end

function v = vec_bloc(b)
v = [];
try
    ws = get_param(b, 'MaskWSVariables');
    i = find(strcmp({ws.Name}, 'vec'), 1);
    if ~isempty(i), v = double(ws(i).Value); end
catch
end
if ~isempty(v), return, end
try   % masque pas encore initialisé : calcul direct à partir des paramètres
    ev = @(p) str2double(get_param(b, p));
    v = sl_capteur_bloc(get_param(b, 'modele'), [ev('pos_x') ev('pos_y') ev('pos_z')], ...
        ev('lacet_deg'), ev('site_deg'), get_param(b, 'direction'), ev('roulis_deg'));
catch
    v = [];
end
end

function fig = figure_modele(mdl)
fig = [];
f = findobj(groot, 'Type', 'figure', 'Tag', 'sl_schema_champs');
for k = 1:numel(f)
    if isequal(getappdata(f(k), 'modele'), mdl), fig = f(k); return, end
end
end

function signal(blk)
% Mise à jour différée du schéma ouvert d'un modèle (appelée par le masque des capteurs)
try
    mdl = bdroot(blk);
    if strcmp(get_param(mdl, 'BlockDiagramType'), 'library'), return, end
    mdl = get_param(mdl, 'Name');
    fig = figure_modele(mdl);
    if isempty(fig), return, end
    t = getappdata(fig, 'minuterie');
    if isempty(t) || ~isvalid(t)
        t = timer('StartDelay', 0.4, 'ExecutionMode', 'singleShot', 'ObjectVisibility', 'off', ...
            'TimerFcn', @(~, ~) rafraichir(mdl), 'Name', ['sl_schema_champs_' mdl]);
        setappdata(fig, 'minuterie', t);
    end
    stop(t);
    start(t);
catch
end
end

function rafraichir(mdl)
try
    if bdIsLoaded(mdl) && ~isempty(figure_modele(mdl)), sl_schema_champs(mdl); end
catch err
    warning('sl:schema', 'Schéma des champs de vue de %s : %s', mdl, err.message);
end
end

function fermeture(fig, ~)
t = getappdata(fig, 'minuterie');
if ~isempty(t) && isvalid(t)
    stop(t); delete(t);
end
end

% -----------------------------------------------------------------------------------------
function p = plages(v)
% suites de valeurs vraies [début fin] (une suite qui passe par ±180° donne deux morceaux)
d = diff([false; v(:); false]);
p = [find(d == 1), find(d == -1) - 1];
end

function t = nom(c)
if isfield(c, 'bloc') && ~isempty(c.bloc) && ~strcmp(c.bloc, c.court)
    t = sprintf('%s (%s)', c.bloc, c.court);
else
    t = c.court;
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

function t = deg(x)
if x < 5, t = strrep(sprintf('%.1f', x), '.', ','); else, t = sprintf('%.0f', x); end
end

function t = pct(x)
t = sprintf('%.0f', 100 * x);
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

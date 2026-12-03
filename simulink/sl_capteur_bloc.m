function [vec, txt, desc, ico] = sl_capteur_bloc(modele, position, lacet, site, direction, roulis)
%SL_CAPTEUR_BLOC  Initialisation du masque d'un bloc capteur (bibliothèque perception_charge_lib).
%
%   [vec, txt, desc, ico] = sl_capteur_bloc(modele, position, lacet, site, direction, roulis)
%   modele    : libellé de la liste « Modèle » du bloc, ou clé du catalogue ('lidar_rs_airy') ;
%               '(aucun capteur)' : emplacement vide, ignoré par le plateau
%   position  : [x y z] du capteur sur le plateau [m] (repère plateau : x avant, y gauche, z haut)
%   lacet     : lacet de l'axe principal [°], + vers la gauche
%   site      : site de l'axe principal [°], + vers le haut. Axe principal : visée d'un capteur
%               frontal (caméra, radar, LiDAR frontal, télémètre) ; axe du dôme (Airy, Bpearl :
%               -30 = dôme vers l'avant et le bas, -90 = vers le bas) ; axe de rotation d'un LiDAR
%               360° (90 = monté à plat)
%   direction : libellé de la liste « Direction » (sl_directions), ou true / 'on' pour le montage
%               par défaut du catalogue, false / 'off' pour le réglage libre (ancien format) :
%                 montage par défaut : position, lacet et site du catalogue (sl_montage_defaut)
%                 direction fixe (Avant, Gauche, Bas…) : lacet et site de la direction
%                 réglage libre : lacet et site donnés
%   roulis    : rotation autour de l'axe principal [°] (0 par défaut ; sans effet pour un champ
%               de 360°). Caméra à roulis 90° : image en portrait.
%
%   vec  : descripteur [code x y z lacet site roulis] transmis par le signal du bloc ; code = rang
%          du capteur dans sl_catalogue (0 : emplacement vide). Le bloc « Plateau capteurs »
%          empile ces lignes.
%   txt  : texte de l'icône (nom, champ, portée, masse / puissance / prix, orientation)
%   desc : description complète (aide du bloc)
%   ico  : petit schéma de l'icône, vue de dessus (avant en haut) : ico.x, ico.y (champ dans le
%          plan horizontal, coordonnées normalisées de l'icône), ico.cx, ico.cy (repère), ico.note

if nargin < 5 || isempty(direction), direction = false; end
if nargin < 6 || isempty(roulis), roulis = 0; end
K = sl_catalogue();
C = sensor_catalog();
ico = icone_vide('');
if (ischar(modele) || isstring(modele)) && strcmp(modele, K.aucun)
    vec = zeros(1, 7);
    txt = sprintf('(aucun capteur)\nchoisir un modèle\ndans la liste');
    desc = 'Emplacement vide : ce bloc ne compte pas dans le plateau.';
    return
end
if isnumeric(modele)
    code = round(modele);
else
    code = find(strcmp(K.libelles, modele) | strcmp(K.cles, modele), 1);
end
if isempty(code) || code < 1 || code > numel(K.cles)
    error('sl:capteur', 'Capteur inconnu : %s (voir sl_catalogue)', string(modele));
end
[type, d] = type_direction(direction);
switch type
    case 'defaut'
        [position, lacet, site] = sl_montage_defaut(K.cles{code});
    case 'fixe'
        lacet = d.lacet; site = d.site;
end
position = double(position(:)).';
if numel(position) ~= 3 || any(~isfinite(position))
    error('sl:position', 'Position du capteur : 3 valeurs x, y, z en mètres');
end
if ~isscalar(lacet) || ~isscalar(site) || ~isscalar(roulis) || ~all(isfinite([lacet site roulis]))
    error('sl:angles', 'Lacet, site et roulis : une valeur en degrés chacun');
end
lacet = double(lacet); site = double(site); roulis = double(roulis);
vec = [code, position, lacet, site, roulis];

s = C.(K.cles{code});
montage = K.montages{code};
champ = texte_champ(s, montage);
portee = sprintf('ligne %s m · pylône %s m', fr(s.range(3), 0), fr(s.range(2), 0));
budget = sprintf('%s kg · %s W · %s', fr(s.mass, 2), fr(s.power, 1), texte_prix(s));
if any(strcmp(montage, {'dome', '360'})), axe = 'axe'; else, axe = 'site'; end
pose = sprintf('lacet %s° · %s %s°', fr(lacet, 1), axe, fr(site, 1));
if roulis ~= 0, pose = sprintf('%s · roulis %s°', pose, fr(roulis, 1)); end
if strcmp(type, 'defaut'), pose = [pose ' (défaut)']; end
txt = sprintf('%s\n%s\n%s\n%s\n%s', K.courts{code}, champ, portee, budget, pose);
desc = sprintf('%s (%s). Champ %s ; portée de détection %s ; %s.', s.label, s.ref, champ, portee, budget);
ico = icone(s, montage, lacet, site, roulis);
end

% =========================================================================================
function [type, d] = type_direction(direction)
d = struct('libelle', '', 'lacet', NaN, 'site', NaN, 'type', 'libre');
if islogical(direction) || isnumeric(direction)
    if logical(direction), type = 'defaut'; else, type = 'libre'; end
    return
end
direction = char(direction);
if any(strcmpi(direction, {'on', 'off'}))
    if strcmpi(direction, 'on'), type = 'defaut'; else, type = 'libre'; end
    return
end
P = sl_directions();
i = find(strcmp({P.libelle}, direction), 1);
if isempty(i)
    error('sl:direction', 'Direction inconnue : %s (voir sl_directions)', direction);
end
d = P(i);
type = d.type;
end

function ico = icone(s, montage, lacet, site, roulis)
% Champ dans le plan horizontal, vu de dessus (avant en haut, gauche à gauche), en coordonnées
% normalisées de l'icône (bloc d'environ 230 x 100 px)
cx = 0.85; cy = 0.50; ry = 0.30; rx = ry * 100 / 230;
m = struct('yaw', deg2rad(lacet), 'pitch', 0, 'roll', deg2rad(roulis));
if any(strcmp(montage, {'dome', '360'})), m.pitch = deg2rad(site - 90); else, m.pitch = deg2rad(site); end
R = sl_rotation(m, montage);
th = deg2rad(-180:2:180).';
W = [cos(th), sin(th), zeros(size(th))];
v = sl_dans_champ(s, R, W);
note = '';
if all(v)
    xs = cx - rx * sin(th); ys = cy + ry * cos(th);
elseif ~any(v)
    xs = cx + [0 0 0]; ys = cy + [0 0 0];
    if site < 0, note = 'bas'; else, note = 'haut'; end
else
    % plus longue suite visible (le champ peut passer par l'arrière : ±180°)
    vv = [v; v];
    dd = diff([false; vv; false]);
    deb = find(dd == 1); fin = find(dd == -1) - 1;
    [~, j] = max(fin - deb);
    idx = mod((deb(j):fin(j)) - 1, numel(th)) + 1;
    t = th(idx);
    if numel(t) < 2, t = th(idx) + deg2rad([-1; 1]); end
    xs = [cx; cx - rx * sin(t); cx]; ys = [cy; cy + ry * cos(t); cy];
end
ico = icone_vide(note);
ico.x = xs(:).'; ico.y = ys(:).';
% repère : cercle du plateau et trait vers l'avant
a = linspace(0, 2*pi, 25);
ico.cx = [cx + rx * cos(a), NaN, cx, cx];
ico.cy = [cy + ry * sin(a), NaN, cy, cy + ry * 1.15];
end

function ico = icone_vide(note)
ico = struct('x', 0.85 + [0 0 0], 'y', 0.5 + [0 0 0], 'cx', [0.85 0.85], 'cy', [0.5 0.5], ...
    'note', note, 'nx', 0.85, 'ny', 0.12);
end

function t = texte_champ(s, montage)
if isfield(s, 'az_lim_deg')
    h = diff(s.az_lim_deg);
    v = diff(s.el_lim_deg);
else
    h = rad2deg(s.fov_h);
    v = rad2deg(s.fov_v);
end
t = sprintf('%s° × %s° · %g Hz', angle_txt(h), angle_txt(v), s.rate);
if strcmp(montage, 'dome'), t = [t ' · dôme']; end
end

function t = texte_prix(s)
if ~isfield(s, 'price_eur') || ~isfinite(s.price_eur)
    t = 'prix ?';
elseif s.price_eur >= 1000
    t = sprintf('%s k€', fr(s.price_eur / 1000, 1));
else
    t = sprintf('%s €', fr(s.price_eur, 0));
end
end

function t = fr(x, nd)
t = strrep(sprintf(['%.' num2str(nd) 'f'], x), '.', ',');
if nd > 0, t = regexprep(t, ',?0+$', ''); end
end

function t = angle_txt(a)
% champ en degrés : entier, sauf les faisceaux étroits (télémètres)
if a < 5, t = strrep(sprintf('%.1f', a), '.', ','); else, t = sprintf('%g', round(a)); end
end

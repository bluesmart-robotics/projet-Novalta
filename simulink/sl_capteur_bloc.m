function [vec, txt, desc] = sl_capteur_bloc(modele, position, lacet, site, defaut)
%SL_CAPTEUR_BLOC  Initialisation du masque d'un bloc capteur (bibliothèque perception_charge_lib).
%
%   [vec, txt, desc] = sl_capteur_bloc(modele, position, lacet, site)
%   [vec, txt, desc] = sl_capteur_bloc(modele, position, lacet, site, defaut)
%   modele   : libellé de la liste « Modèle » du bloc, ou clé du catalogue ('lidar_rs_airy') ;
%              '(aucun capteur)' : emplacement vide, ignoré par le plateau
%   position : [x y z] du capteur sur le plateau [m] (repère plateau : x avant, y gauche, z haut)
%   lacet    : décalage de l'axe de visée vers la gauche [°]
%   site     : site de l'axe [°], + vers le haut. Capteur frontal (LiDAR avant, radar, caméra) :
%              axe de visée. Dôme (Airy, Bpearl) : axe du dôme (-30 = dôme vers l'avant et le bas,
%              -90 = vers le bas). LiDAR 360° : axe de rotation (90 = monté à plat).
%   defaut   : true (ou 'on') : montage par défaut du catalogue (sl_montage_defaut), position,
%              lacet et site sont alors ignorés ; utile pour changer de modèle sans rien régler
%
%   vec  : descripteur [code x y z lacet site] transmis par le signal du bloc ; code = rang du
%          capteur dans sl_catalogue (0 : emplacement vide). Le bloc « Plateau capteurs » empile
%          ces lignes.
%   txt  : texte de l'icône (nom, champ, portée, masse / puissance / prix, pose)
%   desc : description complète (aide du bloc)

if nargin < 5, defaut = false; end
if ischar(defaut) || isstring(defaut), defaut = strcmpi(defaut, 'on'); end
defaut = logical(defaut);
K = sl_catalogue();
C = sensor_catalog();
if (ischar(modele) || isstring(modele)) && strcmp(modele, K.aucun)
    vec = zeros(1, 6);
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
if defaut
    [position, lacet, site] = sl_montage_defaut(K.cles{code});
end
position = double(position(:)).';
if numel(position) ~= 3 || any(~isfinite(position))
    error('sl:position', 'Position du capteur : 3 valeurs [x y z] en mètres');
end
if ~isscalar(lacet) || ~isscalar(site)
    error('sl:angles', 'Lacet et site : une valeur en degrés chacun');
end
vec = [code, position, double(lacet), double(site)];

s = C.(K.cles{code});
champ = texte_champ(s, K.montages{code});
portee = sprintf('ligne %s m · pylône %s m', fr(s.range(3), 0), fr(s.range(2), 0));
budget = sprintf('%s kg · %s W · %s', fr(s.mass, 2), fr(s.power, 1), texte_prix(s));
if any(strcmp(K.montages{code}, {'dome', '360'})), axe = 'axe'; else, axe = 'site'; end
pose = sprintf('%s %s° · lacet %s°', axe, fr(site, 1), fr(lacet, 1));
if defaut, pose = [pose ' (défaut)']; end
txt = sprintf('%s\n%s\n%s\n%s\n%s', K.courts{code}, champ, portee, budget, pose);
desc = sprintf('%s (%s). Champ %s ; portée de détection %s ; %s.', s.label, s.ref, champ, portee, budget);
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

function sl_capteur_rappel(action, blk)
%SL_CAPTEUR_RAPPEL  Rappels du masque des blocs capteurs (réglage facile de l'orientation).
%
%   sl_capteur_rappel('direction', blk)  la liste « Direction » a changé : les curseurs lacet et
%                                        site prennent les valeurs de la direction ; « Montage par
%                                        défaut » remet aussi la position et le roulis du catalogue
%   sl_capteur_rappel('valeur', blk)     un curseur ou une position a changé : si la valeur ne
%                                        correspond plus à la direction choisie, la liste passe sur
%                                        « Réglage libre »
%   sl_capteur_rappel('modele', blk)     le modèle a changé : en montage par défaut, les champs
%                                        prennent le montage du nouveau capteur
%
%   Appelé par les paramètres du masque (voir construire_bibliotheque) ; ne lève jamais d'erreur.

persistent occupe
if strcmp(action, 'liberer'), occupe = false; return, end
if isequal(occupe, true), return, end          % rappel déclenché par un autre rappel
occupe = true;
liberer = onCleanup(@() sl_capteur_rappel('liberer')); %#ok<NASGU>
try
    if nargin < 2, blk = gcb; end
    switch action
        case 'direction', appliquer_direction(blk);
        case 'valeur',    verifier_valeurs(blk);
        case 'modele'
            if strcmp(type_courant(blk), 'defaut'), appliquer_direction(blk); end
    end
catch err
    warning('sl:rappel', 'Réglage du capteur %s : %s', getfullname(blk), err.message);
end
end

% -----------------------------------------------------------------------------------------
function appliquer_direction(blk)
[type, d] = type_courant(blk);
switch type
    case 'defaut'
        cle = cle_modele(blk);
        if isempty(cle), return, end
        [pos, lacet, site] = sl_montage_defaut(cle);
        regler(blk, {'pos_x', num(pos(1)), 'pos_y', num(pos(2)), 'pos_z', num(pos(3)), ...
            'lacet_deg', num(lacet), 'site_deg', num(site), 'roulis_deg', '0'});
    case 'fixe'
        regler(blk, {'lacet_deg', num(d.lacet), 'site_deg', num(d.site)});
end
end

function verifier_valeurs(blk)
[type, d] = type_courant(blk);
if strcmp(type, 'libre'), return, end
v = valeurs(blk);
switch type
    case 'defaut'
        cle = cle_modele(blk);
        if isempty(cle), return, end
        [pos, lacet, site] = sl_montage_defaut(cle);
        attendu = [pos(:).', lacet, site, 0];
        actuel = [v.pos, v.lacet, v.site, v.roulis];
    case 'fixe'
        attendu = [d.lacet, d.site];
        actuel = [v.lacet, v.site];
end
if any(~isfinite(actuel)) || any(abs(actuel - attendu) > 1e-6)
    P = sl_directions();
    regler(blk, {'direction', P(strcmp({P.type}, 'libre')).libelle});
end
end

function [type, d] = type_courant(blk)
P = sl_directions();
i = find(strcmp({P.libelle}, get_param(blk, 'direction')), 1);
if isempty(i), i = find(strcmp({P.type}, 'libre'), 1); end
d = P(i);
type = d.type;
end

function cle = cle_modele(blk)
K = sl_catalogue();
cle = '';
i = find(strcmp(K.libelles, get_param(blk, 'modele')), 1);
if ~isempty(i), cle = K.cles{i}; end
end

function v = valeurs(blk)
v.pos = [lire(blk, 'pos_x'), lire(blk, 'pos_y'), lire(blk, 'pos_z')];
v.lacet = lire(blk, 'lacet_deg');
v.site = lire(blk, 'site_deg');
v.roulis = lire(blk, 'roulis_deg');
end

function x = lire(blk, nom)
x = str2double(get_param(blk, nom));     % NaN si c'est une expression ou une variable
end

function regler(blk, pv)
% n'écrit que ce qui change (évite des rappels inutiles)
garde = true(1, numel(pv) / 2);
for k = 1:2:numel(pv)
    garde((k + 1) / 2) = ~strcmp(get_param(blk, pv{k}), pv{k + 1});
end
idx = reshape([find(garde) * 2 - 1; find(garde) * 2], 1, []);
if ~isempty(idx), set_param(blk, pv{idx}); end
end

function t = num(x)
t = sprintf('%g', round(x * 1000) / 1000);
end

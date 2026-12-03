function C = classes_scene()
%CLASSES_SCENE  Classes d'objets des scènes drone (forêt, chantier BTP).
%
%   C(k).nom           libellé
%   C(k).reflectivite  réflectivité diffuse supposée à 905/940 nm (0–1) – hypothèses
%                      à ajuster : le feuillage est très réfléchissant dans le proche IR,
%                      les câbles (alu oxydé, gaine noire) le sont peu.
%   C(k).opacite       probabilité qu'un rayon soit arrêté (< 1 : feuillage poreux)
%   C(k).couleur       couleur RVB des figures
%   C(k).critique      obstacle dangereux pour la charge en vol (statistiques)

noms = {'Sol', 'Tronc', 'Feuillage', 'Branche', 'Câble', 'Béton / bâtiment', ...
        'Grue', 'Échafaudage / acier', 'Engin / matériel', 'Poteau / mât'};
rho  = [0.20 0.30 0.45 0.30 0.10 0.35 0.45 0.35 0.40 0.30];
opac = [1    1    0.6  1    1    1    1    1    1    1   ];
coul = [0.62 0.58 0.50;   % sol
        0.45 0.28 0.12;   % tronc
        0.30 0.68 0.30;   % feuillage
        0.70 0.55 0.20;   % branche
        0.90 0.05 0.05;   % câble
        0.45 0.55 0.75;   % béton
        1.00 0.60 0.00;   % grue
        0.60 0.25 0.80;   % échafaudage
        0.05 0.60 0.65;   % engin
        0.25 0.25 0.25];  % poteau
crit = [false true false true true true true true true true];

C = struct('nom', noms, 'reflectivite', num2cell(rho), 'opacite', num2cell(opac), ...
           'couleur', num2cell(coul, 2).', 'critique', num2cell(crit));
end

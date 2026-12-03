function [az, el] = grille_lidar(L)
%GRILLE_LIDAR  Directions des rayons (en degrés) d'un LiDAR du tableau.
%
%   [az, el] = grille_lidar(L)   avec L = un élément de charger_capteurs()
%
%   Renvoie deux matrices nEl x nAz (nuage organisé : une ligne par faisceau,
%   du haut vers le bas ; une colonne par pas d'azimut). Grille uniforme :
%     - azimut    : pas = L.sim.AzimuthResolution entre L.sim.AzimuthLimits
%     - élévation : L.sim.NbLignes faisceaux entre L.sim.ElevationLimits,
%                   ou pas = L.sim.ElevationResolution si le nombre de lignes
%                   est inconnu.
%   Repère capteur : x avant (azimut 0°), y gauche (azimut +90°), z haut.
%
%   Pour les capteurs à répartition verticale non uniforme (Ruby Plus,
%   Helios 32), la grille utilise la résolution moyenne : remplacer elv par
%   la table d'angles réelle du constructeur si besoin.

s = L.sim;
azLim = s.AzimuthLimits;
elLim = s.ElevationLimits;
if any(~isfinite([azLim elLim s.AzimuthResolution]))
    error('grille_lidar:incomplet', ...
        'Paramètres de simulation incomplets pour %s (compléter la feuille LiDAR).', L.id);
end

largeur = azLim(2) - azLim(1);
nAz = max(1, round(largeur / s.AzimuthResolution));
if largeur >= 360 - 1e-6
    azv = azLim(1) + (0:nAz-1) * (largeur / nAz);   % tour complet : pas de doublon à ±180°
else
    azv = linspace(azLim(1), azLim(2), nAz + 1);
end

if isfinite(s.NbLignes) && s.NbLignes >= 2
    nEl = s.NbLignes;
else
    nEl = max(2, round((elLim(2) - elLim(1)) / s.ElevationResolution) + 1);
end
elv = linspace(elLim(2), elLim(1), nEl).';

[az, el] = meshgrid(azv, elv);
end

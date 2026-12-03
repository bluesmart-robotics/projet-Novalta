function [vec, txt] = sl_scene_bloc(libelle, altitude)
%SL_SCENE_BLOC  Initialisation du masque du bloc « Scène ».
%   vec = [code altitude] : code = rang de la scène dans sl_scenes ; altitude de la charge [m]
%   (NaN : altitude prévue par la scène, 18 m pour le chantier BTP, 22 m pour la forêt).
S = sl_scenes();
code = find(strcmp({S.nom}, libelle), 1);
if isempty(code)
    error('sl:scene', 'Scène inconnue : %s (voir sl_scenes)', string(libelle));
end
if ~isscalar(altitude) || ~isnumeric(altitude)
    error('sl:altitude', 'Altitude de la charge : une valeur en mètres (NaN = valeur de la scène)');
end
vec = [code, double(altitude)];
txt = sprintf('Scène\n%s', S(code).court);
if isfinite(altitude)
    txt = sprintf('%s\ncharge à %g m', txt, altitude);
end
end

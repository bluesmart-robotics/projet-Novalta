function S = sl_scenes()
%SL_SCENES  Scènes 3D du bloc « Scène » (reprises de l'étude LiDAR, dossier lidar_study).
%   S(k).nom      libellé de la liste du bloc
%   S(k).court    nom court pour les figures
%   S(k).fabrique fonction qui construit la scène (scene_btp, scene_foret)
%   Pour ajouter une scène : écrire scene_xxx.m sur le modèle de scene_btp, l'ajouter ici,
%   puis relancer construire_bibliotheque.
S = struct( ...
    'nom',      {'Chantier BTP (ligne électrique, grue, bâtiment, arbres)', 'Forêt'}, ...
    'court',    {'chantier BTP', 'forêt'}, ...
    'fabrique', {@scene_btp, @scene_foret});
end

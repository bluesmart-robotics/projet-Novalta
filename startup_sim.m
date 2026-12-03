%STARTUP_SIM  Prépare la session MATLAB pour le simulateur de perception (charge instrumentée).
%   À lancer une fois depuis la racine du projet :  >> startup_sim
%   Ajoute au chemin les dossiers de code (init, functions, scenarios, evaluation, tests) et
%   l'étude LiDAR RoboSense (lidar_study : lecture du tableau, scènes 3D forêt / BTP),
%   et les blocs Simulink d'exploration des architectures (simulink : perception_charge_lib).
%   Le dossier _archive (dynamique de l'essaim, ancienne étude capteurs sur drones) n'est PAS
%   ajouté : il ne sert plus à la chaîne de perception.

racine_sim = fileparts(mfilename('fullpath'));
dossiers = {'init', 'functions', 'scenarios', 'evaluation', 'tests', 'lidar_study', 'simulink'};
for k_dossier = 1:numel(dossiers)
    addpath(genpath(fullfile(racine_sim, dossiers{k_dossier})));
end
% MATLAB installé à la racine du même disque (matlabroot = B:\) : le projet est alors vu comme un
% dossier de « toolbox » dont le contenu est mis en cache ; sans ceci, les NOUVEAUX fichiers .m
% sont ignorés jusqu'au redémarrage.
if startsWith(lower(racine_sim), lower(matlabroot)), rehash toolbox; end
fprintf('Simulateur prêt (racine : %s)\n', racine_sim);
clear k_dossier dossiers

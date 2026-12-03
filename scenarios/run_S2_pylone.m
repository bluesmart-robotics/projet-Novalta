%% S2 - Pylône et lignes haute tension en croisière (forêt, mission incendie)
% Le plateau porte-capteurs (la charge) traverse la forêt vers l'Est à 50 km/h, à une altitude qui
% coupe une portée de ligne HT ; un pylône passe à 25 m du trajet. Trajectoire imposée, rien n'est évité :
% on mesure ce que la perception voit, quand, et avec quelle marge.
% Détails du scénario : scenario_config('S2').
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_S2_pylone
ARCH = 'C';      % 'A', 'B', 'C' (retenue) ou 'D' (sensor_architecture), montée sur le plateau
FUMEE = 0;       % 0 : air clair ; 0,7 : fumée dense partout (en plus du panache de l'incendie)
NUIT = 0;        % 1 : de nuit
if ~exist('init_platform', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end
R_S2 = run_perception_scenario(scenario_config('S2', 'arch', ARCH, 'smoke', FUMEE, 'night', NUIT));
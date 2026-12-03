%% S3b - Oiseaux (mer) : vol de goélands lents et erratiques
% Huit goélands (6 à 12 m/s) croisent ou longent la route de l'essaim ; mât d'éolienne à
% 35 m du trajet. Suivi IMM. Détails : scenario_config('S3b').
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_S3b_oiseaux
ARCH = 'C';      % architecture retenue (capteurs sur le plateau)
FILTRE = 'imm';
if ~exist('init_platform', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end
R_S3b = run_perception_scenario(scenario_config('S3b', 'arch', ARCH, 'filter', FILTRE));
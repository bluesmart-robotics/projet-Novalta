%% S3 - Drone intrus lent (montagne, chantier)
% Un drone tiers (10 m/s, plus lent que l'essaim) arrive du Nord en route de collision ; un
% second drone tourne en attente à l'écart. Suivi IMM. Détails : scenario_config('S3').
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_S3_intrus
ARCH = 'C';      % architecture retenue (capteurs sur le plateau)
FILTRE = 'imm';  % 'cv' ou 'imm'
if ~exist('init_platform', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end
R_S3 = run_perception_scenario(scenario_config('S3', 'arch', ARCH, 'filter', FILTRE));
%% SU - Scénario unique (Novalta 16/12) : forêt avec ligne HT, puis arrivée sur le chantier
% Le plateau porte-capteurs (la charge) part de x = 100 m vers l'Est à 50 km/h, en palier à 51,8 m :
%   - x ≈ 400 m : ligne HT (3 conducteurs coupent la route, pylône à 25 m du trajet) ;
%   - x ≈ 700 m : chantier dans la clairière : flèche de grue qui coupe la route (menace),
%     mât de grue à 18 m du trajet, bâtiment et engins sous la trajectoire.
% Jour, sans fumée. Oiseaux, incendie, nuit : hors étude (options gardées dans S2, S3, S3b).
% Détails : scenario_config('SU'), init_world('foret_chantier'), docs/scenario_unique.md.
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_SU
ARCH = 'LIDAR_AIRY+cam_rpi_gs6@0@-10+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10';   % base 09/12 (Airy + 3 × GS 6 mm)
FILTRE = 'cv';   % 'cv' ou 'imm'
if ~exist('init_platform', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end
R_SU = run_perception_scenario(scenario_config('SU', 'arch', ARCH, 'filter', FILTRE));

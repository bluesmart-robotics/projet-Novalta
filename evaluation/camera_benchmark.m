function [T, Ts] = camera_benchmark(varargin)
%CAMERA_BENCHMARK  Compare les caméras, thermiques, événementielles et télémètres du tableau sur
%   les scénarios du simulateur (sans pisteur), seuls puis dans les architectures légères V1 à V7.
%
%   [T, Ts] = camera_benchmark()
%   [T, Ts] = camera_benchmark('cameras', {'cam_rpi_gs16', 'telem_tf03_180'}, 'scenarios', {'S2'})
%   [T, Ts] = camera_benchmark('smoke', 0.7)                   même banc en fumée 0,7
%
%   Même banc que lidar_benchmark et radar_benchmark (mêmes métriques : distance de 1re détection
%   de chaque menace, préavis maximal, fréquence de détection) : chaque capteur de la feuille
%   « Caméras » de docs\specs_capteurs_lidar_camera.xlsx est monté SEUL (architecture
%   'CAM_<ID>' ou 'TELEM_<ID>', montage par défaut du catalogue), à côté des architectures de
%   référence. Pose vraie, pas de suivi : aucune toolbox nécessaire. Par défaut, références :
%   l'Airy seul, les architectures légères V1 à V7 et C_ARS548 (référence lourde).
%   Résultats : evaluation\camera_benchmark\camera_benchmark_details.csv, _synthese.csv et .png.
%   Toutes les options de lidar_benchmark sont acceptées ('ref', 'scenarios', 'smoke', 'save'...).
%
%   Niveau détection en Monte-Carlo (4 graines, fumée comprise) : run_camera_detection_study,
%   puis mc_summary('cameras_detection'). Voir docs\cameras_reelles.md.
o = {'lidars', 'aucun', 'radars', {}, 'cameras', 'tous', ...
    'ref', [{'LIDAR_AIRY'}, camera_variants('legeres'), {'C_ARS548'}], 'nom', 'camera_benchmark'};
[T, Ts] = lidar_benchmark(o{:}, varargin{:});
end

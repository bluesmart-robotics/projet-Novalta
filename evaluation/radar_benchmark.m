function [T, Ts] = radar_benchmark(varargin)
%RADAR_BENCHMARK  Compare les radars du tableau sur les scénarios du simulateur (sans pisteur).
%
%   [T, Ts] = radar_benchmark()
%   [T, Ts] = radar_benchmark('radars', {'radar_ars548', 'radar_mr72'}, 'scenarios', {'S2'})
%   [T, Ts] = radar_benchmark('smoke', 0.7)                       même banc en fumée 0,7
%
%   Même banc que lidar_benchmark (mêmes métriques : distance de 1re détection de chaque
%   menace, préavis maximal, fréquence de détection) : chaque radar de la feuille « Radar » de
%   docs\specs_capteurs_lidar_camera.xlsx est monté SEUL (architecture 'RADAR_<ID>'), à côté
%   des architectures de référence. Pose vraie, pas de suivi : aucune toolbox nécessaire.
%   Par défaut, références C (radar générique) et C_ARS548 (C avec le radar Continental).
%   Résultats : evaluation\radar_benchmark\radar_benchmark_details.csv, _synthese.csv et .png.
%   Toutes les options de lidar_benchmark sont acceptées ('ref', 'scenarios', 'smoke', 'save'...).
%
%   Chaîne complète (localisation, suivi, alerte, Monte-Carlo) : run_mc_campaign('radars') et
%   run_mc_campaign('mixtes'), puis mc_summary (voir docs\radars_reels.md).
o = {'lidars', 'aucun', 'radars', 'tous', 'ref', {'C', 'C_ARS548'}, 'nom', 'radar_benchmark'};
[T, Ts] = lidar_benchmark(o{:}, varargin{:});
end

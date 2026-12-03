function [noms, radars] = radar_variants(liste)
%RADAR_VARIANTS  Listes d'architectures pour les campagnes radar.
%
%   [noms, radars] = radar_variants()            C avec chaque radar réel (radar avant seul changé)
%   noms = radar_variants('mixtes')              architectures radar / mixtes R1 à R4 (+ C_ARS548)
%   noms   : noms d'architecture (sensor_architecture) ; le premier est la référence
%   radars : (liste par défaut) nom du radar avant dans sensor_catalog, dans le même ordre
%   Listes utilisées par run_mc_campaign('radars' | 'mixtes'), mc_summary,
%   run_radar_detection_study et les tests. Pour comparer d'autres architectures, modifier ces
%   listes : n'importe quel nom accepté par sensor_architecture convient (C_<ID>, R1, L2,
%   'C_ARS548+radar_mr72@90'...). Un nouveau radar : une ligne dans la feuille « Radar » du
%   classeur, make_radar_catalog, puis une ligne ici.
if nargin < 1 || isempty(liste), liste = 'radars'; end
switch lower(liste)
    case 'radars'
        L = {'C',            'radar_77g';            % générique « classe ARS548 / smartmicro » (référence)
             'C_ARS548',     'radar_ars548';         % Continental ARS 548 RDI
             'C_DRV152',     'radar_drv152';         % smartmicro DRVEGRD 152
             'C_DRV169',     'radar_drv169';         % smartmicro DRVEGRD 169 (grand angle)
             'C_MR72',       'radar_mr72';           % Nanoradar MR72
             'C_IWR6843',    'radar_iwr6843';        % TI IWR6843AOP
             'C_ECHOFLIGHT', 'radar_echoflight'};    % Echodyne EchoFlight
        noms = L(:, 1).';
        radars = L(:, 2).';
    case 'mixtes'
        noms = {'C_ARS548', 'R1', 'R2', 'R3', 'R4'};  % référence : C avec l'ARS 548
        radars = {};
    otherwise
        error('radar_variants:liste', 'Liste inconnue : %s (radars | mixtes)', liste);
end
end

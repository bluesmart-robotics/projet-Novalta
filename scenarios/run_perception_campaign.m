function run_perception_campaign(scenario, condition, archs)
%RUN_PERCEPTION_CAMPAIGN  Campagne de perception : architectures A/B/C/D sur S2 (clair, fumée,
%   nuit), S3 et S3b. Chaque appel ajoute ses résultats à evaluation\campagne_perception.mat ;
%   campaign_summary affiche le tableau récapitulatif et trace la figure.
%
%   run_perception_campaign('S2', 'clair', 'ABCD')    condition : 'clair' | 'fumee' | 'nuit'
%   run_perception_campaign('S3', 'clair', 'AB')
%   run_perception_campaign('reset')                  efface les résultats accumulés
%   Capteurs sur le plateau (trajectoire imposée, pas de dynamique des drones).
dossier = fullfile(fileparts(mfilename('fullpath')), '..', 'evaluation');
fichier = fullfile(dossier, 'campagne_perception.mat');
if strcmpi(scenario, 'reset')
    res = struct('scenario', {}, 'condition', {}, 'arch', {}, 'M', {}); %#ok<NASGU>
    save(fichier, 'res'); return
end
if nargin < 2, condition = 'clair'; end
if nargin < 3, archs = 'ABCD'; end
switch condition
    case 'clair', sm = 0; nu = 0;
    case 'fumee', sm = 0.7; nu = 0;
    case 'nuit',  sm = 0; nu = 1;
    otherwise, error('run_perception_campaign:condition', 'Condition inconnue : %s', condition);
end
if exist(fichier, 'file'), S_ = load(fichier); res = S_.res;
else, res = struct('scenario', {}, 'condition', {}, 'arch', {}, 'M', {}); end
for a = archs
    cfg = scenario_config(scenario, 'arch', a, 'smoke', sm, 'night', nu);
    cfg.figures = (a == 'C');                     % figures pour l'architecture retenue
    R = run_perception_scenario(cfg);
    k = find(strcmp({res.scenario}, scenario) & strcmp({res.condition}, condition) & [res.arch] == a);
    e = struct('scenario', scenario, 'condition', condition, 'arch', a, 'M', R.M);
    if isempty(k), res(end+1) = e; else, res(k) = e; end %#ok<AGROW>
    save(fichier, 'res');
end
end
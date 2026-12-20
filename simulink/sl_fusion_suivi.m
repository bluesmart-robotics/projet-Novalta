function [R, y] = sl_fusion_suivi(A, opt)
%SL_FUSION_SUIVI  Chaîne complète de fusion et de suivi pour une architecture du plateau Simulink.
%
%   [R, y] = sl_fusion_suivi(A, opt)
%   A   : architecture (sl_architecture(D) depuis le signal « Plateau capteurs », ou
%         sensor_architecture('V8'), ou un nom d'architecture)
%   opt : choix des algorithmes (bloc « Fusion et suivi », SL_FusionSuivi) ; défauts entre parenthèses
%     scenario ('SU') : 'SU' | 'S2' | 'S3' | 'S3b' (scenario_config)
%     duree (0 : durée du scénario) [s]
%     nav ('estimee') : 'estimee' (EKF insfilterMARG, IMU + GNSS) | 'vraie' (pose exacte)
%     assoc ('gnn') : 'gnn' (trackerGNN) | 'jpda' (trackerJPDA)
%     filtre ('cv') : 'cv' (EKF vitesse constante) | 'imm' (IMM vitesse constante / accélération / virage)
%     mode ('central') : 'central' (1 pisteur) | 'decentral' (1 pisteur par capteur + trackFuser)
%     classe ('toolbox') : 'toolbox' (fusion de classe Bayes dans le pisteur) | 'aucune'
%     camera ('guidee') : 'guidee' (étiquette caméra portée par l'objet mesuré par le LiDAR) | 'groupe'
%     identite ('pisteur') : 'pisteur' | 'a_posteriori' (version du 09/12)
%     gate (50), confirm ([3 5]), delete ([20 25]), eps (2,5 m), seed (7), figures (true), verbose (true)
%   Combinaisons non prises en charge, corrigées avec un avertissement : la fusion de classe dans le
%   pisteur demande GNN en mode centralisé (sinon 'aucune', identité 'a_posteriori').
%   R : sortie de run_perception_scenario (pistes R.TR, identité R.TI, métriques R.M et R.I).
%   y : [menaces identifiées à >= 40 m, menaces, préavis minimal (s), fausses alertes (pistes)].
if nargin < 2, opt = struct(); end
def = struct('scenario', 'SU', 'duree', 0, 'nav', 'estimee', 'assoc', 'gnn', 'filtre', 'cv', ...
    'mode', 'central', 'classe', 'toolbox', 'camera', 'guidee', 'identite', 'pisteur', ...
    'gate', 50, 'confirm', [3 5], 'delete', [20 25], 'eps', 2.5, 'seed', 7, 'figures', true, 'verbose', true);
fn = fieldnames(def); for k = 1:numel(fn), if ~isfield(opt, fn{k}), opt.(fn{k}) = def.(fn{k}); end, end
if ischar(A) || isstring(A), A = sensor_architecture(char(A)); end
if ~isfield(A, 'computer') || isempty(A.computer), A.computer = choisir_calculateur(A); end
if ~isfield(A, 'label'), A.label = 'Plateau Simulink'; end

classe = opt.classe; identite = opt.identite;
if strcmp(classe, 'toolbox') && ~(strcmp(opt.assoc, 'gnn') && strcmp(opt.mode, 'central'))
    warning('sl_fusion_suivi:classe', ['Fusion de classe dans le pisteur : GNN centralisé seulement. ' ...
        'Identité calculée après le suivi (a posteriori).']);
    classe = 'aucune';
end
if strcmp(classe, 'aucune') && strcmp(identite, 'pisteur'), identite = 'a_posteriori'; end

cfg = scenario_config(opt.scenario, 'seed', opt.seed, 'filter', opt.filtre, 'assoc', opt.assoc, ...
    'mode', opt.mode, 'nav', double(strcmp(opt.nav, 'estimee')), 'figures', opt.figures);
cfg.arch = A;
if opt.duree > 0, cfg.T = opt.duree; end
cfg.name = sprintf('%s_%s_%s_%s', cfg.name, opt.assoc, opt.filtre, opt.mode);
cfg.verbose = opt.verbose;
cfg.tracker = struct('class_fusion', classe, 'cam_mode', opt.camera, 'gate', opt.gate, ...
    'confirm', opt.confirm, 'delete', opt.delete, 'eps', opt.eps);
cfg.identite = identite;
if opt.verbose
    fprintf(['\n===== Fusion et suivi : %s, %s =====\n  navigation %s ; association %s ; filtre %s ; ' ...
        'fusion %s ; classe %s ; caméra %s ; identité %s\n'], opt.scenario, A.label, opt.nav, ...
        upper(opt.assoc), upper(opt.filtre), opt.mode, classe, opt.camera, identite);
end
R = run_perception_scenario(cfg);
pre = [R.M.menaces.preavis];
y = [R.I.n_ok, R.I.n, min([pre(isfinite(pre)), NaN]), R.M.fausses_alertes_pistes];
end

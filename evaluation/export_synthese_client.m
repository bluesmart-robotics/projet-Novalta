function X = export_synthese_client(fichier)
%EXPORT_SYNTHESE_CLIENT  Chiffres de synthèse pour la présentation client (JSON).
%
%   X = export_synthese_client()            écrit evaluation\synthese_client.json
%   Rassemble : campagne des architectures A/B/C/D (run_perception_campaign, campaign_summary),
%   Monte-Carlo des variantes de C et des algorithmes (run_mc_campaign, mc_summary) et budgets
%   (sensor_budget). Ce sont les seuls chiffres repris dans la présentation.
racine = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1, fichier = fullfile(racine, 'evaluation', 'synthese_client.json'); end
% --- architectures A/B/C/D, par scénario
L = load(fullfile(racine, 'evaluation', 'campagne_perception.mat'), 'res');
X.arch = struct([]);
for r = L.res
    m = r.M.menaces;
    e.arch = r.arch; e.cas = [r.scenario '_' r.condition];
    if isempty(m)
        e.d_det_med = NaN; e.ta_min = NaN; e.frac_det = 0;
    else
        dd = [m.d_det]; ta = [m.temps_alerte]; ta(~isfinite(ta)) = 0;
        e.d_det_med = median(dd(isfinite(dd))); e.ta_min = min(ta); e.frac_det = mean(isfinite(dd));
    end
    e.fa = r.M.fausses_alertes_pistes; e.rms = r.M.rms_pos;
    X.arch = [X.arch, e];
end
% --- localisation du plateau (archi C, drone intrus S3) : pose estimée vs pose vraie
k = find(strcmp({L.res.scenario}, 'S3') & strcmp({L.res.condition}, 'clair') & [L.res.arch] == 'C', 1);
M = L.res(k).M;
cfg = scenario_config('S3', 'nav', 0); cfg.figures = false; cfg.verbose = false;
R0 = run_perception_scenario(cfg);
X.nav = struct('pos', M.nav_rms_pos, 'yaw', rad2deg(M.nav_rms_yaw), 'rms_est', M.rms_pos, 'rms_vraie', R0.M.rms_pos);
% --- budgets
for a = {'A', 'B', 'C', 'D', 'C_LARGE', 'C4_EXT', 'C4_2R'}
    b = sensor_budget(a{1}, 0, false);
    X.budget.(a{1}) = struct('kg', b.platform_mass, 'W', b.platform_power, 'az', b.az_coverage, ...
        'range', b.range_fused, 'range_smoke', b.range_smoke, 'range_night', b.range_night);
end
b = sensor_budget('C', 1, false);
X.budget.C_L360 = struct('kg', b.platform_mass, 'W', b.platform_power, 'az', b.az_coverage_any, ...
    'range', b.range_fused, 'range_smoke', b.range_smoke, 'range_night', b.range_night);
% --- Monte-Carlo
X.mc_capteurs = mc_summary('capteurs', true);
X.mc_algos = mc_summary('algos', true);
fid = fopen(fichier, 'w'); fprintf(fid, '%s', jsonencode(X, 'PrettyPrint', true)); fclose(fid);
fprintf('Synthèse écrite : %s\n', fichier);
end

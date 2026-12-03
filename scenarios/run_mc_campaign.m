function restant = run_mc_campaign(campagne, budget_s, worker, n_workers)
%RUN_MC_CAMPAIGN  Petites campagnes Monte-Carlo (graines fixées) pour le choix des capteurs et
%   des algorithmes. Chaque tirage est sauvé dans evaluation\mc\<campagne>\<clé>.mat ; un appel
%   reprend là où le précédent s'est arrêté (les tirages déjà faits sont sautés), et s'arrête de
%   lui-même au-delà de budget_s secondes : on peut donc la lancer par tranches courtes.
%
%   restant = run_mc_campaign('capteurs')          variantes de l'architecture C (doc choix_capteurs)
%   restant = run_mc_campaign('algos')             GNN/JPDA, CV/IMM, centralisé/décentralisé
%   restant = run_mc_campaign('radars')            C avec chaque radar réel (radar_variants)
%   restant = run_mc_campaign('mixtes')            architectures radar / mixtes R1 à R4
%                                                  (radar_variants('mixtes'), docs\radars_reels.md)
%   restant = run_mc_campaign(campagne, 240, w, n) tranche de 240 s, travailleur w sur n (en parallèle)
%   restant : nombre de tirages qui restent à faire. Synthèse : mc_summary(campagne).
%   Les détections sont mises en cache (dossier temporaire, hors OneDrive) et partagées entre variantes.
%   Capteurs sur le plateau (trajectoire imposée) depuis le 26/11/2026 ; les résultats de
%   l'ancienne campagne (capteurs sur les drones) sont dans _archive\etude_capteurs_drones.
if nargin < 2 || isempty(budget_s), budget_s = 240; end
if nargin < 3, worker = 1; n_workers = 1; end
racine = fileparts(fileparts(mfilename('fullpath')));
dossier = fullfile(racine, 'evaluation', 'mc', campagne);
if ~exist(dossier, 'dir'), mkdir(dossier); end
cache = fullfile(tempdir, 'novalta_mc_cache');
if ~exist(cache, 'dir'), mkdir(cache); end
jobs = mc_jobs(campagne);
[~, ~, grp] = unique({jobs.dkey}, 'stable');        % un même jeu de détections -> un seul travailleur
t0 = tic;
for q = 1:numel(jobs)
    J = jobs(q);
    if mod(grp(q) - 1, n_workers) + 1 ~= worker, continue, end
    f = fullfile(dossier, [J.key '.mat']);
    if isfile(f), continue, end
    if toc(t0) > budget_s, break, end
    if startsWith(J.variante, 'DEC') && toc(t0) > 5, continue, end   % long : seulement en début d'appel
    cfg = scenario_config(J.scenario, J.opts{:});
    cfg.figures = false; cfg.verbose = false; cfg.window = J.window;
    fd = fullfile(cache, ['D_' J.dkey '.mat']);
    if isfile(fd), L = load(fd); cfg.D = L.D; end
    tj = tic;
    evalc('R = run_perception_scenario(cfg);');     % sorties détaillées masquées
    if ~isfile(fd), D = R.D; sauve_(fd, 'D', D); end
    r = resume_mc(J, R); %#ok<NASGU>
    save(f, 'r');
    fprintf('%-34s %5.1f s\n', J.key, toc(tj));
end
fait = 0;
for q = 1:numel(jobs), fait = fait + isfile(fullfile(dossier, [jobs(q).key '.mat'])); end
restant = numel(jobs) - fait;
fprintf('RESTANT %d / %d\n', restant, numel(jobs));
end

% -----------------------------------------------------------------------------------
function jobs = mc_jobs(campagne)
jobs = struct('key', {}, 'scenario', {}, 'cond', {}, 'variante', {}, 'seed', {}, 'opts', {}, ...
    'window', {}, 'dkey', {}, 'arch', {}, 'lidar360', {});
switch campagne
    case 'capteurs'
        % variantes : nom, architecture, LiDAR 360° sous le plateau
        V = {'C', 'C', 0; 'C_LARGE', 'C_LARGE', 0; 'C4_EXT', 'C4_EXT', 0; 'C4_2R', 'C4_2R', 0; ...
             'C_L360', 'C', 1};
        cas = {'S2', 'clair'; 'S2', 'fumee'; 'S3', 'clair'; 'S3b', 'clair'};
        graines = 1:4;
        for g = graines, for c = 1:size(cas, 1), for v = 1:size(V, 1)
            jobs(end+1) = job(cas{c, 1}, cas{c, 2}, V{v, 1}, g, V{v, 2}, V{v, 3}, {}, []); %#ok<AGROW>
        end, end, end
    case {'radars', 'mixtes'}
        % Une variante = une architecture (liste modifiable dans radar_variants) ; mêmes cas et
        % graines que 'capteurs' : les résultats sont directement comparables
        noms = radar_variants(campagne);
        cas = {'S2', 'clair'; 'S2', 'fumee'; 'S3', 'clair'; 'S3b', 'clair'};
        graines = 1:4;
        for g = graines, for c = 1:size(cas, 1), for v = 1:numel(noms)
            jobs(end+1) = job(cas{c, 1}, cas{c, 2}, noms{v}, g, noms{v}, 0, {}, []); %#ok<AGROW>
        end, end, end
    case 'algos'
        A = {'GNN_CV', {'filter', 'cv'}; 'GNN_IMM', {'filter', 'imm'}; 'JPDA_IMM', {'filter', 'imm', 'assoc', 'jpda'}};
        % décentralisé (1 pisteur par capteur + fusion de pistes) : coûteux, sur une fenêtre autour
        % des menaces, comparé au centralisé sur la MÊME fenêtre
        F = {'S3', [4 24]; 'S3b', [5 22]};
        for c = 1:size(F, 1), for g = 1:3
            jobs(end+1) = job(F{c, 1}, 'clair', 'DEC_GNN_IMM_fen', g, 'C', 0, {'filter', 'imm', 'mode', 'decentral'}, F{c, 2}); %#ok<AGROW>
            jobs(end+1) = job(F{c, 1}, 'clair', 'CEN_GNN_IMM_fen', g, 'C', 0, {'filter', 'imm'}, F{c, 2}); %#ok<AGROW>
        end, end
        cas = {'S3', 1:8; 'S3b', 1:8; 'S2', 1:4};
        for c = 1:size(cas, 1), for g = cas{c, 2}, for a = 1:size(A, 1)
            jobs(end+1) = job(cas{c, 1}, 'clair', A{a, 1}, g, 'C', 0, A{a, 2}, []); %#ok<AGROW>
        end, end, end
    otherwise
        error('run_mc_campaign:campagne', 'Campagne inconnue : %s (capteurs | radars | mixtes | algos)', campagne);
end
end

function J = job(scen, cond, var, g, arch, lidar360, algo, fen)
sm = 0; if strcmp(cond, 'fumee'), sm = 0.7; end
opts = [{'arch', arch, 'lidar360', lidar360, 'seed', g, 'smoke', sm}, algo];
if ~strcmp(scen, 'S2'), opts = [opts, {'scene', g}]; end   % géométrie tirée (cap de l'intrus, oiseaux)
J = struct('key', sprintf('%s_%s_%s_s%02d', scen, cond, var, g), 'scenario', scen, 'cond', cond, ...
    'variante', var, 'seed', g, 'opts', {opts}, 'window', fen, ...
    'dkey', sprintf('plat_%s_%s_%s_l%d_s%02d', scen, cond, arch, lidar360, g), ...
    'arch', arch, 'lidar360', lidar360);
end

function r = resume_mc(J, R)
M = R.M; m = M.menaces;
r = struct('key', J.key, 'scenario', J.scenario, 'cond', J.cond, 'variante', J.variante, 'seed', J.seed);
dd = [m.d_det]; ta = [m.temps_alerte]; ta(~isfinite(ta)) = 0;   % pas d'alerte -> 0 s
fr = [m.freq];
r.n_menaces = numel(m);
r.frac_det = mean(isfinite(dd));
r.d_det_med = med_(dd(isfinite(dd))); dd(~isfinite(dd)) = 0; r.d_det_min = min([dd, NaN]);
r.ta_med = med_(ta); r.ta_min = min([ta, NaN]);
r.ok22 = mean(ta >= 30/13.9 - 1e-6); r.ok7 = mean(ta >= 100/13.9 - 1e-6);
r.freq_med = med_(fr);
r.fantomes = M.fa_fantomes; r.fa_proximite = M.fa_proximite;
r.fausses_pistes = M.fausses_pistes; r.ruptures = M.ruptures;
r.rms_pos = M.rms_pos; r.rms_vel = M.rms_vel; r.pred1 = M.pred1; r.pred3 = M.pred3;
r.gospa = M.gospa; r.cpu_ms = M.cpu_ms;
B = sensor_budget(J.arch, J.lidar360, false);
r.kg_plateau = B.platform_mass; r.W_plateau = B.platform_power;
r.menaces = rmfield(m, intersect(fieldnames(m), {'ok_dist30', 'ok_dist100', 'ok_freq', 'ok_alerte', 'ok_alerte7'}));
end

function v = med_(x)
if isempty(x), v = NaN; else, v = median(x); end
end

function sauve_(f, nom, val)
% écriture atomique (plusieurs travailleurs MATLAB peuvent partager le cache)
s.(nom) = val; tmp = [f '.' num2str(matlabProcessID) '.tmp.mat'];
save(tmp, '-struct', 's');
if ~isfile(f), movefile(tmp, f, 'f'); else, delete(tmp); end
end

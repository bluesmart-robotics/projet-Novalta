function restant = run_camera_detection_study(budget_s, graines)
%RUN_CAMERA_DETECTION_STUDY  Architectures légères avec caméras réelles AU NIVEAU DÉTECTION (sans pisteur).
%
%   restant = run_camera_detection_study()              tranche de 240 s, graines 1:4
%   restant = run_camera_detection_study(budget_s, graines)
%   Synthèse : mc_summary('cameras_detection')  (tableau, CSV, figure).
%
%   Ne demande PAS la Sensor Fusion and Tracking Toolbox : pose VRAIE du plateau (pas d'IMU ni
%   de GNSS simulés) et pas de suivi. Même démarche que run_radar_detection_study, mais TOUTE
%   l'architecture est simulée (Airy par lancer de rayons, caméras et télémètres au niveau objet).
%
%   Variantes : camera_variants (l'Airy seul, V1 à V7, C_ARS548). Mêmes cas et graines que la
%   campagne radar : S2 ligne HT en air clair et en fumée 0,7, S3 drone intrus, S3b oiseaux
%   (Safran : la fumée et la nuit ne sont pas prioritaires ; le cas fumée est gardé pour info).
%   Pour chaque MENACE (objet qui entre dans l'enveloppe, même définition que perception_metrics) :
%     d_det  distance horizontale au centre du plateau à la 1re détection (tous capteurs) [m]
%     t_av   avance de la 1re détection sur l'entrée dans l'enveloppe [s] : borne HAUTE du temps
%            d'alerte (la chaîne complète y ajoute la confirmation de piste et le seuil de TTC)
%     freq   part des pas de 50 ms, de la 1re détection à l'entrée, où l'objet est détecté [Hz]
%   et, par tirage : le débit de fausses détections à moins de 250 m [1/s] et la VITESSE MAX
%   SÛRE DÉDUITE de la menace vue le plus tard (vmax_emp_kmh) : plus grande vitesse v telle que
%   d_det >= 18 m + v x 1 s + v^2 / (2 x 1,5 m/s^2), comme sl_bilan mais avec la géométrie réelle
%   du scénario (masquage, champ, Pd). Une menace jamais vue donne 0.
%   Chaque tirage est sauvé dans evaluation\mc\cameras_detection\<clé>.mat ; un appel reprend là
%   où le précédent s'est arrêté et s'arrête au-delà de budget_s secondes.
if nargin < 1 || isempty(budget_s), budget_s = 240; end
if nargin < 2 || isempty(graines), graines = 1:4; end
racine = fileparts(fileparts(mfilename('fullpath')));
dossier = fullfile(racine, 'evaluation', 'mc', 'cameras_detection');
if ~exist(dossier, 'dir'), mkdir(dossier); end
noms = camera_variants();
cas = {'S2', 'clair'; 'S2', 'fumee'; 'S3', 'clair'; 'S3b', 'clair'};
t0 = tic; n_tot = 0; n_fait = 0;
for g = graines, for c = 1:size(cas, 1), for v = 1:numel(noms)
    n_tot = n_tot + 1;
    cle = sprintf('%s_%s_%s_s%02d', cas{c, 1}, cas{c, 2}, noms{v}, g);
    f = fullfile(dossier, [cle '.mat']);
    if isfile(f), n_fait = n_fait + 1; continue, end
    if toc(t0) > budget_s, continue, end
    tj = tic;
    r = un_tirage(cas{c, 1}, cas{c, 2}, noms{v}, g); r.key = cle;
    save(f, 'r'); n_fait = n_fait + 1;
    fprintf('%-34s %5.1f s\n', cle, toc(tj));
end, end, end
restant = n_tot - n_fait;
fprintf('RESTANT %d / %d\n', restant, n_tot);
end

% -----------------------------------------------------------------------------------
function r = un_tirage(scen, cond, arch, g)
sm = 0; if strcmp(cond, 'fumee'), sm = 0.7; end
opts = {'arch', arch, 'seed', g, 'smoke', sm, 'nav', 0};
if ~strcmp(scen, 'S2'), opts = [opts, {'scene', g}]; end   % géométrie tirée, comme run_mc_campaign
cfg = scenario_config(scen, opts{:});
cap = 0; if isfield(cfg, 'cap'), cap = cfg.cap; end
PF = init_platform('p0', [cfg.center(:); cfg.h], 'V', cfg.V, 'cap', cap);
world = init_world(cfg.env, cfg.world_opt{:});
if ~isempty(cfg.objects)
    world.objects = [world.objects, cfg.objects];
    world = prepare_world_arrays(world);
end
S = init_sensor_params(arch, 0);                     % architecture complète
D = platform_sensor_detections(PF, S, world, struct('seed', g, 't1', cfg.T, 'lidar_pts', 2));

% --- Vérité : entrée dans l'enveloppe (même définition que perception_metrics)
env = collision_envelope(PF);
dt = 0.05; t = (0:dt:cfg.T).'; K = numel(t);
O = world.objects; nO = numel(O);
t_entree = inf(nO, 1); d_centre = nan(nO, K);
for k = 1:K
    c = platform_state(PF, t(k)) + [0; 0; env.dz_mid]; zp = c(3) - env.dz_mid;
    [Cc, ~, ~, ids] = world_closest_points(world, t(k), c);
    for q = 1:numel(ids)
        j = ids(q);
        d_centre(j, k) = hypot(Cc(1, q) - c(1), Cc(2, q) - c(2));
        if ~isfinite(t_entree(j)) && d_centre(j, k) <= env.R && Cc(3, q) >= zp + env.dz_bas ...
                && Cc(3, q) <= zp + env.dz_haut
            t_entree(j) = t(k);
        end
    end
end

% --- Par menace
m = struct('id', {}, 'name', {}, 'class', {}, 't_entree', {}, 't_det', {}, 'd_det', {}, ...
    't_av', {}, 'freq', {});
for j = find(isfinite(t_entree)).'
    tj = D.t(D.truth == j & D.t <= t_entree(j));
    td = min([tj; Inf]); dd = NaN; fr = 0;
    if isfinite(td)
        [~, kd] = min(abs(t - td)); dd = d_centre(j, kd);
        n_pas = max(round((t_entree(j) - td)/dt) + 1, 1);
        fr = numel(unique(floor((tj - td)/dt + 1e-9)))/n_pas/dt;
    end
    m(end+1) = struct('id', j, 'name', O(j).name, 'class', O(j).class_name, 't_entree', t_entree(j), ...
        't_det', td, 'd_det', dd, 't_av', t_entree(j) - td, 'freq', fr); %#ok<AGROW>
end

% --- Résumé du tirage (mêmes noms de champs que run_mc_campaign quand c'est possible)
r = struct('scenario', scen, 'cond', cond, 'variante', arch, 'seed', g);
dd = [m.d_det]; ta = [m.t_av]; ta(~isfinite(ta)) = 0;      % jamais détecté -> 0 s d'avance
r.n_menaces = numel(m);
r.frac_det = mean_(isfinite(dd));
r.d_det_med = med_(dd(isfinite(dd))); dd(~isfinite(dd)) = 0; r.d_det_min = min([dd, NaN]);
r.t_av_med = med_(ta); r.t_av_min = min([ta, NaN]);
r.ok22 = mean_(ta >= 30/cfg.V - 1e-6); r.ok7 = mean_(ta >= 100/cfg.V - 1e-6);
r.freq_med = med_([m.freq]);
r.fa_s = nnz(D.truth == 0 & D.range <= 250)/cfg.T;
r.vmax_emp_kmh = 3.6*vitesse_(r.d_det_min);
B = sensor_budget(arch, 0, false);
r.kg_plateau = B.platform_mass; r.W_plateau = B.platform_power;
r.menaces = m;
end

function v = vitesse_(d)
% plus grande vitesse v [m/s] telle que d >= 18 + v x 1 + v^2 / (2 x 1,5)  (comme sl_bilan)
a = 1.5; t = 1; marge = 18;
if ~isfinite(d), d = 0; end
v = a*(-t + sqrt(t^2 + 2*max(d - marge, 0)/a));
end

function v = med_(x)
if isempty(x), v = NaN; else, v = median(x); end
end

function v = mean_(x)
if isempty(x), v = NaN; else, v = mean(x); end
end

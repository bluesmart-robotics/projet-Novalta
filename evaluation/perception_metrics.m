function M = perception_metrics(D, TR, PF, world, afficher, nom)
%PERCEPTION_METRICS  Métriques de la chaîne de perception par rapport à la vérité terrain.
%
%   M = perception_metrics(D, TR, PF, world)      PF : init_platform (plateau porte-capteurs)
%   Pour chaque obstacle MENAÇANT (qui entre réellement dans l'enveloppe du plateau) :
%     première détection (instant, distance au centre), première piste confirmée, première
%     alerte (niveau >= 1, TTC <= 7,2 s ; aussi niveau >= 2, TTC <= 4 s) et temps d'alerte avant l'entrée dans l'enveloppe, fréquence de
%     mise à jour effective. Exigences Novalta 08/12 (exigences) : 1re piste à >= E.d_id = 40 m
%     du centre (30 m du bord du volume), fréquence >= 5 Hz (cible 10 Hz), préavis (1re piste ->
%     entrée dans le volume) >= E.t_preavis ≈ 2,2 s. Anciennes exigences (30 m / 100 m / 20 Hz /
%     2,2 s / 7 s) gardées dans les champs ok_dist30, ok_dist100, ok_freq, ok_alerte, ok_alerte7.
%     L'identification (classe) est évaluée à part : identification_metrics.
%   Fausses alertes : pistes en alerte (niveau >= 2) sans obstacle menaçant associé.
%   Suivi des obstacles mobiles : RMS position / vitesse, erreur de prédiction à 1 s et 3 s.
if nargin < 5, afficher = true; end
if nargin < 6, nom = ''; end
env = collision_envelope(PF);
O = world.objects; nO = numel(O);
t = TR.t; K = numel(t); dt = TR.opt.dt;
V_essaim = norm(PF.vel);
E = exigences();

% --- Vérité : temps avant entrée dans l'enveloppe pour chaque objet
t_entree = inf(nO, 1); d_centre = nan(nO, K);
for k = 1:K
    c = platform_state(PF, t(k)) + [0; 0; env.dz_mid]; zp = c(3) - env.dz_mid;
    [C, ~, ~, ids] = world_closest_points(world, t(k), c);
    for q = 1:numel(ids)
        j = ids(q);
        d_centre(j, k) = hypot(C(1, q) - c(1), C(2, q) - c(2));
        % entrée RÉELLE (trajectoire vraie, pas d'extrapolation) : disque ET tranche d'altitude
        if ~isfinite(t_entree(j)) && d_centre(j, k) <= env.R && C(3, q) >= zp + env.dz_bas && C(3, q) <= zp + env.dz_haut
            t_entree(j) = t(k);
        end
    end
end
menaces = find(isfinite(t_entree));

% --- Pistes : niveau d'alerte et vérité associée à chaque pas
% Vérité d'une piste = objet le plus proche (surface) à moins de D_ASSOC : association
% GÉOMÉTRIQUE, indépendante de l'algorithme (le fusionneur de pistes perd les attributs).
D_ASSOC = 15; C_GOSPA = 10; R_GOSPA = 100;
dyn = find([O.dynamic]);
alerte_par_obj = inf(nO, 1); info_par_obj = inf(nO, 1); piste_par_obj = inf(nO, 1);
fa_pas = 0; fa_ids = []; fa_tru = [];
err_p = []; err_v = []; err_p1 = []; err_p3 = [];
ids_obj = cell(nO, 1);                  % identifiants de pistes successifs par objet
pis_id = []; pis_tru = [];              % (id, vérité) de chaque piste à chaque pas
gospa = zeros(K, 1);
for k = 1:K
    c = platform_state(PF, t(k)) + [0; 0; env.dz_mid]; zp = c(3) - env.dz_mid;
    Yp = zeros(3, 0);                   % pistes non associées à un obstacle statique
    for s = TR.tracks{k}
        [Cq, ~, ~, idq] = world_closest_points(world, t(k), s.pos(:));
        [dmin, iq] = min(sqrt(sum((Cq - s.pos(:)).^2, 1)));
        j = 0; if ~isempty(dmin) && dmin <= D_ASSOC, j = idq(iq); end
        if j > 0, ids_obj{j}(end+1) = s.id; end
        pis_id(end+1) = s.id; pis_tru(end+1) = j; %#ok<AGROW>
        if (j == 0 || O(j).dynamic) && hypot(s.pos(1) - c(1), s.pos(2) - c(2)) <= R_GOSPA
            Yp(:, end+1) = s.pos(:); %#ok<AGROW>
        end
        [~, ~, niv] = assess_collision_risk(s.pos(:), s.vel(:), t(k), PF, env);
        if j > 0, piste_par_obj(j) = min(piste_par_obj(j), t(k)); end
        if niv >= 1 && j > 0 && ismember(j, menaces), info_par_obj(j) = min(info_par_obj(j), t(k)); end
        if niv >= 2
            if j > 0 && ismember(j, menaces)
                alerte_par_obj(j) = min(alerte_par_obj(j), t(k));
            else
                fa_pas = fa_pas + 1; fa_ids(end+1) = s.id; fa_tru(end+1) = j; %#ok<AGROW>
            end
        end
        if j > 0 && O(j).dynamic && norm(s.pos(:) - obstacle_state(O(j), t(k))) <= 20   % piste associée (< 20 m)
            [pv, vv] = obstacle_state(O(j), t(k));
            err_p(end+1) = norm(s.pos(:) - pv); err_v(end+1) = norm(s.vel(:) - vv); %#ok<AGROW>
            p1 = obstacle_state(O(j), t(k) + 1); p3 = obstacle_state(O(j), t(k) + 3);
            err_p1(end+1) = norm(s.pos(:) + s.vel(:) - p1); %#ok<AGROW>
            err_p3(end+1) = norm(s.pos(:) + 3*s.vel(:) - p3); %#ok<AGROW>
        end
    end
    % GOSPA (p = 2, alpha = 2, c = 10 m) sur les objets MOBILES à moins de 100 m du centre
    Xp = zeros(3, 0);
    for j = dyn
        pj = obstacle_state(O(j), t(k));
        if hypot(pj(1) - c(1), pj(2) - c(2)) <= R_GOSPA, Xp(:, end+1) = pj; end %#ok<AGROW>
    end
    gospa(k) = gospa_metric(Xp, Yp, C_GOSPA);
end

% --- Par menace
M.menaces = struct('id', {}, 'name', {}, 'class', {}, 't_entree', {}, 't_det', {}, 'd_det', {}, ...
    't_trk', {}, 'd_trk', {}, 't_alerte', {}, 'd_alerte', {}, 'temps_alerte', {}, 'temps_alerte2', {}, 'freq', {}, ...
    'ok_dist30', {}, 'ok_dist100', {}, 'ok_freq', {}, 'ok_alerte', {}, 'ok_alerte7', {}, ...
    'preavis', {}, 'ok_d40', {}, 'ok_f5', {}, 'ok_f10', {}, 'ok_preavis', {});
for j = menaces(:).'
    td = min([D.t(D.truth == j); Inf]);
    dd = interp_d(d_centre(j, :), t, td);
    tt_ = piste_par_obj(j); ta = info_par_obj(j); ta2 = alerte_par_obj(j);   % 1re alerte (niveau >= 1) / >= 2
    % fréquence effective : pas (de 50 ms) avec au moins un groupe de détections de l'objet
    if isfinite(td)
        kk = find(t >= td & t <= min(t_entree(j), t(end)));
        nb = 0; for k = kk.', nb = nb + any(TR.cl_truth{k} == j); end
        fr = nb/max(numel(kk), 1)/dt;
    else
        fr = 0;
    end
    m = struct('id', j, 'name', O(j).name, 'class', O(j).class_name, 't_entree', t_entree(j), ...
        't_det', td, 'd_det', dd, 't_trk', tt_, 'd_trk', interp_d(d_centre(j, :), t, tt_), ...
        't_alerte', ta, 'd_alerte', interp_d(d_centre(j, :), t, ta), 'temps_alerte', t_entree(j) - ta, 'temps_alerte2', t_entree(j) - ta2, ...
        'freq', fr, 'ok_dist30', dd >= 30, 'ok_dist100', dd >= 100, 'ok_freq', fr >= 20, ...
        'ok_alerte', t_entree(j) - ta >= 30/max(V_essaim, 1), 'ok_alerte7', t_entree(j) - ta >= 100/max(V_essaim, 1), ...
        'preavis', t_entree(j) - tt_, 'ok_d40', interp_d(d_centre(j, :), t, tt_) >= E.d_id, 'ok_f5', fr >= E.f_min, ...
        'ok_f10', fr >= E.f_cible, 'ok_preavis', t_entree(j) - tt_ >= E.t_preavis);
    M.menaces(end+1) = m;
end
M.fausses_alertes_s = fa_pas*dt;                     % durée cumulée d'alertes injustifiées [s]
M.fausses_alertes_pistes = numel(unique(fa_ids));    % nombre de pistes concernées
M.fausses_alertes_par_min = M.fausses_alertes_pistes/((t(end) - t(1))/60);
% origine des fausses alertes (par piste) : objet réel non menaçant ou fausse détection
[uid, iu] = unique(fa_ids); ut = fa_tru(iu);
M.fa_origine = cell(1, numel(uid));
M.fa_fantomes = sum(ut == 0);              % pistes nées de fausses détections
M.fa_proximite = sum(ut > 0);              % objets réels qui frôlent l'enveloppe sans y entrer
for q = 1:numel(uid)
    if ut(q) > 0, M.fa_origine{q} = O(ut(q)).name; else, M.fa_origine{q} = 'fausse détection'; end
end
M.rms_pos = rms_(err_p); M.rms_vel = rms_(err_v);
M.pred1 = rms_(err_p1); M.pred3 = rms_(err_p3);
M.n_det = numel(D.t); M.n_fa_det = sum(D.truth == 0);
M.n_pistes_max = max(cellfun(@numel, TR.tracks));
M.t_entree = t_entree;
% Fausses pistes : pistes jamais associées à un objet réel ; ruptures : un objet mobile suivi par
% plusieurs pistes successives (perte puis réinitialisation, ou échange d'identité)
uid = unique(pis_id);
M.fausses_pistes = 0;
for q = uid, M.fausses_pistes = M.fausses_pistes + all(pis_tru(pis_id == q) == 0); end
M.ruptures = 0;
for j = dyn, M.ruptures = M.ruptures + max(numel(unique(ids_obj{j})) - 1, 0); end
M.gospa = mean(gospa);
M.cpu_ms = 1e3*getfield_(TR, 'cpu_step', NaN);

if afficher
    fprintf('\n===== Perception %s =====\n', nom);
    fprintf('%d détections (%d fausses), jusqu''à %d pistes confirmées simultanées\n', ...
        M.n_det, M.n_fa_det, M.n_pistes_max);
    fprintf('%-18s %-13s %8s %9s %9s %9s %9s %7s %8s | %2.0fm %3.0fHz %3.0fHz préavis %.1fs\n', 'menace', 'classe', ...
        'entrée', 'dist dét', 'dist pis', 'préavis', 't alerte', 't niv2', 'fréq', E.d_id, E.f_min, E.f_cible, E.t_preavis);
    for m = M.menaces
        fprintf('%-18s %-13s %6.1f s %7.0f m %7.0f m %7.1f s %7.1f s %5.1f s %5.0f Hz | %3s %5s %5s %7s\n', ...
            m.name, m.class, m.t_entree, m.d_det, m.d_trk, m.preavis, m.temps_alerte, m.temps_alerte2, m.freq, ...
            oui(m.ok_d40), oui(m.ok_f5), oui(m.ok_f10), oui(m.ok_preavis));
    end
    fprintf('Fausses alertes : %d pistes (%.1f / min), %.1f s cumulées\n', M.fausses_alertes_pistes, ...
        M.fausses_alertes_par_min, M.fausses_alertes_s);
    fprintf('  dont %d sur fausses détections et %d sur objets réels proches (quasi-collisions)\n', M.fa_fantomes, M.fa_proximite);
    if ~isempty(M.fa_origine), fprintf('  origine : %s\n', strjoin(M.fa_origine, ', ')); end
    if ~isnan(M.rms_pos)
        fprintf('Suivi des mobiles : RMS position %.2f m, vitesse %.2f m/s ; prédiction 1 s : %.2f m, 3 s : %.2f m\n', ...
            M.rms_pos, M.rms_vel, M.pred1, M.pred3);
    end
    fprintf('GOSPA (mobiles < 100 m) %.1f m ; fausses pistes %d ; ruptures de piste %d ; calcul %.1f ms / pas\n', ...
        M.gospa, M.fausses_pistes, M.ruptures, M.cpu_ms);
end
end

function v = getfield_(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end

function d = interp_d(dc, t, tq)
if ~isfinite(tq), d = NaN; return, end
[~, k] = min(abs(t - tq)); d = dc(k);
end

function r = rms_(e)
if isempty(e), r = NaN; else, r = sqrt(mean(e.^2)); end
end

function s = oui(b)
if b, s = 'oui'; else, s = 'NON'; end
end

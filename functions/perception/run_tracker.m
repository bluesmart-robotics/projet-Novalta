function TR = run_tracker(D, opt)
%RUN_TRACKER  Fusion des détections des capteurs du plateau et suivi multi-cibles (variantes comparables).
%
%   TR = run_tracker(D, opt)
%   D   : détections (platform_sensor_detections ; D.src = capteur source)
%   opt : dt (pas de mise à jour, 0,05 s = 20 Hz), t0, t1,
%         filter ('cv' : initcvekf | 'imm' : initekfimm, modèles CV / CA / virage),
%         assoc  ('gnn' : trackerGNN | 'jpda' : trackerJPDA),
%         mode   ('central' : toutes les détections du plateau -> 1 pisteur |
%                 'decentral' : 1 pisteur par capteur (ses propres détections) + fusion de pistes
%                 trackFuser par intersection de covariances, à la cadence fuse_dt = 0,2 s),
%         eps (rayon de regroupement, 2,5 m), gate, coarse, confirm ([M N]), delete ([P Q]),
%         z_min : groupes plus bas écartés (sol / canopée sous la tranche de vol),
%         center (fonction t -> centre 3x1) et r_max : groupes au-delà de r_max écartés.
%   Chaîne à chaque pas : détections de la fenêtre ]t-dt, t] -> regroupement (cluster_detections)
%   -> pisteur(s) -> (fusion de pistes) -> journal des pistes confirmées.
%   TR.t (K x 1) ; TR.tracks{k} : struct array (id, pos 1x3, vel 1x3, P 6x6, truth, age) ;
%   TR.n_clusters, TR.cl_truth{k} (vérité majoritaire de chaque groupe, pour l'évaluation) ;
%   TR.cpu_step : temps de calcul moyen du suivi par pas [s] (regroupement + pisteurs + fusion).
%   Si D a été étiqueté par identifier_detections (champ D.ll) : TR.cl_pos{k}, TR.cl_ll{k}
%   (log-vraisemblance de classe par groupe, somme de ses détections), TR.cl_taille{k}
%   (taille estimée moyenne du groupe) : entrées de identifier_pistes.
%   opt.class_fusion ('toolbox', défaut si D.ll existe | 'aucune') : la classe entre dans le
%   pisteur (trackerGNN, ClassFusionMethod 'Bayes') : chaque groupe porte l'étiquette de sa
%   meilleure détection caméra (le plus de pixels) et sa matrice de confusion (q sur la
%   diagonale) ; le coût d'association combine distance et classe (ClassFusionWeight 0,7,
%   défaut toolbox) ; chaque piste sort ses probabilités de classe (champ pcls, 1 x K).
%   opt.n_classes (6) : nombre de classes (identification_params).
%   opt.cam_mode ('guidee', défaut depuis 16/12 | 'groupe') : comment l'étiquette d'une caméra
%   rejoint un objet. 'guidee' : une caméra mono ne mesure pas la distance ; son étiquette est
%   portée par un groupe MESURÉ EN DISTANCE (LiDAR, radar, stéréo, télémètre) que croise son rayon
%   de visée, à moins de opt.cam_gate = [2 m, 0,02 rad] (a + b x distance) + étendue du groupe
%   (plus grand écart d'un de ses points à son centre : arbre, mât) du rayon, et dont la
%   distance est compatible avec l'estimation de la caméra (± 3 x 15 % + 2 m) ; le plus proche
%   de cette estimation (classification guidée par le LiDAR, docs\identification.md) ; un groupe
%   sans mesure de distance ne porte pas de classe. 'groupe' (09/12) : étiquettes des détections du groupe 3D.
%   opt.mono_suivi (true) : les détections des caméras qui ne mesurent pas la distance (mono,
%   thermique, événementielle : distance estimée à ±15 %, hyp.) entrent-elles dans le
%   regroupement et le pisteur ? false : elles ne servent qu'à classer les objets mesurés (essai
%   16/12 sur SU, V8 : conducteurs suivis à 26–30 m seulement au lieu de ~50 m, préavis < 2,2 s).
if nargin < 2, opt = struct(); end
def = struct('dt', 0.05, 't0', 0, 't1', max(D.t), 'filter', 'cv', 'assoc', 'gnn', 'mode', 'central', ...
    'eps', 2.5, 'gate', 50, 'coarse', 300, 'confirm', [3 5], 'delete', [20 25], 'z_min', -Inf, ...
    'center', [], 'r_max', Inf, 'fusion', 'Intersection', 'fgate', [50 Inf], 'ldelete', [], 'fuse_dt', 0.2, ...
    'class_fusion', '', 'n_classes', 6, 'cam_mode', 'guidee', 'cam_gate', [2 0.02], 'mono_suivi', true);
fn = fieldnames(def); for k = 1:numel(fn), if ~isfield(opt, fn{k}), opt.(fn{k}) = def.(fn{k}); end, end
if isempty(opt.class_fusion)
    if isfield(D, 'll') && strcmp(opt.assoc, 'gnn') && strcmp(opt.mode, 'central'), opt.class_fusion = 'toolbox';
    else, opt.class_fusion = 'aucune'; end
end
classe = strcmp(opt.class_fusion, 'toolbox');
sans_dist = false(numel(D.t), 1);
if isfield(D, 'kind'), sans_dist = ismember(D.kind, {'mono', 'thermal', 'event'}); end
switch opt.mode
    case 'central',   groupes = {1:max(D.src)}; nT = 1;
    case 'decentral', nT = max(D.src); groupes = num2cell(1:nT);
    otherwise, error('run_tracker:mode', 'Mode inconnu : %s', opt.mode);
end
trackers = cell(1, nT);
ol = opt; if strcmp(opt.mode, 'decentral') && ~isempty(opt.ldelete), ol.delete = opt.ldelete; end
for i = 1:nT, trackers{i} = creer_pisteur(ol, i); end
if classe && ~isprop(trackers{1}, 'ClassFusionMethod')
    warning('run_tracker:classe', 'Fusion de classe indisponible pour ce pisteur (%s) : désactivée.', opt.assoc);
    classe = false;
end
if classe
    for i = 1:nT
        trackers{i}.ClassFusionMethod = 'Bayes';
        trackers{i}.InitialClassProbabilities = ones(1, opt.n_classes)/opt.n_classes;
    end
end
if strcmp(opt.mode, 'decentral')
    cfgs = cell(1, nT);
    for i = 1:nT
        cfgs{i} = fuserSourceConfiguration(i, 'IsInitializingCentralTracks', true);
    end
    fuser = trackFuser('FuserIndex', nT + 1, 'MaxNumSources', nT, 'SourceConfigurations', cfgs, ...
        'StateFusion', opt.fusion, 'AssignmentThreshold', opt.fgate, ...
        'ConfirmationThreshold', [2 3], 'DeletionThreshold', opt.delete);
end
tk = (opt.t0 + opt.dt):opt.dt:opt.t1;
K = numel(tk);
TR.t = tk(:); TR.tracks = cell(K, 1); TR.n_clusters = zeros(K, 1); TR.cl_truth = cell(K, 1);
TR.n_clusters_all = zeros(K, 1);
ident = isfield(D, 'll');     % détections étiquetées : log-vraisemblances de classe par groupe
TR.cl_pos = cell(K, 1); TR.cl_ll = cell(K, 1); TR.cl_taille = cell(K, 1);
TR.opt = opt;
vide = struct('id', {}, 'pos', {}, 'vel', {}, 'P', {}, 'truth', {}, 'age', {}, 'pcls', {});
j0 = find(D.t > opt.t0, 1); if isempty(j0), j0 = numel(D.t) + 1; end
cpu = 0;
fus = []; t_fus = 0; cpu_f = 0; n_fus = max(1, round(opt.fuse_dt/opt.dt));
for k = 1:K
    j1 = j0;
    while j1 <= numel(D.t) && D.t(j1) <= tk(k) + 1e-9, j1 = j1 + 1; end
    fen = j0:j1 - 1; j0 = j1;
    t_cpu = tic;
    tru_all = []; trk_all = [];
    pos_k = zeros(0, 3); ll_k = []; tai_k = [];
    for g = 1:nT
        sel_tout = fen(ismember(D.src(fen), groupes{g}));
        sel = sel_tout;
        if ~opt.mono_suivi, sel = sel(~sans_dist(sel)); end      % caméras sans distance : classe seulement
        dets = {};
        if ~isempty(sel)
            Cl = cluster_detections(D.pos(sel, :), D.cov(sel, :), opt.eps);
            garde = Cl.pos(:, 3) >= opt.z_min;
            if ~isempty(opt.center)
                c0 = opt.center(tk(k));
                garde = garde & sqrt(sum((Cl.pos(:, 1:2) - c0(1:2).').^2, 2)) <= opt.r_max;
            end
            TR.n_clusters_all(k) = TR.n_clusters_all(k) + numel(Cl.n);
            tru = zeros(numel(Cl.n), 1);
            if classe || ident, att = etiquettes_(D, sel, sel_tout, Cl, garde, opt); end
            for c = find(garde).'
                tru(c) = mode(D.truth(sel(Cl.label == c)));
                dets{end+1} = objectDetection(tk(k), Cl.pos(c, :).', ...
                    'MeasurementNoise', reshape(Cl.cov(c, :), 3, 3), 'SensorIndex', g, ...
                    'ObjectAttributes', struct('truth', tru(c))); %#ok<AGROW>
                if classe                 % étiquette de la meilleure détection caméra rattachée
                    mem = att{c};
                    Kc = opt.n_classes;
                    CM = ones(Kc)/Kc; idc = 0;    % sans caméra : classe inconnue (0), aucune information
                    if ~isempty(mem)
                        [~, ib] = max(D.npx(mem)); b = mem(ib);
                        qb = D.q(b); idc = D.lab(b);
                        CM = (1 - qb)/(Kc - 1)*ones(Kc) + (qb - (1 - qb)/(Kc - 1))*eye(Kc);
                    end
                    dets{end}.ObjectClassID = idc;
                    dets{end}.ObjectClassParameters = struct('ConfusionMatrix', CM);
                end
                if ident                  % identité : somme des log-vraisemblances rattachées
                    mem = att{c};
                    ll_k = [ll_k; sum(D.ll(mem, :), 1)]; %#ok<AGROW>
                    tai_k = [tai_k; mean(D.taille(mem))]; %#ok<AGROW>
                    pos_k = [pos_k; Cl.pos(c, :)]; %#ok<AGROW>
                end
            end
            TR.n_clusters(k) = TR.n_clusters(k) + nnz(garde);
            tru_all = [tru_all; tru(garde)]; %#ok<AGROW>
        end
        if isempty(dets) && ~isLocked(trackers{g}), continue, end   % 1er appel : au moins 1 détection
        trk = trackers{g}(dets, tk(k));
        if strcmp(opt.mode, 'decentral')
            trk = trk([trk.IsConfirmed]);
        end
        trk_all = [trk_all; trk(:)]; %#ok<AGROW>
    end
    if strcmp(opt.mode, 'decentral')       % fusion de pistes à la cadence de la liaison radio
        if mod(k, n_fus) == 0 && ~(isempty(trk_all) && ~isLocked(fuser))
            t_f = tic; fus = fuser(trk_all, tk(k)); t_fus = tk(k); cpu_f = cpu_f + toc(t_f);
        end
        trk_all = fus;
        for q = 1:numel(trk_all)                 % entre deux fusions : extrapolation à vitesse constante
            [ip, iv] = indices_etat(numel(trk_all(q).State));
            trk_all(q).State(ip) = trk_all(q).State(ip) + (tk(k) - t_fus)*trk_all(q).State(iv);
        end
    end
    cpu = cpu + toc(t_cpu);
    TR.cl_truth{k} = tru_all;
    TR.cl_pos{k} = pos_k; TR.cl_ll{k} = ll_k; TR.cl_taille{k} = tai_k;
    s = vide;
    if ~isempty(trk_all)
        trk_all = trk_all([trk_all.IsConfirmed]);
        for q = 1:numel(trk_all)
            [ip, iv] = indices_etat(numel(trk_all(q).State));
            X = trk_all(q).State;
            a = trk_all(q).ObjectAttributes;
            tr = 0;
            if isstruct(a) && isfield(a, 'truth'), tr = a(1).truth; end
            if iscell(a) && ~isempty(a) && isstruct(a{1}) && isfield(a{1}, 'truth'), tr = a{1}.truth; end
            pc = [];
            if classe && isprop(trk_all(q), 'ObjectClassProbabilities') && ~isempty(trk_all(q).ObjectClassProbabilities)
                pc = double(trk_all(q).ObjectClassProbabilities(:)).';
            end
            s(end+1) = struct('id', double(trk_all(q).TrackID), 'pos', X(ip).', 'vel', X(iv).', ...
                'P', trk_all(q).StateCovariance([ip iv], [ip iv]), 'truth', tr, 'age', trk_all(q).Age, 'pcls', pc); %#ok<AGROW>
        end
    end
    TR.tracks{k} = s;
end
TR.cpu_step = cpu/K; TR.cpu_fuser = cpu_f/K;
end

% -----------------------------------------------------------------------------------
function trk = creer_pisteur(opt, i)
switch opt.filter
    case 'cv',  init = @init_cv;
    case 'imm', init = @init_imm;
    otherwise, error('run_tracker:filtre', 'Filtre inconnu : %s', opt.filter);
end
switch opt.assoc
    case 'gnn'
        trk = trackerGNN('TrackerIndex', i, 'FilterInitializationFcn', init, ...
            'AssignmentThreshold', [opt.gate, opt.coarse], 'ConfirmationThreshold', opt.confirm, ...
            'DeletionThreshold', opt.delete, 'MaxNumTracks', 1000);
    case 'jpda'
        trk = trackerJPDA('TrackerIndex', i, 'FilterInitializationFcn', init, ...
            'AssignmentThreshold', [opt.gate, opt.coarse], 'ConfirmationThreshold', opt.confirm, ...
            'DeletionThreshold', opt.delete, 'MaxNumTracks', 1000, 'TrackLogic', 'History');
    otherwise
        error('run_tracker:assoc', 'Association inconnue : %s', opt.assoc);
end
end

function att = etiquettes_(D, sel, sel_tout, Cl, garde, opt)
% att{c} : détections étiquetées (D.lab > 0) rattachées au groupe c (voir opt.cam_mode) ;
% sel : détections regroupées (Cl.label) ; sel_tout : toutes celles de la fenêtre
nc = numel(Cl.n); att = cell(nc, 1);
lab = sel_tout(D.lab(sel_tout) > 0);
if isempty(lab), return, end
if strcmp(opt.cam_mode, 'groupe') || ~isfield(D, 'kind') || ~isfield(D, 'spos')
    for b = lab(:).'
        c = Cl.label(sel == b);
        if ~isempty(c) && garde(c), att{c}(end+1) = b; end
    end
    return
end
sans_distance = {'mono', 'thermal', 'event'};
mesure = false(nc, 1);                         % groupe qui contient une mesure de distance
ext = zeros(nc, 1);                            % étendue du groupe (objet étendu : arbre, mât)
for c = 1:nc
    mem = sel(Cl.label == c);
    mem = mem(~ismember(D.kind(mem), sans_distance));     % points mesurés en distance
    mesure(c) = garde(c) && ~isempty(mem);
    if ~isempty(mem), ext(c) = max(sqrt(sum((D.pos(mem, :) - Cl.pos(c, :)).^2, 2))); end
end
cand = find(mesure);
if isempty(cand), return, end
for b = lab(:).'
    if ~ismember(D.kind{b}, sans_distance)      % stéréo : son propre groupe (mesuré)
        c = Cl.label(sel == b);
        if mesure(c), att{c}(end+1) = b; end
        continue
    end
    sp = D.spos(b, :); u = D.pos(b, :) - sp; u = u/max(norm(u), 1e-9);
    V = Cl.pos(cand, :) - sp;
    le_long = V*u.';
    perp = sqrt(max(sum(V.^2, 2) - le_long.^2, 0));
    ecart = abs(le_long - D.range(b));           % distance estimée par la caméra (±15 %, hyp.)
    ok = le_long > 0 & perp <= opt.cam_gate(1) + opt.cam_gate(2)*le_long + ext(cand) & ecart <= 0.45*D.range(b) + 2;
    if any(ok)
        i = find(ok); [~, j] = min(ecart(i));    % objet dont la distance colle le mieux
        att{cand(i(j))}(end+1) = b;
    end
end
end

function [ip, iv] = indices_etat(n)
if n == 6, ip = [1 3 5]; iv = [2 4 6];          % vitesse constante
else,      ip = [1 4 7]; iv = [2 5 8]; end      % accélération constante (9 états)
end

function f = init_cv(det)
f = initcvekf(det);
f.ProcessNoise = 0.5*eye(3);                   % accélérations non modélisées ~0,7 m/s^2
end

function f = init_imm(det)
f = initekfimm(det);
end

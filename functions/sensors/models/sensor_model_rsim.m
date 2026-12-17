function M = sensor_model_rsim(c, ctx)
%SENSOR_MODEL_RSIM  LiDAR simulé par RSim : rayons lancés en Rust (en parallèle) dans un monde en blocs
%   (sauvegarde Minecraft / Horizon, ou boîtes), avec la grille de tir, les portées selon la réflectivité,
%   les bruits et les fausses alarmes de sensor_model_lidar_raycast (même catalogue, via export_rsim).
%
%   M = sensor_model_rsim(c, ctx)      (même interface que sensor_model_objet)
%   Branchement : c.model = 'sensor_model_rsim', ou pour tous les LiDAR à grille du catalogue :
%     scenario_config(nom, 'lidar_model', 'sensor_model_rsim')    (use_lidar_model)
%   RSim doit tourner avec le settings.json de export_rsim pour la MÊME architecture : le capteur n° s
%   de l'architecture y porte le nom rsim_sensor_name(capteur, s). Voir docs\rsim.md.
%
%   À chaque appel : RSim avance d'une période ctx.Tk, le plateau est placé à sa pose vraie (ctx.pp,
%   ctx.Rbw), la trame est lue (rsim_lidar_frame). Détections :
%     - points regroupés par classe et par case de c.rsim_cell m (repère capteur) ; un groupe d'au
%       moins c.min_pts impacts donne ctx.lidar_pts points répartis sur le groupe (comme le modèle
%       MATLAB), avec n_hits = impacts du groupe ;
%     - classe 0 (décor, sol) écartée sauf c.rsim_keep_ground (le modèle MATLAB ne voit pas le sol) ;
%     - fausse alarme de RSim (classe -1) : une détection, truth 0, classe 0.
%   Les mesures (distance, angles) sont celles de RSim, déjà bruitées (SigmaRange, SigmaAzimuth...).
%   LIMITE : truth = 0 pour toutes les détections, un monde en blocs ne portant pas l'identité des
%   obstacles Novalta (étape suivante : obstacles Novalta dans RSim). Les métriques par menace
%   (perception_metrics, identification) ne sont donc pas encore valables avec ce modèle.
%
%   Champs facultatifs de c : rsim_vehicle ('Charge'), rsim_origin_enu ([0; 0; 0], point ENU à
%   l'origine NED de RSim), rsim_cell (2), rsim_keep_ground (false), min_pts (2).
persistent averti
if ~all(isfield(ctx, {'pp', 'Rbw', 'mount', 'mount_index'}))
    error('sensor_model_rsim:ctx', ['ctx sans pose du plateau ni montage : platform_sensor_detections ' ...
        'doit fournir pp, Rbw, mount et mount_index']);
end
vehicule = champ_(c, 'rsim_vehicle', 'Charge');
origine = champ_(c, 'rsim_origin_enu', [0; 0; 0]);
cote = champ_(c, 'rsim_cell', 2);
sol = champ_(c, 'rsim_keep_ground', false);
min_pts = champ_(c, 'min_pts', 2);
nom = rsim_sensor_name(ctx.mount.sensor, ctx.mount_index);

F = rsim_lidar_frame(nom, vehicule, ctx.pp, ctx.Rbw, ctx.Tk, origine);
% le montage du capteur dans RSim est-il celui de l'architecture ?
[~, R_attendu] = rsim_frames(ctx.sp, ctx.Rs, origine);
if norm(F.R_ned - R_attendu, 'fro') > 1e-3 && isempty(averti)
    averti = true;
    warning('sensor_model_rsim:montage', ['%s : orientation dans RSim différente du montage de ' ...
        'l''architecture (settings.json d''une autre architecture ? relancer export_rsim)'], nom);
end

P = F.P; cls = F.cls;
r = sqrt(sum(P.^2, 1));
az = atan2(P(2, :), P(1, :));
el = atan2(P(3, :), hypot(P(1, :), P(2, :)));
R_ = zeros(1, 0); AZ = R_; EL = R_; CL = R_; NH = R_;
idx = find(cls > 0 | (sol & cls == 0));
if ~isempty(idx)
    cle = [cls(idx).', floor(P(:, idx).'/cote)];
    [~, ~, g] = unique(cle, 'rows');
    n = accumarray(g, 1);
    for q = find(n >= min_pts).'
        ii = idx(g == q);
        np = min(numel(ii), ctx.lidar_pts);
        sel = ii(round(linspace(1, numel(ii), np)));
        R_ = [R_, r(sel)]; AZ = [AZ, az(sel)]; EL = [EL, el(sel)]; %#ok<AGROW>
        CL = [CL, cls(sel)]; NH = [NH, n(q)*ones(1, np)]; %#ok<AGROW>
    end
end
fa = find(cls == -1);
R_ = [R_, r(fa)]; AZ = [AZ, az(fa)]; EL = [EL, el(fa)];
CL = [CL, zeros(1, numel(fa))]; NH = [NH, ones(1, numel(fa))];

if isempty(R_)
    M = struct('r', {}, 'az', {}, 'el', {}, 'sr', {}, 'sa', {}, 'se', {}, 'vr', {}, ...
        'truth', {}, 'class', {}, 'n_hits', {});
    return
end
M = struct('r', num2cell(R_), 'az', num2cell(AZ), 'el', num2cell(EL), ...
    'sr', c.sigma_r(1), 'sa', c.sigma_ang(1), 'se', c.sigma_ang(2), 'vr', NaN, ...
    'truth', 0, 'class', num2cell(CL), 'n_hits', num2cell(NH));
M = M(:).';
end

function v = champ_(c, nom, defaut)
if isfield(c, nom), v = c.(nom); else, v = defaut; end
end

function D = platform_sensor_detections(PF, S, world, opt)
%PLATFORM_SENSOR_DETECTIONS  Détections des capteurs de perception montés sur le plateau (charge).
%
%   D = platform_sensor_detections(PF, S, world)
%   D = platform_sensor_detections(PF, S, world, opt)   opt.seed, opt.t0, opt.t1, opt.lidar_pts,
%       opt.nav (pose estimée du plateau, estimate_platform_pose ; [] : pose vraie)
%
%   Pour chaque capteur de l'architecture S.arch (monté sur le plateau), à sa cadence propre :
%     1. pose vraie du capteur : platform_state (trajectoire imposée) + montage (r, yaw, pitch) ;
%     2. MODÈLE DU CAPTEUR : fonction nommée dans le champ « model » de son entrée du catalogue
%        (sensor_catalog), par défaut sensor_model_objet. Il rend les détections dans le repère
%        capteur (distance, azimut, site + écarts-types). C'est le point de branchement des
%        modèles réalistes de LiDAR et de caméras (docs\brancher_modele_capteur.md) ;
%     3. projection dans le monde avec la pose ESTIMÉE du plateau (opt.nav) et covariance
%        (bruit capteur + étendue de l'objet 0,3 m + erreur de localisation).
%   Option S.lidar360 : LiDAR Mid-360 retourné sous le plateau (source supplémentaire).
%   D : tableau de structures colonnes, une ligne par détection :
%       t, src (source = capteur 1..nS ; nS + 1 pour le LiDAR 360°), slot, kind (texte),
%       pos (3), cov (9 = 3x3), vr, has_vr, truth (indice dans world.objects, 0 = fausse
%       alarme), class, range, spos (3)
if nargin < 4, opt = struct(); end
def = struct('seed', 7, 't0', 0, 't1', 30, 'lidar_pts', 4, 'nav', []);
fn = fieldnames(def); for k = 1:numel(fn), if ~isfield(opt, fn{k}), opt.(fn{k}) = def.(fn{k}); end, end
% Localisation : la covariance ajoute l'erreur de position et de cap de la pose estimée
nav = opt.nav;
R_nav = zeros(3); s_yaw = 0;
if ~isempty(nav)
    R_nav = max(nav.rms_pos, 0.5)^2/3*eye(3);
    s_yaw = max(nav.rms_yaw, deg2rad(0.5));
end
rs = RandStream('mt19937ar', 'Seed', opt.seed);
if ~isfield(world, 'arr'), world = prepare_world_arrays(world); end
cap = S.catalog;
mounts = S.arch.mounts;
if isfield(S, 'lidar360') && S.lidar360
    mounts(end+1) = struct('sensor', 'lidar_mid360', 'yaw', 0, 'pitch', deg2rad(-22.5), ...
        'r', [0; 0; -PF.dims(3)/2 - 0.1]);
end

cap_est = 2e5; D = alloc(cap_est); n = 0;
for s = 1:numel(mounts)
    m = mounts(s); c = cap.(m.sensor);
    modele = 'sensor_model_objet';
    if isfield(c, 'model') && ~isempty(c.model), modele = c.model; end
    Tk = 1/c.rate;
    tk = (opt.t0 + rs.rand*Tk):Tk:opt.t1;
    for t = tk
        [pp, vs, Rbw] = platform_state(PF, t);
        Rm = rotz_(m.yaw)*roty_(-m.pitch);                      % montage capteur -> plateau
        ctx = struct('t', t, 'sp', pp + Rbw*m.r(:), 'Rs', Rbw*Rm, 'vs', vs, 'world', world, ...
            'rs', rs, 'Tk', Tk, 'lidar_pts', opt.lidar_pts, ...
            'pp', pp, 'Rbw', Rbw, 'mount', m, 'mount_index', s);   % pose du plateau : sensor_model_rsim
        M = feval(modele, c, ctx);
        if isempty(M), continue, end
        if isempty(nav)                                         % pose vraie
            sp_e = ctx.sp; Rs_e = ctx.Rs;
        else                                                    % pose estimée (IMU + GNSS)
            [~, kn] = min(abs(nav.t - t));
            Rbw_e = quat_to_rotmat(nav.q(kn, :).');
            sp_e = nav.pos(kn, :).' + Rbw_e*m.r(:); Rs_e = Rbw_e*Rm;
        end
        for q = 1:numel(M)
            d = M(q);
            u = [cos(d.el)*cos(d.az); cos(d.el)*sin(d.az); sin(d.el)];
            ea = [-sin(d.az); cos(d.az); 0]; ee = [-sin(d.el)*cos(d.az); -sin(d.el)*sin(d.az); cos(d.el)];
            J = Rs_e*[u, ea, ee];
            Cv = J*diag([d.sr^2, (d.r*d.sa)^2 + (d.r*s_yaw)^2, (d.r*d.se)^2])*J.' + 0.3^2*eye(3) + R_nav;
            n = n + 1;
            if n > numel(D.t), D = agrandit(D); end
            D.t(n) = t; D.src(n) = s; D.slot(n) = s; D.kind{n} = c.kind;
            D.pos(n, :) = (sp_e + Rs_e*(d.r*u)).'; D.cov(n, :) = Cv(:).';
            D.vr(n) = d.vr; D.has_vr(n) = ~isnan(d.vr);
            D.truth(n) = d.truth; D.class(n) = d.class; D.range(n) = d.r; D.spos(n, :) = ctx.sp.';
        end
    end
end
% Tronque et trie par date
f = fieldnames(D);
for k = 1:numel(f), D.(f{k}) = D.(f{k})(1:n, :); end
[~, o] = sort(D.t);
for k = 1:numel(f), D.(f{k}) = D.(f{k})(o, :); end
end

% -----------------------------------------------------------------------------------
function D = alloc(n)
D.t = zeros(n, 1); D.src = zeros(n, 1); D.slot = zeros(n, 1); D.kind = cell(n, 1);
D.pos = zeros(n, 3); D.cov = zeros(n, 9); D.vr = zeros(n, 1); D.has_vr = false(n, 1);
D.truth = zeros(n, 1); D.class = zeros(n, 1); D.range = zeros(n, 1); D.spos = zeros(n, 3);
end

function D = agrandit(D)
E = alloc(numel(D.t)); f = fieldnames(D);
for k = 1:numel(f), D.(f{k}) = [D.(f{k}); E.(f{k})]; end
end

function R = rotz_(a)
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end

function R = roty_(a)
R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end

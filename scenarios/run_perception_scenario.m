function R = run_perception_scenario(cfg)
%RUN_PERCEPTION_SCENARIO  Plateau (trajectoire imposée) + capteurs + suivi + risque + métriques.
%
%   R = run_perception_scenario(cfg)    champs de cfg (valeurs par défaut entre parenthèses) :
%     name ('S'), env ('foret'), world_opt ({} : 'smoke', 0.6, 'night', 1...),
%     objects (obstacles ajoutés, make_obstacle), center (position horizontale du plateau à
%     t = 0, [0; 0]), h (altitude absolue du plateau, 60), V (vitesse sol, 50 km/h),
%     cap (route, 0 = Est), T (durée, 30), nav (1 : pose du plateau estimée par IMU + GNSS ;
%     0 : pose vraie), arch ('C'), lidar360 (0 : LiDAR 360° sous le
%     plateau en option), filter ('cv' | 'imm'), assoc ('gnn' | 'jpda'),
%     mode ('central' | 'decentral'), seed (7), figures (true),
%     D (détections à réutiliser, []), verbose, window ([] ou [t0 t1] : suivi sur une fenêtre)
%   R : PF (plateau), nav (pose estimée), world, S, D (détections), TR (pistes), M (métriques), figs
%   Les capteurs sont sur le plateau (la charge) ; la dynamique des drones n'est pas simulée.
def = struct('name', 'S', 'env', 'foret', 'world_opt', {{}}, 'objects', [], ...
    'center', [0; 0], 'h', 60, 'V', 50/3.6, 'cap', 0, 'T', 30, 'nav', 1, 'arch', 'C', 'lidar360', 0, ...
    'filter', 'cv', 'seed', 7, 'figures', true, 'assoc', 'gnn', 'mode', 'central', 'D', [], ...
    'verbose', true, 'window', []);
fn = fieldnames(def); for k = 1:numel(fn), if ~isfield(cfg, fn{k}), cfg.(fn{k}) = def.(fn{k}); end, end

% 1. Plateau porte-capteurs (trajectoire imposée, sans dynamique)
PF = init_platform('p0', [cfg.center(:); cfg.h], 'V', cfg.V, 'cap', cfg.cap);
% 2. Monde
world = init_world(cfg.env, cfg.world_opt{:});
if ~isempty(cfg.objects)
    world.objects = [world.objects, cfg.objects];
    world = prepare_world_arrays(world);
end
% 3. Capteurs du plateau : position (IMU + GNSS -> pose estimée) puis perception
S = init_sensor_params(cfg.arch, cfg.lidar360);
nav = [];
if cfg.nav
    nav = estimate_platform_pose(PF, S, cfg.T);
    if cfg.verbose, fprintf('[%s] localisation du plateau (IMU + GNSS) : %.2f m RMS, cap %.2f° RMS\n', cfg.name, nav.rms_pos, rad2deg(nav.rms_yaw)); end
end
if isempty(cfg.D)
    D = platform_sensor_detections(PF, S, world, struct('seed', cfg.seed, 't1', cfg.T, 'nav', nav));
else
    D = cfg.D;
end
if cfg.verbose, fprintf('[%s] architecture %s : %d détections\n', cfg.name, S.arch.name, numel(D.t)); end
% 4. Suivi (sol et canopée sous la tranche de vol écartés, 250 m autour du plateau)
env = collision_envelope(PF);
o = struct('filter', cfg.filter, 'assoc', cfg.assoc, 'mode', cfg.mode, 'z_min', env.z_bas - 3, 'r_max', 250, ...
    'center', @(t) platform_state(PF, t), 't1', cfg.T);
if ~isempty(cfg.window), o.t0 = cfg.window(1); o.t1 = cfg.window(2); end   % suivi sur une fenêtre
tic; TR = run_tracker(D, o);
if cfg.verbose, fprintf('[%s] suivi (%s/%s/%s) en %.1f s, %.0f groupes / pas en moyenne\n', cfg.name, cfg.filter, cfg.assoc, cfg.mode, toc, mean(TR.n_clusters)); end
% 5. Métriques
M = perception_metrics(D, TR, PF, world, cfg.verbose, sprintf('%s - architecture %s', cfg.name, S.arch.name));
M.nav_rms_pos = NaN; M.nav_rms_yaw = NaN;
if ~isempty(nav), M.nav_rms_pos = nav.rms_pos; M.nav_rms_yaw = nav.rms_yaw; end
R = struct('cfg', cfg, 'PF', PF, 'nav', nav, 'world', world, 'S', S, 'D', D, 'TR', TR, 'M', M, 'figs', {{}});
if cfg.figures
    R.figs = plot_perception_scenario(R);
end
end

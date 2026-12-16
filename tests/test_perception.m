function tests = test_perception
%TEST_PERCEPTION  Tests à solution connue : monde, plateau, capteurs, localisation, suivi, risque.
%   Lancer : >> startup_sim ; results = runtests('tests')
tests = functiontests(localfunctions);
end

function setupOnce(tc)
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if ~exist('init_platform', 'file')
    run(fullfile(racine, 'startup_sim.m'));
end
tc.TestData.PF = init_platform();          % plateau porte-capteurs (chaîne de perception)
end

% ----------------------------------------------------------------- monde
function testClosestPointShapes(tc)
q = [10; 0; 5];
o = make_obstacle('c', 'pylone_mat', 'cyl', 'p', [0; 0; 0], 'r', 1, 'h', 20);
[c, d] = obstacle_closest_point(o, 0, q);
tc.verifyEqual(c, [1; 0; 5], 'AbsTol', 1e-12); tc.verifyEqual(d, 9, 'AbsTol', 1e-12);
o = make_obstacle('s', 'ligne', 'seg', 'p', [0; -50; 5], 'p2', [0; 50; 5], 'r', 0);
[~, d] = obstacle_closest_point(o, 0, q); tc.verifyEqual(d, 10, 'AbsTol', 1e-12);
o = make_obstacle('b', 'oiseau', 'sphere', 'p', [0; 0; 5], 'r', 2, 'motion', 'cv', 'v', [1; 0; 0]);
[~, d, v] = obstacle_closest_point(o, 3, q); tc.verifyEqual(d, 5, 'AbsTol', 1e-12);
tc.verifyEqual(v, [1; 0; 0]);
o = make_obstacle('v', 'vehicule', 'box', 'p', [0; 0; 0], 'p2', [2; 2; 2]);
[~, d] = obstacle_closest_point(o, 0, q); tc.verifyEqual(d, hypot(8, 3), 'AbsTol', 1e-12);
end

function testScenarioUniqueWorld(tc)
% Scénario unique (16/12) : même ligne HT que la forêt, pas de panache, chantier avec une
% flèche de grue qui coupe la route à l'altitude du plateau.
w = init_world('foret_chantier');
noms = {w.objects.name};
tc.verifyTrue(any(startsWith(noms, 'conducteur_')));
tc.verifyTrue(all(ismember({'grue_mat', 'grue_fleche', 'batiment_chantier'}, noms)));
tc.verifyEmpty(w.smoke_zones);
cfg = scenario_config('SU');
tc.verifyEqual(cfg.env, 'foret_chantier');
f = w.objects(strcmp(noms, 'grue_fleche'));
tc.verifyLessThan(abs(f.p(3) - cfg.h), 7.5);                   % dans la tranche du volume protégé
tc.verifyGreaterThan(cfg.center(1) + cfg.V*cfg.T, f.p(1));     % la route atteint le chantier
end

function testVectorizedClosestPointsMatchScalar(tc)
w = init_world('foret', 'trees', 30);
q = [300; 10; 50]; t = 4;
[C, ~, ~, ids] = world_closest_points(w, t, q);
for k = 1:numel(ids)
    c = obstacle_closest_point(w.objects(ids(k)), t, q);
    tc.verifyEqual(C(:, k), c, 'AbsTol', 1e-9);
end
tc.verifyEqual(sort(ids), 1:numel(w.objects));
end

function testSmokeDensity(tc)
w = init_world('foret');
tc.verifyEqual(smoke_density(w, [0; 0; 50], [100; 0; 50]), 0);                % hors panache
tc.verifyGreaterThan(smoke_density(w, [520; 30; 50], [600; 30; 50]), 0.7);     % dans le panache
end

% ----------------------------------------------------------------- perception
function testClusterMergesCloseDetections(tc)
pos = [0 0 0; 1 0 0; 50 0 0];
cov = repmat(reshape(0.01*eye(3), 1, 9), 3, 1);
Cl = cluster_detections(pos, cov, 2.5);
tc.verifyEqual(numel(Cl.n), 2);
tc.verifyEqual(sort(Cl.n).', [1 2]);
end

function testCollisionRiskStaticObstacleAhead(tc)
PF = tc.TestData.PF; env = collision_envelope(PF);
V = norm(PF.vel);
% obstacle fixe sur la route, 100 m devant le plateau, à mi-hauteur de l'enveloppe
p = [PF.p0(1) + 100; PF.p0(2); env.z_mid];
ttc = assess_collision_risk(p, [0; 0; 0], 0, PF, env);
tc.verifyEqual(ttc, (100 - env.R)/V, 'AbsTol', 0.05);
% même obstacle 40 m à côté de la route : pas de collision
ttc2 = assess_collision_risk(p + [0; 40; 0], [0; 0; 0], 0, PF, env);
tc.verifyEqual(ttc2, Inf);
% obstacle trop bas : pas de collision
ttc3 = assess_collision_risk([p(1:2); env.z_bas - 5], [0; 0; 0], 0, PF, env);
tc.verifyEqual(ttc3, Inf);
% à t = 4 s, le plateau a avancé de 4 V : TTC diminué d'autant
ttc4 = assess_collision_risk(p, [0; 0; 0], 4, PF, env);
tc.verifyEqual(ttc4, ttc - 4, 'AbsTol', 0.05);
end

function testSensorBudgetIsConsistent(tc)
B = sensor_budget('B', 0, false);
C = sensor_catalog(); A = sensor_architecture('B');
m = sum(cellfun(@(s) C.(s).mass, {A.mounts.sensor})) + C.(A.computer).mass;
tc.verifyEqual(B.platform_mass, 1.2*m, 'RelTol', 1e-12);
B1 = sensor_budget('B', 1, false);
tc.verifyEqual(B1.platform_mass - B.platform_mass, 1.2*C.lidar_mid360.mass, 'RelTol', 1e-9);
% secteurs fixes vers l'avant : C (radar 100°) voit moins de 30 % de l'horizon à 20 Hz
tc.verifyLessThan(sensor_budget('C', 0, false, 'ancien').az_coverage, 0.3);
end

% ----------------------------------------------------------------- plateau porte-capteurs
function testPlatformMovesStraight(tc)
% Trajectoire imposée : rectiligne uniforme, attitude fixe alignée sur la route
PF = init_platform('p0', [10; 20; 50], 'V', 12, 'cap', pi/2);
[p, v, Rbw] = platform_state(PF, 5);
tc.verifyEqual(p, [10; 80; 50], 'AbsTol', 1e-12);
tc.verifyEqual(v, [0; 12; 0], 'AbsTol', 1e-12);
tc.verifyEqual(Rbw*[1; 0; 0], [0; 1; 0], 'AbsTol', 1e-12);   % x plateau = route
tc.verifyEqual(Rbw*[0; 0; 1], [0; 0; 1], 'AbsTol', 1e-12);   % pas de roulis ni tangage
end

function testDetectionsOfASingleObjectAreUnbiased(tc)
% Un mât fixe devant le plateau : les détections LiDAR sont centrées sur sa surface
PF = init_platform('p0', [0; 0; 60]);
w = init_world('mer');
w.objects = make_obstacle('mat', 'pylone_mat', 'cyl', 'p', [80; 0; 0], 'r', 1, 'h', 80);
w = prepare_world_arrays(w);
D = platform_sensor_detections(PF, init_sensor_params('B', 0), w, struct('seed', 1, 't1', 4));
k = D.truth == 1 & strcmp(D.kind, 'lidar');
tc.assumeGreaterThan(nnz(k), 20);
dxy = hypot(D.pos(k, 1) - 80, D.pos(k, 2) - 0);
tc.verifyLessThan(abs(mean(dxy) - 1), 0.3);    % à ~1 m de l'axe (rayon du mât)
end

function testFixedSectorsDoNotSeeBehind(tc)
% Plateau fixe : C (secteurs avant) ne voit pas un mât derrière ; C4_EXT (radar à droite)
% voit un mât sur la droite
PF = init_platform('p0', [0; 0; 60]);
w = init_world('mer');
w.objects = [make_obstacle('arriere', 'pylone_mat', 'cyl', 'p', [-60; 0; 0], 'r', 1, 'h', 80), ...
             make_obstacle('droite', 'pylone_mat', 'cyl', 'p', [20; -50; 0], 'r', 1, 'h', 80)];
w = prepare_world_arrays(w);
o = struct('seed', 3, 't1', 2);
D = platform_sensor_detections(PF, init_sensor_params('C', 0), w, o);
tc.verifyEqual(nnz(D.truth == 1), 0);
D4 = platform_sensor_detections(PF, init_sensor_params('C4_EXT', 0), w, o);
tc.verifyGreaterThan(nnz(D4.truth == 2 & D4.src == 4), 5);
end

function testEndToEndAlertOnObstacleAhead(tc)
% Chaîne complète (capteurs C sur le plateau, GNN/IMM centralisé) : un mât sur la route à
% 220 m est détecté au-delà de 100 m et alerté avant l'entrée dans l'enveloppe
mat = make_obstacle('mat', 'pylone_mat', 'cyl', 'p', [220; 0; 0], 'r', 1, 'h', 120);
cfg = struct('name', 'test_e2e', 'env', 'mer', 'objects', mat, 'h', 60, 'T', 16, ...
    'arch', 'C', 'filter', 'imm', 'figures', false, 'verbose', false, 'seed', 5);
R = run_perception_scenario(cfg);
m = R.M.menaces(strcmp({R.M.menaces.name}, 'mat'));
tc.verifyNotEmpty(m);
tc.verifyGreaterThan(m.d_det, 100);
tc.verifyGreaterThan(m.temps_alerte, 30/R.PF.V);
end

% ----------------------------------------------------------------- choix capteurs / algorithmes
function testSensorVariantsOfC(tc)
% Variantes de C : 4e capteur -> plus lourd ; radar grand angle -> plus léger, plus large
b = @(a) sensor_budget(a, 0, false);
tc.verifyEqual(numel(sensor_architecture('C4_EXT').mounts), 4);
tc.verifyEqual(numel(sensor_architecture('C4_2R').mounts), 4);
tc.verifyGreaterThan(b('C4_2R').platform_mass, b('C4_EXT').platform_mass);
tc.verifyGreaterThan(b('C4_EXT').platform_mass, b('C').platform_mass);
tc.verifyLessThan(b('C_LARGE').platform_power, b('C').platform_power);
tc.verifyGreaterThan(b('C4_EXT').az_coverage, b('C').az_coverage);
end

function testGospa(tc)
X = [0 10; 0 0; 0 0];
tc.verifyEqual(gospa_metric(X, X, 10), 0, 'AbsTol', 1e-12);                 % suivi parfait
tc.verifyEqual(gospa_metric(X, X(:, 1) + [1; 0; 0], 10), sqrt(1 + 50), 'AbsTol', 1e-9);   % 1 m + 1 manqué
tc.verifyEqual(gospa_metric(X, [X, [50; 0; 0]], 10), sqrt(50), 'AbsTol', 1e-9);          % 1 fausse piste
tc.verifyEqual(gospa_metric(zeros(3, 0), zeros(3, 0), 10), 0);
end

function testTrackerVariantsFollowAMovingTarget(tc)
% Cible à 10 m/s vue par 4 capteurs à 20 Hz (bruit 0,5 m) : GNN, JPDA et décentralisé
% (1 pisteur par capteur + trackFuser) gardent une piste confirmée à moins de 2 m
dt = 0.05; t = (dt:dt:4).'; nd = 4; rs = RandStream('mt19937ar', 'Seed', 3);
T = kron(t, ones(nd, 1)); dr = repmat((1:nd).', numel(t), 1);
pos = [100 - 10*T, 20 + 0*T, 60 + 0*T] + 0.5*rs.randn(numel(T), 3);
D = struct('t', T, 'src', dr, 'pos', pos, 'cov', repmat(reshape(0.25*eye(3), 1, 9), numel(T), 1), ...
    'truth', ones(numel(T), 1));
for v = {{'gnn', 'central', 'cv'}, {'jpda', 'central', 'imm'}, {'gnn', 'decentral', 'cv'}}
    TR = run_tracker(D, struct('assoc', v{1}{1}, 'mode', v{1}{2}, 'filter', v{1}{3}));
    s = TR.tracks{end};
    tc.verifyNotEmpty(s, strjoin(v{1}, '/'));
    if isempty(s), continue, end
    e = min(arrayfun(@(q) norm(q.pos - [100 - 10*t(end), 20, 60]), s));
    tc.verifyLessThan(e, 2, strjoin(v{1}, '/'));
    tc.verifyGreaterThan(TR.cpu_step, 0);
end
end

function testPlatformLidar360Detects(tc)
% Option LiDAR 360° sous le plateau : un mât à 15 m sur le CÔTÉ est vu (source nS + 1)
PF = init_platform('p0', [0; 0; 60]);
w = init_world('mer');
w.objects = make_obstacle('mat', 'pylone_mat', 'cyl', 'p', [0; 15; 0], 'r', 0.5, 'h', 120);
w = prepare_world_arrays(w);
o = struct('seed', 2, 't1', 2);
D1 = platform_sensor_detections(PF, init_sensor_params('C', 1), w, o);
D0 = platform_sensor_detections(PF, init_sensor_params('C', 0), w, o);
n360 = numel(sensor_architecture('C').mounts) + 1;
tc.verifyGreaterThan(nnz(D1.src == n360 & D1.truth == 1), 5);
tc.verifyEqual(nnz(D0.src == n360), 0);
end

function testPlatformPoseEstimate(tc)
% Capteurs de position du plateau (IMU + magnétomètre + GNSS, EKF) : la pose estimée converge
% (erreur initiale 2,4 m et 10° de cap) vers la précision du GNSS et un cap à quelques degrés
PF = init_platform('p0', [0; 0; 60]);
E = estimate_platform_pose(PF, init_sensor_params('C'), 30);
tc.verifyLessThan(E.rms_pos, 3);
tc.verifyLessThan(rad2deg(E.rms_yaw), 6);      % plateau sans manœuvre : cap mal observé (voir docs)
end

function testCustomSensorModelIsUsed(tc)
% Point de branchement des modèles capteurs : un modèle de démonstration (1 détection fixe à
% 50 m dans l'axe) remplace le modèle par défaut du radar, et sa détection est bien projetée
% 50 m devant le capteur
PF = init_platform('p0', [0; 0; 60]);
w = prepare_world_arrays(init_world('mer'));
S = init_sensor_params('C', 0);
S.catalog.radar_77g.model = @modele_demo;
S.catalog.radar_77g.far_rate = 0;
D = platform_sensor_detections(PF, S, w, struct('seed', 1, 't1', 1));
k = D.src == 1;
tc.verifyGreaterThan(nnz(k), 10);
tc.verifyEqual(D.range(k), 50*ones(nnz(k), 1));
tc.verifyEqual(vecnorm(D.pos(k, :) - D.spos(k, :), 2, 2), 50*ones(nnz(k), 1), 'AbsTol', 1e-9);
tc.verifyEqual(D.pos(k, 2), D.spos(k, 2), 'AbsTol', 1e-9);       % dans l'axe (route vers l'Est)
end

% ----------------------------------------------------------------- LiDAR RoboSense (tableau)
function testLidarRoboSenseCatalog(tc)
% Les 17 LiDAR du tableau sont au catalogue, avec le modèle à lancer de rayons et un prix
C = sensor_catalog();
f = fieldnames(C); f = f(strncmp(f, 'lidar_rs_', 9));
tc.verifyEqual(numel(f), 17);
for k = 1:numel(f)
    c = C.(f{k});
    tc.verifyEqual(c.model, 'sensor_model_lidar_raycast', f{k});
    tc.verifyGreaterThan(c.mass, 0, f{k}); tc.verifyGreaterThan(c.power, 0, f{k});
    tc.verifyGreaterThan(c.res_az, 0, f{k}); tc.verifyGreaterThan(c.fov_h, 0, f{k});
    tc.verifyEqual(numel(c.range), numel(C.classes), f{k});
end
tc.verifyEqual(nnz(arrayfun(@(k) isnan(C.(f{k}).price_eur), 1:numel(f))), 1);   % seul l'E2 n'a pas de prix
tc.verifyEqual(C.lidar_rs_em4.n_lines, 1080);
end

function testLidarArchitectures(tc)
% 'LIDAR_<ID>' : un LiDAR seul ; '<ARCH>+<capteur>' : un capteur de plus
A = sensor_architecture('LIDAR_RS_M1P');
tc.verifyEqual(numel(A.mounts), 1); tc.verifyEqual(A.mounts(1).sensor, 'lidar_rs_m1p');
tc.verifyEqual(sensor_architecture('LIDAR_M1P').mounts(1).sensor, 'lidar_rs_m1p');
A = sensor_architecture('C+lidar_rs_em4');
tc.verifyEqual(numel(A.mounts), 4); tc.verifyEqual(A.mounts(4).sensor, 'lidar_rs_em4');
tc.verifyEqual(sensor_architecture('LIDAR_RS_RP128').mounts(1).pitch, 0);        % 360° à plat
tc.verifyError(@() sensor_architecture('C+capteur_inconnu'), 'sensor_architecture:capteur');
end

function testProposedLidarArchitectures(tc)
% Architectures LiDAR L1 à L4 (docs\architectures_lidar.md) : géométrie des champs et coût,
% avec les anciennes exigences (tranche de vol vue à 100 m, 20 Hz) pour lesquelles elles ont été conçues
C = sensor_catalog();
L1 = sensor_budget('L1', 0, false, 'ancien');
tc.verifyEqual(L1.el_front, [-21 21], 'AbsTol', 0.3);          % 2 x 25° empilés (+8,5 / -8,5°)
tc.verifyFalse(L1.el_front_gap);
tc.verifyEqual(L1.rate_band, 20);                                % recouvrement : 2 x 10 Hz
tc.verifyEqual(L1.az_coverage, 1/3, 'AbsTol', 0.01);
tc.verifyEqual(L1.cost_eur, 2*C.lidar_rs_m1p.price_eur + C.(sensor_architecture('L1').computer).price_eur, 'RelTol', 1e-12);
tc.verifyEqual(sensor_budget('L3', 0, false, 'ancien').rate_band, 10);     % EM4 seul devant : 10 Hz
tc.verifyGreaterThan(sensor_budget('L3', 0, false).az_coverage_all, 0.8);   % flancs vus
tc.verifyEqual(sensor_budget('L4', 0, false).az_coverage_all, 1);           % Fairy 360°
tc.verifyGreaterThanOrEqual(sensor_budget('L2', 0, false, 'ancien').rate_band, 40);   % radar + 2 EMX
end

function testSensorBudgetCost(tc)
% Coût d'achat = somme des prix du catalogue (capteurs + calculateur, hors intégration)
C = sensor_catalog();
B = sensor_budget('C', 0, false);
tc.verifyEqual(B.cost_eur, C.radar_77g.price_eur + C.cam_tele.price_eur + C.cam_thermal.price_eur + ...
    C.(sensor_architecture('C').computer).price_eur, 'RelTol', 1e-12);
B1 = sensor_budget('C+lidar_rs_m1p', 0, false);
cpu = @(a) C.(sensor_architecture(a).computer).price_eur;          % le calculateur suit la charge (choisir_calculateur)
tc.verifyEqual(B1.cost_eur - B.cost_eur, C.lidar_rs_m1p.price_eur + cpu('C+lidar_rs_m1p') - cpu('C'), 'RelTol', 1e-9);
tc.verifyTrue(isnan(sensor_budget('LIDAR_RS_E2', 0, false).cost_eur));          % prix non publié
end

function testRaycastLidarIsUnbiased(tc)
% Lancer de rayons : un mât devant le plateau, les points tombent sur sa surface (rayon 1 m)
PF = init_platform('p0', [0; 0; 60]);
w = init_world('mer');
w.objects = make_obstacle('mat', 'pylone_mat', 'cyl', 'p', [80; 0; 0], 'r', 1, 'h', 80);
w = prepare_world_arrays(w);
for a = {'LIDAR_RS_M1P', 'LIDAR_RS_FAIRY96'}
    D = platform_sensor_detections(PF, init_sensor_params(a{1}, 0), w, struct('seed', 1, 't1', 3));
    k = D.truth == 1;
    tc.assumeGreaterThan(nnz(k), 20, a{1});
    dxy = hypot(D.pos(k, 1) - 80, D.pos(k, 2));
    tc.verifyLessThan(abs(mean(dxy) - 1), 0.1, a{1});
end
end

function testRaycastThinWireNeedsResolution(tc)
% Un conducteur de 15 mm en travers de la route à 120 m : nombre d'impacts croissant avec la
% finesse de la grille (EM4 >> M1 Plus) ; le Helios 16 (lignes à 2°) passe à côté
PF = init_platform('p0', [0; 0; 60]);
w = init_world('mer');
w.objects = make_obstacle('fil', 'ligne', 'seg', 'p', [120; -150; 60.3], 'p2', [120; 150; 60.3], 'r', 0.015);
w = prepare_world_arrays(w);
n = @(id) impacts_(PF, w, id);
tc.verifyGreaterThanOrEqual(n('lidar_rs_m1p'), 2);
tc.verifyGreaterThan(n('lidar_rs_em4'), 10*n('lidar_rs_m1p'));
tc.verifyEqual(n('lidar_rs_h16'), 0);
end

function testRaycastOcclusion(tc)
% Un bâtiment entre le plateau et un mât masque le mât ; le relief aussi
PF = init_platform('p0', [0; 0; 60]);
w = init_world('mer');
mat = make_obstacle('mat', 'pylone_mat', 'cyl', 'p', [100; 0; 0], 'r', 1, 'h', 80);
mur = make_obstacle('mur', 'vehicule', 'box', 'p', [50; 0; 40], 'p2', [2; 20; 40]);
w.objects = mat; w = prepare_world_arrays(w);
tc.verifyGreaterThan(impacts_(PF, w, 'lidar_rs_m1p', 1), 20);
w.objects = [mat, mur]; w = prepare_world_arrays(w);
tc.verifyEqual(impacts_(PF, w, 'lidar_rs_m1p', 1), 0);
w.objects = mat; w.hills = [50 0 90 10]; w = prepare_world_arrays(w);    % colline de 90 m à mi-chemin
tc.verifyEqual(impacts_(PF, w, 'lidar_rs_m1p', 1), 0);
end

% ----------------------------------------------------------------- radars réels (tableau)
function testRadarCatalogFromWorkbook(tc)
% Les 6 radars de la feuille « Radar » sont au catalogue (sensor_catalog_radar, généré par
% make_radar_catalog) : entrée complète, portée par classe R ~ SER^(1/4), prix ou NaN (sur devis)
C = sensor_catalog();
f = fieldnames(C); f = f(strncmp(f, 'radar_', 6) & ~ismember(f, {'radar_60g', 'radar_77g', 'radar_77g_large'}));
tc.verifyEqual(sort(f).', sort({'radar_ars548', 'radar_drv152', 'radar_drv169', 'radar_mr72', ...
    'radar_iwr6843', 'radar_echoflight'}));
champs = {'label', 'ref', 'src', 'kind', 'rate', 'fov_h', 'fov_v', 'range', 'sigma_r', 'sigma_ang', ...
    'sigma_vr', 'pd_near', 'far_rate', 'latency', 'mass', 'power', 'smoke', 'night', 'measures_range', ...
    'price_eur', 'price_type', 'ser_classes', 'mount_pitch', 'mount_r'};
for k = 1:numel(f)
    c = C.(f{k});
    tc.verifyEqual(c.kind, 'radar', f{k});
    tc.verifyTrue(all(isfield(c, champs)), f{k});
    tc.verifyEqual(numel(c.range), numel(C.classes), f{k});
    tc.verifyEqual(c.range, round(c.range_ref*(c.ser_classes/c.ser_ref).^(1/4)), f{k});
    tc.verifyGreaterThan(c.mass, 0, f{k}); tc.verifyGreaterThan(c.power, 0, f{k});
end
tc.verifyEqual(C.radar_ars548.range(2), 240, 'AbsTol', 2);       % pylône : 300 m x (4/10)^(1/4)
tc.verifyEqual(C.radar_mr72.range(2), 57, 'AbsTol', 1);          % pylône : 40 m x 4^(1/4)
tc.verifyTrue(isnan(C.radar_drv152.price_eur) && isnan(C.radar_drv169.price_eur));   % sur devis
tc.verifyGreaterThan(C.radar_ars548.price_eur, 1000);
% les SER par classe redonnent les portées du radar générique de C (voiture 250 m)
tc.verifyEqual(C.radar_77g.range, round(250*(C.radar_ars548.ser_classes/10).^(1/4)), 'AbsTol', 3);
end

function testRadarArchitectures(tc)
% 'RADAR_<ID>' : un radar seul ; 'C_<ID>' : C avec le radar avant remplacé ;
% '+capteur@lacet@site' : capteur ajouté et orienté ; R1 à R4 : architectures radar / mixtes
[noms, radars] = radar_variants();
autres = {sensor_architecture('C').mounts(2:end).sensor};
for k = 2:numel(noms)
    A = sensor_architecture(noms{k});
    tc.verifyEqual(A.mounts(1).sensor, radars{k}, noms{k});
    tc.verifyEqual({A.mounts(2:end).sensor}, autres, noms{k});
end
A = sensor_architecture('RADAR_ARS548');
tc.verifyEqual(numel(A.mounts), 1); tc.verifyEqual(A.mounts(1).sensor, 'radar_ars548');
A = sensor_architecture('C_ARS548+radar_mr72@90+radar_mr72@-90@-10');
tc.verifyEqual(numel(A.mounts), 5);
tc.verifyEqual(A.mounts(4).yaw, pi/2, 'AbsTol', 1e-12);
tc.verifyEqual(A.mounts(4).r(1:2), [0; 0.5], 'AbsTol', 1e-12);    % au bord du plateau, à gauche
tc.verifyEqual(A.mounts(5).pitch, deg2rad(-10), 'AbsTol', 1e-12);
tc.verifyError(@() sensor_architecture('C+radar_mr72@gauche'), 'sensor_architecture:montage');
tc.verifyError(@() sensor_architecture('C+radar_inconnu'), 'sensor_architecture:capteur');
n = cellfun(@(a) numel(sensor_architecture(a).mounts), {'R1', 'R2', 'R3', 'R4'});
tc.verifyEqual(n, [5 4 3 4]);
tc.verifyTrue(any(strncmp({sensor_architecture('R3').mounts.sensor}, 'lidar_rs_', 9)));   % mixte
tc.verifyEqual(radar_variants('mixtes'), {'C_ARS548', 'R1', 'R2', 'R3', 'R4'});
end

function testRealRadarRangeOnAMast(tc)
% Mât sur la route, de 150 à 122 m pendant l'essai : vu par l'ARS 548 (pylône ~240 m), avec
% des détections à ~1 m de l'axe ; jamais par le MR72 (pylône ~57 m)
PF = init_platform('p0', [0; 0; 60]);
w = init_world('mer');
w.objects = make_obstacle('mat', 'pylone_mat', 'cyl', 'p', [150; 0; 0], 'r', 1, 'h', 120);
w = prepare_world_arrays(w);
o = struct('seed', 4, 't1', 2);
D = platform_sensor_detections(PF, init_sensor_params('C_ARS548', 0), w, o);
k = D.src == 1 & D.truth == 1;
tc.verifyGreaterThan(nnz(k), 20);
tc.verifyLessThan(abs(mean(hypot(D.pos(k, 1) - 150, D.pos(k, 2))) - 1), 0.5);
D = platform_sensor_detections(PF, init_sensor_params('C_MR72', 0), w, o);
tc.verifyEqual(nnz(D.src == 1 & D.truth == 1), 0);
end

function testRealRadarBudget(tc)
% EchoFlight : +25 W au moins ; MR72 plus léger que le radar générique ; exigence 20 Hz : un
% radar seul sous 20 Hz ne compte pas dans la portée « utile » ; coût = prix du tableau ;
% R1 (MR72 sur les côtés) voit plus d'horizon que C
b = @(a) sensor_budget(a, 0, false, 'ancien');     % exigence 20 Hz (avant Novalta 08/12)
C = sensor_catalog();
tc.verifyGreaterThan(b('C_ECHOFLIGHT').platform_power, b('C').platform_power + 25);
tc.verifyLessThan(b('C_MR72').platform_mass, b('C').platform_mass);
tc.verifyTrue(b('RADAR_ARS548').rate_ok(1));
tc.verifyTrue(sensor_budget('RADAR_ECHOFLIGHT', 0, false).rate_ok(1));   % Novalta 08/12 : 5 Hz suffisent
tc.verifyFalse(b('RADAR_ECHOFLIGHT').rate_ok(1));     % 10 Hz seul (dans C, les caméras complètent la tranche)
tc.verifyFalse(b('RADAR_MR72').rate_ok(1));
tc.verifyEqual(b('C_ARS548').cost_eur - b('C').cost_eur, C.radar_ars548.price_eur - C.radar_77g.price_eur, 'AbsTol', 1e-6);
tc.verifyTrue(isnan(b('C_DRV152').cost_eur));                          % prix sur devis
tc.verifyGreaterThan(b('R1').az_coverage_all, b('C').az_coverage_all + 0.3);
end

function n = impacts_(PF, w, id, j)
% Impacts d'une trame du LiDAR id (seul, monté selon son type) sur l'objet j (défaut 1)
if nargin < 4, j = 1; end
C = sensor_catalog(); c = C.(id); c.far_rate = 0;
[p, v, Rbw] = platform_state(PF, 0);
Rm = [cos(-c.mount_pitch) 0 sin(-c.mount_pitch); 0 1 0; -sin(-c.mount_pitch) 0 cos(-c.mount_pitch)];
ctx = struct('t', 0, 'sp', p + Rbw*c.mount_r, 'Rs', Rbw*Rm, 'vs', v, 'world', w, ...
    'rs', RandStream('mt19937ar', 'Seed', 1), 'Tk', 0.1, 'lidar_pts', 4);
M = sensor_model_lidar_raycast(c, ctx);
n = 0;
if ~isempty(M)
    k = [M.truth] == j;
    if any(k), n = M(find(k, 1)).n_hits; end
end
end

function M = modele_demo(~, ~)
M = struct('r', 50, 'az', 0, 'el', 0, 'sr', 1, 'sa', 0.01, 'se', 0.01, 'vr', NaN, 'truth', 0, 'class', 0);
end

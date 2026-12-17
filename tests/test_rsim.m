function tests = test_rsim
%TEST_RSIM  Export vers RSim (sans RSim) ; concordance des impacts LiDAR si RSim répond.
%   Lancer : >> startup_sim ; runtests('tests/test_rsim.m')
%   Le dernier test n'est joué que si RSim tourne avec rsim\compare_rsim.json (compare_rsim('export')),
%   sinon il est marqué incomplet.
tests = functiontests(localfunctions);
end

function setupOnce(tc)
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if ~exist('init_platform', 'file')
    run(fullfile(racine, 'startup_sim.m'));
end
tc.TestData.dossier = tempname;
mkdir(tc.TestData.dossier);
end

function teardownOnce(tc)
rmdir(tc.TestData.dossier, 's');
end

% ----------------------------------------------------------------- export
function testExportReproducesTheRaycastGrid(tc)
% Pour chaque LiDAR du tableau : les directions tirées par RSim (grille relue dans le JSON avec les
% règles de RSim, src/lidar.rs) sont celles de grid_ (sensor_model_lidar_raycast), azimut retourné.
C = sensor_catalog();
ids = fieldnames(C); ids = ids(startsWith(ids, 'lidar_rs_'));
for k = 1:numel(ids)
    arch = ['LIDAR_' upper(extractAfter(ids{k}, 'lidar_rs_'))];
    f = fullfile(tc.TestData.dossier, [arch '.json']);
    evalc('export_rsim(arch, ''file'', f)');      % sans affichage
    J = jsondecode(fileread(f));
    L = J.Vehicles.Charge.Sensors.([ids{k} '_1']);
    [azN, elN] = grille_novalta_(C.(ids{k}));
    [azR, elR] = grille_rsim_(L);
    tc.verifyEqual(numel(azR), numel(azN), ids{k});
    tc.verifyEqual(sort(elR), sort(elN), 'AbsTol', 1e-9, ids{k});
    ecart = abs(mod(-azR(:) - azN(:).' + 180, 360) - 180);   % azimut FRD -> FLU, à 360° près
    tc.verifyLessThan(max(min(ecart, [], 2)), 1e-6, ids{k});
    tc.verifyLessThan(max(min(ecart, [], 1)), 1e-6, ids{k});
end
end

function testExportedWorldIsInNed(tc)
o = make_obstacle('b', 'vehicule', 'box', 'p', [30; -6; 48], 'p2', [1; 2; 8]);
f = fullfile(tc.TestData.dossier, 'monde.json');
evalc('export_rsim(''LIDAR_AIRY'', ''file'', f, ''objects'', o)');
J = jsondecode(fileread(f));
B = J.RSim.World.Boxes;
tc.verifyEqual(J.RSim.World.Type, 'Boxes');
tc.verifyEqual(B(1).Min(:), [-8; 29; -56]);       % x Nord = y ENU, y Est = x ENU, z Bas = -z ENU
tc.verifyEqual(B(1).Max(:), [-4; 31; -40]);
tc.verifyEqual(B(1).Block, 'minecraft:yellow_concrete');
tc.verifyEqual(J.RSim.Classes.Names{7}, 'vehicule');
tc.verifyEqual(numel(fieldnames(J.RSim.Classes.Blocks)), 12);   % motifs de blocs -> classes
end

% ----------------------------------------------------------------- repères
function testMountsGiveTheSamePose(tc)
% Pose d'un capteur dans RSim (véhicule NED + montage AirSim, rotation ZYX) = pose Novalta convertie
rs = RandStream('mt19937ar', 'Seed', 3);
for k = 1:50
    m = struct('sensor', 'x', 'yaw', pi*(2*rs.rand - 1), 'pitch', 2*pi/3*(2*rs.rand - 1), 'r', rs.randn(3, 1));
    q = rs.randn(4, 1); q = q/norm(q);
    Rbw = quat_to_rotmat(q); pp = 100*rs.randn(3, 1); org = 10*rs.randn(3, 1);
    Rm = rz_(m.yaw)*ry_(-m.pitch);                          % platform_sensor_detections
    [sp_ned, Rs_ned] = rsim_frames(pp + Rbw*m.r, Rbw*Rm, org);
    [p_ned, R_ned] = rsim_frames(pp, Rbw, org);             % véhicule RSim
    a = rsim_mount(m);
    Ra = rz_(deg2rad(a.Yaw))*ry_(deg2rad(a.Pitch));         % Quat::from_euler(0, Pitch, Yaw) d'AirSim
    tc.verifyEqual(p_ned + R_ned*[a.X; a.Y; a.Z], sp_ned, 'AbsTol', 1e-9);
    tc.verifyEqual(R_ned*Ra, Rs_ned, 'AbsTol', 1e-12);
end
end

function testQuaternionRoundTrip(tc)
rs = RandStream('mt19937ar', 'Seed', 5);
for k = 1:200
    q = rs.randn(4, 1); q = q/norm(q); q = q*sign(q(1));
    tc.verifyEqual(rotmat_to_quat(quat_to_rotmat(q)), q, 'AbsTol', 1e-12);
end
end

function testUseLidarModelChangesGridLidarsOnly(tc)
C = use_lidar_model(sensor_catalog(), 'sensor_model_rsim');
tc.verifyEqual(C.lidar_rs_airy.model, 'sensor_model_rsim');
tc.verifyEqual(C.lidar_rs_em4.model, 'sensor_model_rsim');
tc.verifyFalse(isfield(C.lidar_mid360, 'model') && strcmp(C.lidar_mid360.model, 'sensor_model_rsim'));
end

% ----------------------------------------------------------------- avec RSim
function testHitsMatchRsim(tc)
try
    rsim_call('ping');
    rsim_call('getLidarData', 'lidar_rs_airy_1', 'Charge');
catch
    tc.assumeFail('RSim ne tourne pas avec rsim\compare_rsim.json (compare_rsim(''export''), puis rsim --settings ... --fast)');
end
T = compare_rsim();
tc.verifyGreaterThan(sum(T.impacts_matlab), 1000);
% rayons rasants sur les arêtes : au plus 1 % d'écart par boîte
tc.verifyLessThanOrEqual(abs(T.ecart), max(2, 0.01*T.impacts_matlab));
end

% ----------------------------------------------------------------- grilles
function [az, el] = grille_novalta_(c)
% grid_ de sensor_model_lidar_raycast, en degrés (FLU)
fov_h = c.az_lim(2) - c.az_lim(1);
if fov_h >= 2*pi - 1e-6
    naz = max(1, round(2*pi/c.res_az)); dA = 2*pi/naz; az0 = -pi;
else
    dA = c.res_az; naz = floor(fov_h/c.res_az + 1e-9) + 1; az0 = c.az_lim(1);
end
if isfinite(c.n_lines) && c.n_lines >= 2
    nel = c.n_lines; dE = (c.el_lim(2) - c.el_lim(1))/(c.n_lines - 1);
else
    dE = c.res_el; nel = floor((c.el_lim(2) - c.el_lim(1))/c.res_el + 1e-9) + 1;
end
az = rad2deg(az0 + (0:naz - 1)*dA);
el = rad2deg(c.el_lim(1) + (0:nel - 1)*dE);
end

function [az, el] = grille_rsim_(L)
% LidarParams::from_setting de RSim (src/lidar.rs), en degrés (FRD)
w = L.HorizontalFOVEnd - L.HorizontalFOVStart; res = L.HorizontalResolution;
if w >= 360 - 1e-6
    n = max(1, round(360/res)); pas = 360/n;
else
    n = floor(max(w, 0)/res + 1e-9) + 1; pas = res;
end
az = L.HorizontalFOVStart + (0:n - 1)*pas;
nc = L.NumberOfChannels; vu = L.VerticalFOVUpper; vl = L.VerticalFOVLower;
if nc == 1, el = vl; else, el = vu + (vl - vu)*(0:nc - 1)/(nc - 1); end
end

function R = rz_(a)
R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end

function R = ry_(a)
R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end

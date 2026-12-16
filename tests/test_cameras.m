function tests = test_cameras
%TEST_CAMERAS  Caméras, thermiques, événementielles et télémètres réels (feuille « Caméras ») :
%   catalogue généré par make_camera_catalog, modèle de portée, architectures V1 à V7, caméra
%   événementielle, vitesse max sûre avec couverture de l'enveloppe, familles de blocs Simulink.
%   Lancer : >> startup_sim ; results = runtests('tests/test_cameras.m')
tests = functiontests(localfunctions);
end

function setupOnce(~)
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if ~exist('init_platform', 'file'), run(fullfile(racine, 'startup_sim.m')); end
if ~exist('sl_bilan', 'file'), addpath(fullfile(racine, 'simulink')); end
end

% ----------------------------------------------------------------- catalogue
function testCameraCatalogFromWorkbook(tc)
% Les 24 capteurs de la feuille « Caméras » sont au catalogue, complets ; les caméras génériques
% des architectures A à D restent
C = sensor_catalog();
f = fieldnames(sensor_catalog_camera());
tc.verifyEqual(numel(f), 24);
tc.verifyEqual(nnz(startsWith(f, 'telem_')), 4);
champs = {'label', 'ref', 'src', 'kind', 'rate', 'fov_h', 'fov_v', 'range', 'sigma_r', 'sigma_ang', ...
    'sigma_vr', 'pd_near', 'far_rate', 'latency', 'mass', 'power', 'smoke', 'night', ...
    'measures_range', 'price_eur', 'price_type', 'taille', 'mount_pitch', 'mount_r'};
for k = 1:numel(f)
    c = C.(f{k});
    tc.verifyTrue(all(isfield(c, champs)), f{k});
    tc.verifyEqual(numel(c.range), numel(C.classes), f{k});
    tc.verifyGreaterThan(c.mass, 0, f{k}); tc.verifyGreaterThan(c.power, 0, f{k});
    tc.verifyTrue(isfinite(c.price_eur), f{k});
end
tc.verifyTrue(all(isfield(C, {'cam_tele', 'cam_stereo', 'cam_thermal', 'cam_event'})));
tc.verifyEqual(C.cam_evk4_hd.kind, 'event'); tc.verifyEqual(C.telem_tf03_180.kind, 'telemetre');
end

function testRangesMatchWorkbook(tc)
% Les portées par classe du catalogue (camera_catalog_entry) sont celles calculées par les
% formules du classeur (colonnes Portee_*)
racine = fullfile(fileparts(mfilename('fullpath')), '..');
X = readcell(fullfile(racine, 'docs', 'specs_capteurs_lidar_camera.xlsx'), 'Sheet', 'Caméras');
noms = cellfun(@(c) string(c), X(3, :)); noms(ismissing(noms)) = "";
cols = arrayfun(@(n) find(noms == n, 1), ["Portee_arbre", "Portee_pylone", "Portee_ligne", ...
    "Portee_drone", "Portee_oiseau", "Portee_vehicule"]);
ci = find(noms == "id", 1); ck = find(noms == "kind", 1);
C = sensor_catalog();
n = 0;
for r = 5:size(X, 1)
    id = X{r, ci};
    if ~(ischar(id) || isstring(id)) || strlength(string(id)) == 0, continue, end
    pre = 'cam_'; if strcmp(X{r, ck}, 'telemetre'), pre = 'telem_'; end
    cle = [pre lower(char(id))];
    xl = cellfun(@double, X(r, cols));
    tc.verifyEqual(C.(cle).range, xl, 'AbsTol', 1, cle);
    n = n + 1;
end
tc.verifyEqual(n, 24);
end

function testPixelModelIsCalibratedOnGenericCameras(tc)
% La portée « pixels sur cible » est calée sur les caméras génériques : une télé de 30° traitée
% sur 1920 px (cam_tele) et la Boson 640 50° (cam_thermal), à 10 % près
C = sensor_catalog();
h = C.cam_rpi_hq16;                                   % même modèle, autre champ instantané
equiv30 = h.range*(h.ifov/(deg2rad(30)/1920));
tc.verifyEqual(equiv30, C.cam_tele.range, 'RelTol', 0.10);
tc.verifyEqual(C.cam_boson640_50.range, C.cam_thermal.range, 'RelTol', 0.10);
% stéréo : profondeur à 10 % près = fiches Stereolabs (ZED X Mini 2,2 mm : 8 m ; ZED X 4 mm : 35 m)
tc.verifyEqual(C.cam_zedx_mini.range_prof, 8, 'AbsTol', 1.5);
tc.verifyEqual(C.cam_zedx_4mm.range_prof, 35, 'AbsTol', 4);
% ToF plafonnée à sa profondeur max
tc.verifyLessThanOrEqual(max(C.cam_flexx2.range), 4);
end

function testTelemetreRanges(tc)
% TF03 : 70 m à 10 % (fiche) -> 121 m sur un arbre (30 %), plafond 180 m ; un conducteur de
% 22 mm, plus fin que la tache de 0,5°, est vu bien plus près (~23 m)
C = sensor_catalog();
t = C.telem_tf03_180;
tc.verifyEqual(t.range(1), round(70*sqrt(0.3/0.1)));
tc.verifyEqual(t.range(3), 23, 'AbsTol', 1);
tc.verifyLessThan(t.range(3), t.range(1)/4);
tc.verifyEqual(t.mount_pitch, 0);                     % axe sur l'horizon
end

% ----------------------------------------------------------------- architectures
function testLightArchitectures(tc)
% V1 à V7 : Airy + capteur(s) de vision ; capteur seul CAM_<ID> / TELEM_<ID> ; V1 léger et bon marché
for k = 1:7
    A = sensor_architecture(sprintf('V%d', k));
    tc.verifyEqual(A.mounts(1).sensor, 'lidar_rs_airy');
    tc.verifyGreaterThanOrEqual(numel(A.mounts), 2);
end
tc.verifyEqual(sensor_architecture('V4').mounts(3).sensor, 'telem_tf03_180');
A = sensor_architecture('CAM_RPI_GS16');
tc.verifyEqual({A.mounts.sensor}, {'cam_rpi_gs16'});
tc.verifyEqual(A.mounts(1).pitch, 0);                 % télé : axe sur l'horizon
A = sensor_architecture('TELEM_TF03_180');
tc.verifyEqual({A.mounts.sensor}, {'telem_tf03_180'});
B = sensor_budget('V1', 0, false);
tc.verifyLessThan(B.platform_mass, 1.0);
tc.verifyLessThan(B.cost_eur, 2000);
tc.verifyEqual(camera_variants(), {'LIDAR_AIRY', 'V1', 'V2', 'V3', 'V4', 'V5', 'V6', 'V7', 'V8', 'V8_AXE', 'C_ARS548'});
A = sensor_architecture('V8');                         % 16/12 : Airy + 3 caméras à 0°, +45°, -45°
tc.verifyEqual({A.mounts.sensor}, {'lidar_rs_airy', 'cam_rpi_gs6', 'cam_rpi_gs6', 'cam_rpi_gs6'});
tc.verifyEqual(rad2deg([A.mounts(2:4).yaw]), [0 45 -45], 'AbsTol', 1e-9);
tc.verifyEqual(A.computer, 'cpu_orin_nano');           % Orin NX écarté (choisir_calculateur)
B = sensor_budget('V8', 0, false);
tc.verifyLessThan(B.system_mass, exigences().masse_max);
tc.verifyEqual(B.champ_coverage, 1, 'AbsTol', 1e-9);     % champ exigé H ±60°, V -30° / +10° vu à 5 Hz
A = sensor_architecture('V1+telem_tf03_180@0@0');
tc.verifyEqual(numel(A.mounts), 3);
end

% ----------------------------------------------------------------- modèle de détection
function testEventCameraSeesALoomingMastAhead(tc)
% Un mât droit devant, à 15 m : il ne défile pas dans l'image (sur l'axe de vol) mais ses bords
% grossissent ; la caméra événementielle du tableau le voit, la générique (défilement seul) non
PF = init_platform('p0', [0; 0; 60]);
w = init_world('mer');
w.objects = make_obstacle('mat', 'pylone_mat', 'cyl', 'p', [16; 0; 0], 'r', 1, 'h', 80);
w = prepare_world_arrays(w);
o = struct('seed', 2, 't1', 0.3);
D = platform_sensor_detections(PF, init_sensor_params('CAM_EVK4_HD', 0), w, o);
tc.verifyGreaterThan(nnz(D.truth == 1), 5);
D = platform_sensor_detections(PF, init_sensor_params('D', 0), w, o);
tc.verifyEqual(nnz(D.truth == 1 & D.src == 3), 0);
end

function testTelescopicCameraSeesAMastFar(tc)
% Mât sur la route à 220 m : vu par la Blackfly S 25 mm (pylône ~313 m), pas par le grand angle
% SIYI A8 (pylône ~74 m)
PF = init_platform('p0', [0; 0; 60]);
w = init_world('mer');
w.objects = make_obstacle('mat', 'pylone_mat', 'cyl', 'p', [220; 0; 0], 'r', 1, 'h', 120);
w = prepare_world_arrays(w);
o = struct('seed', 4, 't1', 1);
D = platform_sensor_detections(PF, init_sensor_params('CAM_BFS_51S5C_25', 0), w, o);
tc.verifyGreaterThan(nnz(D.truth == 1), 10);
D = platform_sensor_detections(PF, init_sensor_params('CAM_SIYI_A8', 0), w, o);
tc.verifyEqual(nnz(D.truth == 1), 0);
end

% ----------------------------------------------------------------- vitesse max sûre
function testSafeSpeedNeedsTheWholeEnvelope(tc)
% Couverture de l'enveloppe : un télémètre (faisceau de 0,5°) seul ne protège rien, alors que
% l'ancien calcul « dans l'axe » lui donnait une vitesse ; la télé GS 16 mm porte V1 au-delà de
% 45 km/h ; R3 (LiDAR et radar grand angle) ne change pas entre les deux calculs
b = @(a, cv) sl_bilan(sensor_architecture(a), struct('couverture', cv));
tc.verifyEqual(b('TELEM_TF03_180', 'enveloppe').vmax_globale, 0);
tc.verifyGreaterThan(b('TELEM_TF03_180', 'axe').vmax_globale, 0);
v1 = b('V1', 'enveloppe');
tc.verifyGreaterThan(3.6*v1.vmax_globale, 45);
tc.verifyGreaterThan(v1.vmax_globale, b('LIDAR_AIRY', 'enveloppe').vmax_globale);
tc.verifyEqual(b('R3', 'enveloppe').vmax_globale, b('R3', 'axe').vmax_globale, 'AbsTol', 1e-9);
tc.verifyEqual(b('LIDAR_AIRY', 'enveloppe').vmax_globale, b('LIDAR_AIRY', 'axe').vmax_globale, 'AbsTol', 1e-9);
end

% ----------------------------------------------------------------- Simulink
function testSimulinkFamilies(tc)
% Six familles de blocs ; noms courts uniques et valides pour Simulink (pas de « / »)
clear sl_catalogue
K = sl_catalogue();
tc.verifyEqual(unique(K.genres, 'stable'), {'lidar', 'radar', 'camera', 'thermique', ...
    'evenementielle', 'telemetre'});
tc.verifyEqual(numel(unique(K.courts)), numel(K.courts));
tc.verifyFalse(any(contains(K.courts, '/')));
tc.verifyEqual(nnz(strcmp(K.genres, 'telemetre')), 4);
end

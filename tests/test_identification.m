function tests = test_identification
%TEST_IDENTIFICATION  Modèle d'identification : qualité, étiquettes, fusion par piste, scénario.
%   Lancer : >> startup_sim ; results = runtests('tests/test_identification.m')
tests = functiontests(localfunctions);
end

function setupOnce(tc)
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if ~exist('init_platform', 'file')
    run(fullfile(racine, 'startup_sim.m'));
end
tc.TestData.P = identification_params();
C = sensor_catalog();
tc.TestData.cam = C.cam_rpi_gs6;          % caméra mono, 45°, 1456 px traités
end

% ----------------------------------------------------------------- détections
function testQualiteA_N_pixels(tc)
% à N px sur l'arbre (0,5 m), la qualité vaut 0,9 : P(bonne étiquette) = 1/K + (1 - 1/K) 0,9
P = tc.TestData.P; cam = tc.TestData.cam;
r = 0.5/(P.N_ident*cam.ifov);
S = struct('arch', struct('mounts', struct('sensor', 'cam_rpi_gs6')), 'catalog', struct('cam_rpi_gs6', cam));
n = 20000;
D = struct('t', zeros(n, 1), 'src', ones(n, 1), 'class', ones(n, 1), 'range', r*ones(n, 1));
D = identifier_detections(D, S, P, 3);
tc.verifyEqual(mean(D.lab == 1), 1/P.K + (1 - 1/P.K)*0.9, 'AbsTol', 0.01);
end

function testVraisemblanceNormalisee(tc)
% une étiquette = une distribution : sum_c exp(ll(c)) = 1 pour toute détection classée
P = tc.TestData.P; cam = tc.TestData.cam;
S = struct('arch', struct('mounts', struct('sensor', 'cam_rpi_gs6')), 'catalog', struct('cam_rpi_gs6', cam));
n = 300;
D = struct('t', zeros(n, 1), 'src', ones(n, 1), 'class', randi(P.K, n, 1), 'range', 20 + 60*rand(n, 1));
D = identifier_detections(D, S, P, 5);
tc.verifyEqual(sum(exp(D.ll), 2), ones(n, 1), 'AbsTol', 1e-12);
tc.verifyTrue(all(D.npx > 0));
end

function testPasDeClassification(tc)
% télémètre, LiDAR et fausses alarmes : aucune information de classe (ll = 0, lab = 0)
P = tc.TestData.P; cam = tc.TestData.cam;
tel = cam; tel.kind = 'telemetre';
S = struct('arch', struct('mounts', struct('sensor', 'cam_rpi_gs6')), 'catalog', struct('cam_rpi_gs6', tel));
D = struct('t', zeros(4, 1), 'src', ones(4, 1), 'class', [1; 2; 0; 4], 'range', [30; 30; 30; 30]);
D = identifier_detections(D, S, P, 1);
tc.verifyEqual(D.lab, zeros(4, 1));
tc.verifyEqual(D.ll, zeros(4, P.K));
end

% ----------------------------------------------------------------- fusion par piste
function testFusionParPiste(tc)
% piste 7 au-dessus d'un groupe « ligne » (classe 3) pendant 5 pas : identité fusionnée ;
% piste 8 loin de tout groupe : aucune information (distribution uniforme)
P = tc.TestData.P;
TR.t = (0.05:0.05:0.25).';
TR.tracks = cell(5, 1); TR.cl_pos = cell(5, 1); TR.cl_ll = cell(5, 1); TR.cl_taille = cell(5, 1);
ll = log((1 - 0.9)/(P.K - 1))*ones(1, P.K); ll(3) = log(0.9);
for k = 1:5
    TR.tracks{k} = struct('id', {7, 8}, 'pos', {[10 0 5], [100 0 5]}, 'truth', {3, 0});
    TR.cl_pos{k} = [10 0 5];
    TR.cl_ll{k} = ll;
    TR.cl_taille{k} = 1.5;
end
TI = identifier_pistes(TR, P);
a = TI.tracks{5}(1);
tc.verifyEqual(a.classe_hat, 3);
tc.verifyGreaterThan(a.p_max, 0.99);
tc.verifyEqual(a.taille, 1.5, 'AbsTol', 1e-12);
b = TI.tracks{5}(2);
tc.verifyEqual(max(b.p), 1/P.K, 'AbsTol', 1e-12);
end

% ----------------------------------------------------------------- scénario complet
function testScenarioIdentification(tc)
% chaîne complète sur un court scénario : pas d'erreur, champs présents, bornes respectées
arch = 'LIDAR_AIRY+cam_rpi_gs6@0@-10+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10';
R = run_perception_scenario(struct('name', 'T', 'arch', arch, 'T', 8, ...
    'figures', false, 'verbose', false));
tc.verifyTrue(isfield(R.D, 'll'));
tc.verifyTrue(isfield(R.TR, 'cl_ll'));
tc.verifyTrue(isfield(R, 'I'));
tc.verifyGreaterThanOrEqual(R.I.taux_ok, 0);
tc.verifyLessThanOrEqual(R.I.taux_ok, 1);
end

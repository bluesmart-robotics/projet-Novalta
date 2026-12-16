function tests = test_exigences
%TEST_EXIGENCES  Exigences Novalta (08/12) et scénario unique (16/12) dans le simulateur.
%   Lancer : >> startup_sim ; results = runtests('tests/test_exigences.m')
tests = functiontests(localfunctions);
end

function setupOnce(tc)
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if ~exist('init_platform', 'file')
    run(fullfile(racine, 'startup_sim.m'));
end
tc.TestData.E = exigences();
end

function testArretEtPreavis(tc)
% arrêt en 4 s depuis 50 km/h : ≈ 3,5 m/s², ≈ 27,8 m ; préavis = (arrêt + latence) / V ≈ 2,2 s
E = tc.TestData.E;
tc.verifyEqual(E.decel, (50/3.6)/4, 'AbsTol', 1e-12);
tc.verifyEqual(E.d_arret, 27.78, 'AbsTol', 0.01);
tc.verifyEqual(E.d_id, 40);
tc.verifyEqual(E.t_preavis, (E.d_arret + E.V*E.latence)/E.V, 'AbsTol', 1e-12);
end

function testVolumeProtegeNovalta(tc)
% volume par défaut : cylindre R 10 m x H 15 m centré sur la charge ; ancien volume en option
env = collision_envelope(init_platform());
tc.verifyEqual([env.R env.dz_bas env.dz_haut], [10 -7.5 7.5]);
tc.verifyEqual(env.t_danger, tc.TestData.E.t_preavis, 'AbsTol', 1e-12);
env = collision_envelope(init_platform('volume', 'essaim'));
tc.verifyEqual(env.R, 18);
end

function testCalculateurSansOrinNX(tc)
% Orin NX écarté (02/12) : jamais choisi automatiquement ; l'ancien choix reste consultable
for a = {'A', 'B', 'C', 'D', 'C_ARS548', 'L1', 'L2', 'L3', 'L4', 'R1', 'R2', 'R3', 'R4', ...
        'V1', 'V2', 'V3', 'V4', 'V5', 'V6', 'V7', 'V8', 'V8_AXE', 'LIDAR_AIRY'}
    A = sensor_architecture(a{1});
    tc.verifyNotEqual(A.computer, 'cpu_orin_nx', a{1});
    tc.verifyTrue(isfield(A, 'computer_ancien'), a{1});
end
tc.verifyEqual(sensor_architecture('C', 'historique').computer, 'cpu_orin_nx');
end

function testBilanSimulinkSurExigences(tc)
% sl_bilan : valeurs par défaut = exigences Novalta ; plus aucune architecture légère sur Orin NX
E = tc.TestData.E;
B = sl_bilan(sensor_architecture('V8'));
tc.verifyEqual(B.calculateur, 'cpu_orin_nano');
tc.verifyGreaterThan(B.vmax_globale, 0);
B2 = sl_bilan(sensor_architecture('V8'), struct('marge', 18, 'decel', 1.5, 't_reaction', 1, 'f_min', 10, ...
    'dz_haut', 6.2, 'dz_bas', -5.4));
tc.verifyGreaterThan(B.vmax_globale, B2.vmax_globale);    % freinage Novalta plus fort : vitesse max plus haute
tc.verifyEqual(E.f_min, 5);
end

function testScenarioUnique(tc)
% scénario unique : sans fumée ; menaces = grand arbre, conducteurs de la ligne, grue sur la route
cfg = scenario_config('SU');
w = init_world(cfg.env);
tc.verifyEmpty(w.smoke_zones);
w.objects = [w.objects, cfg.objects]; w = prepare_world_arrays(w);
PF = init_platform('p0', [cfg.center; cfg.h], 'V', cfg.V);
env = collision_envelope(PF);
entre = false(1, numel(w.objects));
for t = 0:0.25:cfg.T
    c = platform_state(PF, t) + [0; 0; env.dz_mid]; zp = c(3) - env.dz_mid;
    [C, ~, ~, ids] = world_closest_points(w, t, c);
    in = hypot(C(1, :) - c(1), C(2, :) - c(2)) <= env.R & C(3, :) >= zp + env.dz_bas & C(3, :) <= zp + env.dz_haut;
    entre(ids(in)) = true;
end
noms = {w.objects(entre).name};
tc.verifyTrue(all(ismember({'grand_arbre', 'conducteur_1_1', 'grue_1_mat'}, noms)), strjoin(noms, ', '));
end

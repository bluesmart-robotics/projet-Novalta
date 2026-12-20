function tests = test_simulink_blocs
%TEST_SIMULINK_BLOCS  Blocs Simulink : orientation réglable des capteurs (directions, lacet, site,
%   roulis), rappels du masque, schéma des champs de vue, vol 3D animé.
%   Lancer : >> startup_sim ; results = runtests('tests/test_simulink_blocs.m')
%   (après construire_bibliotheque ; quelques dizaines de secondes)
tests = functiontests(localfunctions);
end

function setupOnce(~)
racine = fullfile(fileparts(mfilename('fullpath')), '..');
if ~exist('init_platform', 'file'), run(fullfile(racine, 'startup_sim.m')); end
if ~exist('sl_bilan', 'file'), addpath(fullfile(racine, 'simulink')); end
end

% ----------------------------------------------------------------- orientation
function testRotationSansRoulis(tc)
% Roulis nul : même rotation qu'avant (Rz(lacet) Ry(-site)), donc mêmes bilans
for k = 1:20
    m = struct('yaw', 2 * pi * rand - pi, 'pitch', pi * rand - pi/2, 'roll', 0);
    Rz = [cos(m.yaw) -sin(m.yaw) 0; sin(m.yaw) cos(m.yaw) 0; 0 0 1];
    Ry = [cos(-m.pitch) 0 sin(-m.pitch); 0 1 0; -sin(-m.pitch) 0 cos(-m.pitch)];
    tc.verifyLessThan(norm(sl_rotation(m, 'front') - Rz * Ry), 1e-12);
    tc.verifyLessThan(norm(sl_rotation(m, 'dome') - Rz * Ry), 1e-12);
end
end

function testRoulisCamera(tc)
% Caméra 18° × 13° : à roulis 90°, le champ est en portrait (13° × 18°)
s = sensor_catalog().cam_rpi_gs16;
dir = @(az, el) [cosd(el) * cosd(az), cosd(el) * sind(az), sind(el)];
m = struct('yaw', 0, 'pitch', 0, 'roll', 0);
tc.verifyTrue(sl_dans_champ(s, sl_rotation(m, 'front'), dir(8.5, 0)));
tc.verifyFalse(sl_dans_champ(s, sl_rotation(m, 'front'), dir(0, 8.5)));
m.roll = pi/2;
tc.verifyFalse(sl_dans_champ(s, sl_rotation(m, 'front'), dir(8.5, 0)));
tc.verifyTrue(sl_dans_champ(s, sl_rotation(m, 'front'), dir(0, 8.5)));
% LiDAR 360° : le roulis autour de l'axe ne change rien
s = sensor_catalog().lidar_rs_airy;
m = struct('yaw', 0, 'pitch', deg2rad(-120), 'roll', 0);
W = randn(500, 3);
v0 = sl_dans_champ(s, sl_rotation(m, 'dome'), W);
m.roll = 1.1;
tc.verifyEqual(sl_dans_champ(s, sl_rotation(m, 'dome'), W), v0);
end

function testDescripteurEtDirections(tc)
% 7 colonnes [code x y z lacet site roulis] ; directions prédéfinies ; ancien format accepté
K = sl_catalogue();
code = find(strcmp(K.cles, 'cam_rpi_gs16'));
v = sl_capteur_bloc('cam_rpi_gs16', [0.6 0 0], 12, 3, 'Gauche', 30);
tc.verifyEqual(v, [code 0.6 0 0 90 0 30]);
v = sl_capteur_bloc('cam_rpi_gs16', [0.6 0 0], 12, 3, 'Réglage libre (curseurs ci-dessous)', 30);
tc.verifyEqual(v, [code 0.6 0 0 12 3 30]);
[p, l, s] = sl_montage_defaut('lidar_rs_airy');
v = sl_capteur_bloc('lidar_rs_airy', [9 9 9], 45, 45, 'Montage par défaut du catalogue');
tc.verifyEqual(v(2:7), [p l s 0]);
tc.verifyEqual(sl_capteur_bloc('cam_rpi_gs16', [0.6 0 0], 12, 3, false), [code 0.6 0 0 12 3 0]);
tc.verifyEqual(numel(sl_capteur_bloc('(aucun capteur)', [0 0 0], 0, 0)), 7);
for P = sl_directions()
    if strcmp(P.type, 'fixe')
        v = sl_capteur_bloc('radar_ars548', [0.5 0 0], 0, 0, P.libelle);
        tc.verifyEqual(v(5:6), [P.lacet P.site], P.libelle);
    end
end
% ancien plateau à 6 colonnes = nouveau à roulis nul
D6 = [code 0.6 0 0 8 -2; find(strcmp(K.cles, 'lidar_rs_airy')) 0 0 -0.3 0 -30];
A6 = sl_architecture(D6);
A7 = sl_architecture([D6 zeros(2, 1)]);
tc.verifyEqual(A6.mounts, A7.mounts);
tc.verifyEqual(sl_bilan(A6).portee, sl_bilan(A7).portee);
end

function testRappelsDuMasque(tc)
% Choisir une direction règle les curseurs ; toucher un curseur passe en réglage libre ;
% en montage par défaut, changer de modèle reprend le montage du nouveau capteur
mdl = 'banc_architectures';
load_system(mdl);
tc.addTeardown(@() close_system(mdl, 0));
b = [mdl '/Caméra 2'];
K = sl_catalogue();
set_param(b, 'modele', K.libelles{strcmp(K.cles, 'cam_zedx_4mm')});
tc.verifyEqual(get_param(b, 'direction'), 'Montage par défaut du catalogue');
[p, ~, s] = sl_montage_defaut('cam_zedx_4mm');
tc.verifyEqual(str2double(get_param(b, 'site_deg')), s);
tc.verifyEqual(str2double(get_param(b, 'pos_z')), p(3), 'AbsTol', 1e-9);
set_param(b, 'direction', 'Gauche');
tc.verifyEqual(get_param(b, 'lacet_deg'), '90');
tc.verifyEqual(get_param(b, 'site_deg'), '0');
set_param(b, 'site_deg', '-10');
tc.verifyEqual(get_param(b, 'direction'), 'Réglage libre (curseurs ci-dessous)');
set_param(b, 'roulis_deg', '90');
set_param(mdl, 'SimulationCommand', 'update');
D = sl_schema_champs('lire', mdl);
code = find(strcmp(K.cles, 'cam_zedx_4mm'));
tc.verifyEqual(D(D(:, 1) == code, 5:7), [90 -10 90]);
end

% ----------------------------------------------------------------- schéma et vol
function testSchemaDesChamps(tc)
K = sl_catalogue();
A = sl_architecture([sl_capteur_bloc('lidar_rs_airy', [0 0 0], 0, 0, true); ...
    sl_capteur_bloc('cam_rpi_gs16', [0.6 0 0], 0, 0, 'Avant'); ...
    sl_capteur_bloc('cam_zedx_4mm', [0.6 0 0], 0, 0, 'Arrière')]);
fig = sl_schema_champs(A, struct('visible', 'off'));
tc.addTeardown(@() close(fig));
tc.verifyGreaterThanOrEqual(numel(findall(fig, 'Type', 'axes')), 5);
t = findall(fig, 'Type', 'text');
s = get(t, 'String');
s = [s(cellfun(@ischar, s)); vertcat(s{cellfun(@iscell, s)})];
tc.verifyTrue(any(contains(s, 'lacet +180°')));        % caméra vers l'arrière dans la liste
% modèle : le banc a deux capteurs actifs par défaut (LiDAR 1 et Caméra 1)
[D, noms] = sl_schema_champs('lire', 'banc_architectures');
close_system('banc_architectures', 0);
tc.verifyEqual(sort(noms), {'Caméra 1', 'LiDAR 1'});
tc.verifyEqual(size(D, 2), 7);
tc.verifyTrue(all(ismember(D(:, 1), [find(strcmp(K.cles, 'lidar_rs_airy')), find(strcmp(K.cles, 'cam_rpi_gs16'))])));
end

function testVolAnime(tc)
% Deux images sans vidéo : la caméra télé voit la ligne électrique dès le départ (≈ 36 m),
% l'Airy pas encore (portée 30 m)
A = sl_architecture([sl_capteur_bloc('lidar_rs_airy', [0 0 0], 0, 0, true); ...
    sl_capteur_bloc('cam_rpi_gs16', [0 0 0], 0, 0, true)]);
R = sl_vol_anime(A, [1 NaN], struct('visible', 'off', 'video', false, 'temps_reel', false, ...
    'x_depart', -5, 'x_arrivee', -1, 'cadence', 4));
close all
tc.verifyEqual(R.images, 2);
tc.verifyTrue(isnan(R.premieres(1).d_cable));
tc.verifyGreaterThan(R.premieres(2).d_cable, 30);
tc.verifyLessThan(R.premieres(2).d_cable, 45);
tc.verifyEqual(R.premieres(2).t_cable, 0);
end

% ----------------------------------------------------------------- fusion et suivi
function testFusionSuiviBloc(tc)
% Bloc « Fusion et suivi » (17/12) : la chaîne complète tourne sur le plateau du modèle (signal
% des blocs capteurs) avec les algorithmes choisis ; sortie [id40, menaces, préavis, fausses alertes]
P = sl_directions(); libre = P(strcmp({P.type}, 'libre')).libelle;
[p, l, s] = sl_montage_defaut('lidar_rs_airy');
D = [sl_capteur_bloc('lidar_rs_airy', p, l, s, libre, 0); ...
     sl_capteur_bloc('cam_rpi_gs6', [0.5 0 0], 0, -10, libre, 0)];
obj = SL_FusionSuivi('Duree', 4, 'Figures', false, ...
    'Association', 'JPDA : association probabiliste conjointe (trackerJPDA)', ...
    'Filtre', 'IMM : vitesse constante / accélération / virage (initekfimm)');
tc.verifyWarning(@() step(obj, D), 'sl_fusion_suivi:classe');   % classe dans le pisteur : GNN seulement
y = step(obj, D);
tc.verifySize(y, [1 4]);
R = evalin('base', 'R_fusion');
tc.verifyEqual(R.cfg.assoc, 'jpda'); tc.verifyEqual(R.cfg.filter, 'imm');
tc.verifyEqual(R.TI.methode, 'a_posteriori');
tc.verifyEqual({R.S.arch.mounts.sensor}, {'lidar_rs_airy', 'cam_rpi_gs6'});
end

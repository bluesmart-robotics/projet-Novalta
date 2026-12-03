function construire_bibliotheque()
%CONSTRUIRE_BIBLIOTHEQUE  (Re)construit la bibliothèque Simulink « perception_charge_lib » et les
%   modèles exemples à partir du catalogue des capteurs (sensor_catalog).
%
%       >> startup_sim
%       >> construire_bibliotheque
%
%   À relancer après l'ajout ou la modification d'un capteur dans le catalogue : chaque capteur
%   du catalogue devient un bloc. Produit dans ce dossier :
%     perception_charge_lib.slx   la bibliothèque (aussi dans le Library Browser, « Perception
%                                 de la charge ») : blocs capteurs, Scène, Plateau capteurs,
%                                 Vue 3D, Bilan du plateau, Vitesse max sûre
%     exemple_*.slx               architectures prêtes à lancer (Airy seul, Airy + caméra télé,
%                                 Airy + MX frontal, R3 pour comparaison, V1, V3 et V4 avec les
%                                 caméras et télémètres réels)
%     banc_architectures.slx      10 emplacements déjà câblés (3 LiDAR, 2 radars, 2 caméras,
%                                 1 thermique, 1 événementielle, 1 télémètre) : on choisit le modèle
%                                 de chaque emplacement dans sa liste, ou « (aucun capteur) » pour le
%                                 vider, puis Run
%   Familles de blocs : LiDAR, radars, caméras (visible, stéréo, ToF), caméras thermiques,
%   caméras événementielles, télémètres laser ; un bloc « au choix » par famille.

ici = fileparts(mfilename('fullpath'));
clear sl_catalogue
K = sl_catalogue();
lib = 'perception_charge_lib';
exemples = definir_exemples();
for e = exemples, fermer(e.nom); end
fermer('banc_architectures');
fermer(lib);
supprimer(fullfile(ici, [lib '.slx']));

% ----- Bibliothèque ------------------------------------------------------------------
new_system(lib, 'Library');
set_param(lib, 'PostLoadFcn', rappel_chemins());
try
    set_param(lib, 'EnableLBRepository', 'on');
catch
end
note(lib, 'Perception de la charge : blocs capteurs du catalogue', [30 15], 18, true);
note(lib, ['Glisser des capteurs dans un modèle, les relier au Plateau capteurs, puis le Plateau ' ...
    'et la Scène aux analyses ; temps final 0, puis Run.'], [30 40], 12, false);
genres = {'lidar', 'radar', 'camera', 'thermique', 'evenementielle', 'telemetre'};
titres = {'LiDAR', 'Radars', 'Caméras (visible, stéréo, ToF)', 'Caméras thermiques', ...
    'Caméras événementielles', 'Télémètres laser'};
couleurs = {'lightBlue', 'orange', 'green', '[1.0,0.82,0.82]', '[0.86,0.82,1.0]', '[0.86,0.86,0.86]'};
y = 80;
note(lib, ['Blocs au choix : le modèle se change dans la liste du bloc (double-clic) ; ' ...
    '« (aucun capteur) » vide l''emplacement'], [30 y], 16, true);
y = y + 30;
defauts = {'lidar_rs_airy', 'radar_ars548', 'cam_rpi_gs16', 'cam_bosonp640_32', 'cam_evk4_hd', ...
    'telem_tf03_180'};
noms_choix = {'LiDAR au choix', 'Radar au choix', 'Caméra au choix', 'Thermique au choix', ...
    'Événementielle au choix', 'Télémètre au choix'};
for g = 1:numel(genres)
    x0 = 30 + (g - 1) * 215;
    bloc_capteur(lib, K, find(strcmp(K.cles, defauts{g})), [x0 y x0 + 180 y + 100], couleurs{g}, ...
        noms_choix{g});
end
y = y + 140;
for g = 1:numel(genres)
    idx = find(strcmp(K.genres, genres{g}));
    note(lib, titres{g}, [30 y], 16, true);
    y = y + 30;
    for i = 1:numel(idx)
        col = mod(i - 1, 5);
        lig = floor((i - 1) / 5);
        x0 = 30 + col * 215;
        y0 = y + lig * 125;
        bloc_capteur(lib, K, idx(i), [x0 y0 x0 + 180 y0 + 100], couleurs{g}, K.courts{idx(i)});
    end
    y = y + ceil(numel(idx) / 5) * 125 + 20;
end
xr = 1360;
note(lib, 'Plateau et scène', [xr 80], 16, true);
bloc_scene(lib, [xr 110 xr + 180 175]);
add_block('simulink/Math Operations/Matrix Concatenate', [lib '/Plateau capteurs'], ...
    'NumInputs', '3', 'ConcatenateDimension', '1', 'Position', [xr 210 xr + 60 330], ...
    'CopyFcn', 'set_param(gcbh, ''LinkStatus'', ''none'')');
note(lib, ['Plateau capteurs : empile les capteurs ; nombre d''entrées = nombre de capteurs ' ...
    '(double-clic).'], [xr + 75 250], 11, false);
note(lib, 'Analyses', [xr 360], 16, true);
bloc_analyse(lib, 'Vue 3D', 'SL_Vue3D', [xr 395 xr + 180 465]);
bloc_analyse(lib, 'Bilan du plateau', 'SL_Budget', [xr 500 xr + 180 560]);
bloc_analyse(lib, 'Vitesse max sûre', 'SL_VitesseMax', [xr 595 xr + 180 655]);
note(lib, 'Vue 3D : entrée 1 = plateau, entrée 2 = scène.', [xr 680], 11, false);
note(lib, 'Bilan : [kg, W, k€] ; Vitesse max : km/h (relier un bloc Display).', [xr 700], 11, false);
set_param(lib, 'Lock', 'on');
save_system(lib, fullfile(ici, [lib '.slx']));
fprintf('Bibliothèque enregistrée : %s (%d capteurs)\n', fullfile(ici, [lib '.slx']), numel(K.cles));

% ----- Modèles exemples ------------------------------------------------------------------
for e = exemples
    creer_exemple(e, lib, ici);
end
creer_banc(lib, ici);
close_system(lib, 0);
end

% =========================================================================================
function E = definir_exemples()
E = struct('nom', {}, 'titre', {}, 'capteurs', {});
E(end+1) = struct('nom', 'exemple_airy_seul', 'titre', 'Airy seul : dôme sous la charge', ...
    'capteurs', {{ {'lidar_rs_airy'} }});
E(end+1) = struct('nom', 'exemple_airy_camera_tele', 'titre', ...
    'Airy + caméra télé : dôme pour le proche, caméra pour voir loin devant (de jour)', ...
    'capteurs', {{ {'lidar_rs_airy'}, {'cam_tele', [0.6 0 0], 0, -5} }});
E(end+1) = struct('nom', 'exemple_airy_mx', 'titre', ...
    'Airy + LiDAR MX frontal : dôme pour le proche, LiDAR longue portée devant', ...
    'capteurs', {{ {'lidar_rs_airy'}, {'lidar_rs_mx', [0.6 0 0], 0, -5} }});
E(end+1) = struct('nom', 'exemple_R3', 'titre', ...
    'R3 (pour comparaison) : radar ARS 548 + 2 LiDAR EMX empilés à +6° / -6°', ...
    'capteurs', {{ {'lidar_rs_emx', [0.6 0 0.05], 0, 6}, {'lidar_rs_emx', [0.6 0 -0.15], 0, -6}, ...
    {'radar_ars548', [0.5 0 -0.3], 0, -5} }});
% architectures légères avec caméras et télémètres réels (docs\cameras_reelles.md)
E(end+1) = struct('nom', 'exemple_V1', 'titre', ...
    'V1 : Airy + caméra télé global shutter Raspberry Pi 16 mm (léger et bon marché)', ...
    'capteurs', {{ {'lidar_rs_airy'}, {'cam_rpi_gs16'} }});
E(end+1) = struct('nom', 'exemple_V3', 'titre', ...
    'V3 : Airy + stéréo longue base maison (2 caméras GS 16 mm, base 50 cm) : la distance au loin', ...
    'capteurs', {{ {'lidar_rs_airy'}, {'cam_stereo_gs16_b50'} }});
E(end+1) = struct('nom', 'exemple_V4', 'titre', ...
    'V4 : Airy + caméra télé GS 16 mm + télémètre TF03 dans l''axe', ...
    'capteurs', {{ {'lidar_rs_airy'}, {'cam_rpi_gs16'}, {'telem_tf03_180', [0.6 0 -0.05], 0, 0} }});
end

function creer_exemple(e, lib, ici)
K = sl_catalogue();
mdl = e.nom;
supprimer(fullfile(ici, [mdl '.slx']));
new_system(mdl);
set_param(mdl, 'StopTime', '0', 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '1', 'PostLoadFcn', rappel_chemins());
note(mdl, e.titre, [30 15], 16, true);
note(mdl, ['Double-clic sur un capteur : modèle, position, lacet, site. Pour ajouter un capteur : ' ...
    'le glisser depuis perception_charge_lib et augmenter les entrées du Plateau. Puis Run.'], ...
    [30 40], 11, false);
n = numel(e.capteurs);
noms = cell(1, n);
for i = 1:n
    c = e.capteurs{i};
    cle = c{1};
    k = find(strcmp(K.cles, cle));
    [pos, lacet, site] = sl_montage_defaut(cle);
    if numel(c) >= 2, pos = c{2}; end
    if numel(c) >= 3, lacet = c{3}; end
    if numel(c) >= 4, site = c{4}; end
    nom = K.courts{k};
    if any(strcmp(noms, nom)), nom = sprintf('%s %+g°', nom, site); end
    if any(strcmp(noms, nom)), nom = sprintf('%s (%d)', nom, i); end
    noms{i} = nom;
    y0 = 80 + (i - 1) * 115;
    b = [mdl '/' nom];
    add_block([lib '/' K.courts{k}], b, 'Position', [40 y0 220 y0 + 100]);
    if numel(c) >= 2
        set_param(b, 'montage_defaut', 'off', 'pos_plateau', mat2str(pos), 'lacet_deg', num2str(lacet), ...
            'site_deg', num2str(site));
    end
end
yb = 80 + n * 115;
add_block('simulink/Math Operations/Matrix Concatenate', [mdl '/Plateau capteurs'], ...
    'NumInputs', num2str(n), 'ConcatenateDimension', '1', ...
    'Position', [300 80 340 max(130, yb - 25)]);
for i = 1:n
    add_line(mdl, [noms{i} '/1'], sprintf('Plateau capteurs/%d', i), 'autorouting', 'smart');
end
add_block([lib '/Scène'], [mdl '/Scène'], 'Position', [40 yb 220 yb + 65]);
ya = 80;
add_block([lib '/Vue 3D'], [mdl '/Vue 3D'], 'Position', [440 ya 620 ya + 70]);
set_param([mdl '/Vue 3D'], 'NomFichier', mdl);
add_block([lib '/Bilan du plateau'], [mdl '/Bilan du plateau'], 'Position', [440 ya + 110 620 ya + 170]);
add_block([lib '/Vitesse max sûre'], [mdl '/Vitesse max sûre'], 'Position', [440 ya + 210 620 ya + 270]);
set_param([mdl '/Vitesse max sûre'], 'NomFichier', mdl);
add_block('simulink/Sinks/Display', [mdl '/Masse kg, puissance W, prix k€'], 'Position', [690 ya + 115 880 ya + 165]);
add_block('simulink/Sinks/Display', [mdl '/Vitesse max en km par h'], 'Position', [690 ya + 215 820 ya + 265]);
add_line(mdl, 'Plateau capteurs/1', 'Vue 3D/1', 'autorouting', 'smart');
add_line(mdl, 'Scène/1', 'Vue 3D/2', 'autorouting', 'smart');
add_line(mdl, 'Plateau capteurs/1', 'Bilan du plateau/1', 'autorouting', 'smart');
add_line(mdl, 'Plateau capteurs/1', 'Vitesse max sûre/1', 'autorouting', 'smart');
add_line(mdl, 'Bilan du plateau/1', 'Masse kg, puissance W, prix k€/1', 'autorouting', 'smart');
add_line(mdl, 'Vitesse max sûre/1', 'Vitesse max en km par h/1', 'autorouting', 'smart');
save_system(mdl, fullfile(ici, [mdl '.slx']));
close_system(mdl, 0);
fprintf('Modèle exemple enregistré : %s\n', fullfile(ici, [mdl '.slx']));
end

function bloc_capteur(lib, K, k, pos, couleur, nom)
C = sensor_catalog();
cle = K.cles{k};
b = [lib '/' nom];
add_block('simulink/Ports & Subsystems/Subsystem', b, 'Position', pos);
lignes = find_system(b, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
if ~isempty(lignes), delete_line(lignes); end
delete_block([b '/In1']);
set_param([b '/Out1'], 'Name', 'capteur', 'Position', [200 48 230 62]);
add_block('simulink/Sources/Constant', [b '/Descripteur'], 'Value', 'vec', 'SampleTime', '1', ...
    'VectorParams1D', 'off', 'Position', [40 40 140 70]);
add_line(b, 'Descripteur/1', 'capteur/1');
[pos0, lacet0, site0] = sl_montage_defaut(cle);
switch K.montages{k}
    case 'dome', invite = 'Site de l''axe (°) : dôme -30 = vers l''avant et le bas ; 360° : 90 = à plat ; frontal : visée';
    case '360',  invite = 'Site de l''axe (°) : 360° : 90 = à plat ; dôme -30 = vers l''avant et le bas ; frontal : visée';
    otherwise,   invite = 'Site de la visée (°) : + vers le haut (dôme : axe du dôme ; 360° : 90 = à plat)';
end
famille = K.libelles(strcmp(K.genres, K.genres{k}));
[~, ~, desc] = sl_capteur_bloc(cle, pos0, lacet0, site0, true);
m = Simulink.Mask.create(b);
m.Type = sprintf('Capteur : %s', C.(cle).label);
m.Description = [desc newline newline 'Changer de modèle : liste « Modèle » ; « (aucun capteur) » vide ' ...
    'l''emplacement. Montage par défaut coché : position, lacet et site du catalogue (rien à régler). ' ...
    'Décoché : repère du plateau (x avant, y à gauche, z en haut), lacet + vers la gauche.'];
m.addParameter('Type', 'popup', 'Name', 'modele', 'Prompt', 'Modèle', ...
    'TypeOptions', [{K.aucun}, famille], 'Value', K.libelles{k}, 'Evaluate', 'off');
m.addParameter('Type', 'checkbox', 'Name', 'montage_defaut', 'Prompt', ...
    'Montage par défaut du catalogue (ignore position, lacet et site)', 'Value', 'on');
m.addParameter('Type', 'edit', 'Name', 'pos_plateau', 'Prompt', 'Position sur le plateau [x y z] (m)', ...
    'Value', mat2str(pos0));
m.addParameter('Type', 'edit', 'Name', 'lacet_deg', 'Prompt', 'Lacet (°) : + vers la gauche', ...
    'Value', num2str(lacet0));
m.addParameter('Type', 'edit', 'Name', 'site_deg', 'Prompt', invite, 'Value', num2str(site0));
m.Initialization = '[vec, txt] = sl_capteur_bloc(modele, pos_plateau, lacet_deg, site_deg, montage_defaut);';
m.Display = 'disp(txt)';
set_param(b, 'BackgroundColor', couleur, 'MaskIconOpaque', 'on');
end

function creer_banc(lib, ici)
% Banc à emplacements : 3 LiDAR, 2 radars, 2 caméras, 1 thermique, 1 événementielle, 1 télémètre,
% déjà reliés au plateau et aux analyses
mdl = 'banc_architectures';
K = sl_catalogue();
supprimer(fullfile(ici, [mdl '.slx']));
new_system(mdl);
set_param(mdl, 'StopTime', '0', 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '1', 'PostLoadFcn', rappel_chemins());
note(mdl, 'Banc d''architectures : 10 emplacements déjà câblés', [30 15], 16, true);
note(mdl, ['Double-clic sur un emplacement : choisir le modèle dans la liste, ou « (aucun capteur) » ' ...
    'pour le vider. Deux capteurs identiques : décocher « montage par défaut » et régler leurs sites ' ...
    '(ex. +6 / -6). Puis Run.'], [30 40], 11, false);
% {bloc de la bibliothèque, nom, modèle (clé ou vide), pose {pos, lacet, site} ou {}}
slots = {
    'LiDAR au choix',  'LiDAR 1',  'lidar_rs_airy', {}
    'LiDAR au choix',  'LiDAR 2',  '',              {[0.6 0 0.05], 0, 6}
    'LiDAR au choix',  'LiDAR 3',  '',              {[0.6 0 -0.15], 0, -6}
    'Radar au choix',  'Radar 1',  '',              {}
    'Radar au choix',  'Radar 2',  '',              {}
    'Caméra au choix', 'Caméra 1', 'cam_rpi_gs16',  {}
    'Caméra au choix', 'Caméra 2', '',              {}
    'Thermique au choix',      'Thermique 1',      '', {}
    'Événementielle au choix', 'Événementielle 1', '', {}
    'Télémètre au choix',      'Télémètre 1',      '', {}
    };
n = size(slots, 1);
for i = 1:n
    y0 = 80 + (i - 1) * 120;
    b = [mdl '/' slots{i, 2}];
    add_block([lib '/' slots{i, 1}], b, 'Position', [40 y0 220 y0 + 100]);
    if isempty(slots{i, 3})
        set_param(b, 'modele', K.aucun);
    else
        set_param(b, 'modele', K.libelles{strcmp(K.cles, slots{i, 3})});
    end
    pose = slots{i, 4};
    if ~isempty(pose)
        set_param(b, 'montage_defaut', 'off', 'pos_plateau', mat2str(pose{1}), ...
            'lacet_deg', num2str(pose{2}), 'site_deg', num2str(pose{3}));
    end
end
yb = 80 + n * 120;
add_block('simulink/Math Operations/Matrix Concatenate', [mdl '/Plateau capteurs'], ...
    'NumInputs', num2str(n), 'ConcatenateDimension', '1', 'Position', [300 80 340 yb - 20]);
for i = 1:n
    add_line(mdl, [slots{i, 2} '/1'], sprintf('Plateau capteurs/%d', i), 'autorouting', 'smart');
end
add_block([lib '/Scène'], [mdl '/Scène'], 'Position', [40 yb 220 yb + 65]);
ya = 80;
add_block([lib '/Vue 3D'], [mdl '/Vue 3D'], 'Position', [440 ya 620 ya + 70]);
set_param([mdl '/Vue 3D'], 'NomFichier', mdl);
add_block([lib '/Bilan du plateau'], [mdl '/Bilan du plateau'], 'Position', [440 ya + 110 620 ya + 170]);
add_block([lib '/Vitesse max sûre'], [mdl '/Vitesse max sûre'], 'Position', [440 ya + 210 620 ya + 270]);
set_param([mdl '/Vitesse max sûre'], 'NomFichier', mdl);
add_block('simulink/Sinks/Display', [mdl '/Masse kg, puissance W, prix k€'], 'Position', [690 ya + 115 880 ya + 165]);
add_block('simulink/Sinks/Display', [mdl '/Vitesse max en km par h'], 'Position', [690 ya + 215 820 ya + 265]);
add_line(mdl, 'Plateau capteurs/1', 'Vue 3D/1', 'autorouting', 'smart');
add_line(mdl, 'Scène/1', 'Vue 3D/2', 'autorouting', 'smart');
add_line(mdl, 'Plateau capteurs/1', 'Bilan du plateau/1', 'autorouting', 'smart');
add_line(mdl, 'Plateau capteurs/1', 'Vitesse max sûre/1', 'autorouting', 'smart');
add_line(mdl, 'Bilan du plateau/1', 'Masse kg, puissance W, prix k€/1', 'autorouting', 'smart');
add_line(mdl, 'Vitesse max sûre/1', 'Vitesse max en km par h/1', 'autorouting', 'smart');
save_system(mdl, fullfile(ici, [mdl '.slx']));
close_system(mdl, 0);
fprintf('Banc enregistré : %s\n', fullfile(ici, [mdl '.slx']));
end

function bloc_scene(lib, pos)
S = sl_scenes();
b = [lib '/Scène'];
add_block('simulink/Ports & Subsystems/Subsystem', b, 'Position', pos);
lignes = find_system(b, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
if ~isempty(lignes), delete_line(lignes); end
delete_block([b '/In1']);
set_param([b '/Out1'], 'Name', 'scène', 'Position', [200 48 230 62]);
add_block('simulink/Sources/Constant', [b '/Scène choisie'], 'Value', 'vec_scene', 'SampleTime', '1', ...
    'VectorParams1D', 'off', 'Position', [40 40 140 70]);
add_line(b, 'Scène choisie/1', 'scène/1');
m = Simulink.Mask.create(b);
m.Type = 'Scène 3D';
m.Description = ['Scène de l''étude LiDAR (dossier lidar_study) dans laquelle le bloc Vue 3D ' ...
    'simule ce que voient les capteurs. Altitude NaN : celle prévue par la scène.'];
m.addParameter('Type', 'popup', 'Name', 'scene_choisie', 'Prompt', 'Scène', 'TypeOptions', {S.nom}, ...
    'Value', S(1).nom, 'Evaluate', 'off');
m.addParameter('Type', 'edit', 'Name', 'altitude_charge', 'Prompt', ...
    'Altitude de la charge (m) : NaN = valeur prévue par la scène', 'Value', 'NaN');
m.Initialization = '[vec_scene, txt] = sl_scene_bloc(scene_choisie, altitude_charge);';
m.Display = 'disp(txt)';
set_param(b, 'BackgroundColor', 'yellow', 'MaskIconOpaque', 'on');
end

function bloc_analyse(lib, nom, classe, pos)
b = [lib '/' nom];
add_block('simulink/User-Defined Functions/MATLAB System', b, 'Position', pos);
set_param(b, 'System', classe);
set_param(b, 'CopyFcn', 'set_param(gcbh, ''LinkStatus'', ''none'')', 'BackgroundColor', 'cyan');
end

function note(sys, texte, xy, taille, gras)
try
    a = Simulink.Annotation(sys, texte);
catch err
    warning('sl:note', 'Annotation non créée (%s) : %s', err.message, texte);
    return
end
try
    a.Position = [xy(1), xy(2), xy(1) + 900, xy(2) + taille + 8];
catch
    a.Position = xy;
end
a.FontSize = taille;
if gras, a.FontWeight = 'bold'; end
a.HorizontalAlignment = 'left';
end

function s = rappel_chemins()
s = sprintf(['try\n' ...
    '  d_sl = fileparts(get_param(bdroot, ''FileName''));\n' ...
    '  if exist(''sl_catalogue'', ''file'') ~= 2, addpath(d_sl); end\n' ...
    '  if exist(''sensor_catalog'', ''file'') ~= 2, run(fullfile(fileparts(d_sl), ''startup_sim.m'')); end\n' ...
    '  clear d_sl\n' ...
    'catch\n' ...
    'end']);
end

function fermer(nom)
if bdIsLoaded(nom), close_system(nom, 0); end
end

function supprimer(f)
if isfile(f), delete(f); end
end

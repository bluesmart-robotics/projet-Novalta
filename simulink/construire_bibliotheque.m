function construire_bibliotheque(seulement)
%CONSTRUIRE_BIBLIOTHEQUE  (Re)construit la bibliothèque Simulink « perception_charge_lib » et les
%   modèles exemples à partir du catalogue des capteurs (sensor_catalog).
%
%       >> startup_sim
%       >> construire_bibliotheque
%       >> construire_bibliotheque({'exemple_V8'})   ne (re)construit QUE ces modèles exemples, à
%                                                    partir de la bibliothèque existante (sans la
%                                                    réécrire : pas de modification du .slx partagé)
%
%   À relancer après l'ajout ou la modification d'un capteur dans le catalogue : chaque capteur
%   du catalogue devient un bloc. Produit dans ce dossier :
%     perception_charge_lib.slx   la bibliothèque (aussi dans le Library Browser, « Perception
%                                 de la charge ») : blocs capteurs, Scène, Plateau capteurs,
%                                 Schéma des champs, Vue 3D, Vol 3D animé, Bilan du plateau,
%                                 Vitesse max sûre
%     exemple_*.slx               architectures prêtes à lancer (Airy seul, Airy + caméra télé,
%                                 Airy + MX frontal, R3 pour comparaison, V1, V3 et V4 avec les
%                                 caméras et télémètres réels)
%     banc_architectures.slx      10 emplacements déjà câblés (3 LiDAR, 2 radars, 2 caméras,
%                                 1 thermique, 1 événementielle, 1 télémètre) : on choisit le modèle
%                                 de chaque emplacement dans sa liste, ou « (aucun capteur) » pour le
%                                 vider, puis Run
%   Bloc « Fusion et suivi » (SL_FusionSuivi, depuis le 17/12) : chaîne complète localisation +
%   fusion + suivi + identification + risque sur un scénario, algorithmes au choix dans le bloc ;
%   posé dans chaque modèle exemple et dans le banc (sous les autres analyses).
%   Familles de blocs : LiDAR, radars, caméras (visible, stéréo, ToF), caméras thermiques,
%   caméras événementielles, télémètres laser ; un bloc « au choix » par famille.
%   Chaque bloc capteur se règle par double-clic : modèle, direction (liste : avant, gauche, bas…
%   ou réglage libre), curseurs lacet / site / roulis, position x, y, z sur le plateau, et un
%   bouton qui ouvre le schéma des champs de vue (mis à jour à chaque réglage).

ici = fileparts(mfilename('fullpath'));
clear sl_catalogue
K = sl_catalogue();
lib = 'perception_charge_lib';
exemples = definir_exemples();
if nargin >= 1 && ~isempty(seulement)            % exemples seulement, bibliothèque inchangée
    exemples = exemples(ismember({exemples.nom}, cellstr(seulement)));
    if isempty(exemples), error('construire_bibliotheque:exemple', 'Exemple inconnu.'); end
    load_system(fullfile(ici, [lib '.slx']));
    for e = exemples, fermer(e.nom); creer_exemple(e, lib, ici); end
    close_system(lib, 0);
    return
end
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
    x0 = 30 + (g - 1) * 260;
    bloc_capteur(lib, K, find(strcmp(K.cles, defauts{g})), [x0 y x0 + 230 y + 100], couleurs{g}, ...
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
        x0 = 30 + col * 260;
        y0 = y + lig * 125;
        bloc_capteur(lib, K, idx(i), [x0 y0 x0 + 230 y0 + 100], couleurs{g}, K.courts{idx(i)});
    end
    y = y + ceil(numel(idx) / 5) * 125 + 20;
end
xr = 1600;
note(lib, 'Plateau et scène', [xr 80], 16, true);
bloc_scene(lib, [xr 110 xr + 180 175]);
add_block('simulink/Math Operations/Matrix Concatenate', [lib '/Plateau capteurs'], ...
    'NumInputs', '3', 'ConcatenateDimension', '1', 'Position', [xr 210 xr + 60 330], ...
    'CopyFcn', 'set_param(gcbh, ''LinkStatus'', ''none'')');
note(lib, ['Plateau capteurs : empile les capteurs ; nombre d''entrées = nombre de capteurs ' ...
    '(double-clic).'], [xr + 75 250], 11, false);
note(lib, 'Avant la simulation', [xr 360], 16, true);
bloc_schema(lib, [xr 395 xr + 180 455]);
note(lib, ['Schéma des champs : double-clic pour l''ouvrir ; il se met à jour quand on règle un ' ...
    'capteur et s''affiche au lancement.'], [xr 465], 11, false);
note(lib, 'Analyses', [xr 510], 16, true);
bloc_analyse(lib, 'Vue 3D', 'SL_Vue3D', [xr 545 xr + 180 615]);
bloc_analyse(lib, 'Vol 3D animé', 'SL_Vol3D', [xr 640 xr + 180 710]);
bloc_analyse(lib, 'Bilan du plateau', 'SL_Budget', [xr 735 xr + 180 795]);
bloc_analyse(lib, 'Vitesse max sûre', 'SL_VitesseMax', [xr 820 xr + 180 880]);
bloc_analyse(lib, 'Fusion et suivi', 'SL_FusionSuivi', [xr 905 xr + 180 975]);
note(lib, 'Vue 3D et Vol 3D animé : entrée 1 = plateau, entrée 2 = scène.', [xr 995], 11, false);
note(lib, 'Bilan : [kg, W, k€] ; Vitesse max : km/h (relier un bloc Display).', [xr 1015], 11, false);
note(lib, ['Fusion et suivi : algorithmes au choix (double-clic) ; sortie [identifiées à 40 m, ' ...
    'menaces, préavis min s, fausses alertes].'], [xr 1035], 11, false);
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
E(end+1) = struct('nom', 'exemple_V8', 'titre', ...
    'V8 (base 16/12) : Airy + 3 caméras GS 6 mm (0°, +45°, -45°) ; bloc Fusion et suivi sur le scénario unique', ...
    'capteurs', {{ {'lidar_rs_airy'}, {'cam_rpi_gs6', [0.5 0 0], 0, -10}, ...
    {'cam_rpi_gs6', [0.354 0.354 0], 45, -10}, {'cam_rpi_gs6', [0.354 -0.354 0], -45, -10} }});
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
note(mdl, ['Double-clic sur un capteur : modèle, direction, curseurs lacet / site / roulis, position. ' ...
    'Double-clic sur « Schéma des champs » : schéma des angles de vue, mis à jour à chaque réglage. ' ...
    'Pour ajouter un capteur : le glisser depuis perception_charge_lib et augmenter les entrées du ' ...
    'Plateau. Puis Run.'], [30 40], 11, false);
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
    add_block([lib '/' K.courts{k}], b, 'Position', [40 y0 270 y0 + 100]);
    if numel(c) >= 2
        regler_pose(b, pos, lacet, site);
    end
end
yb = 80 + n * 115;
add_block('simulink/Math Operations/Matrix Concatenate', [mdl '/Plateau capteurs'], ...
    'NumInputs', num2str(n), 'ConcatenateDimension', '1', ...
    'Position', [340 80 380 max(130, yb - 25)]);
for i = 1:n
    add_line(mdl, [noms{i} '/1'], sprintf('Plateau capteurs/%d', i), 'autorouting', 'smart');
end
add_block([lib '/Scène'], [mdl '/Scène'], 'Position', [40 yb 220 yb + 65]);
add_block([lib '/Schéma des champs'], [mdl '/Schéma des champs'], 'Position', [40 yb + 90 220 yb + 150]);
analyses(mdl, lib, mdl, 480);
save_system(mdl, fullfile(ici, [mdl '.slx']));
close_system(mdl, 0);
fprintf('Modèle exemple enregistré : %s\n', fullfile(ici, [mdl '.slx']));
end

function analyses(mdl, lib, nom_fichiers, xa)
% Blocs d'analyse câblés au plateau et à la scène : Vue 3D, Vol 3D animé, Bilan, Vitesse max
ya = 80;
add_block([lib '/Vue 3D'], [mdl '/Vue 3D'], 'Position', [xa ya xa + 180 ya + 70]);
set_param([mdl '/Vue 3D'], 'NomFichier', nom_fichiers);
add_block([lib '/Vol 3D animé'], [mdl '/Vol 3D animé'], 'Position', [xa ya + 100 xa + 180 ya + 170]);
set_param([mdl '/Vol 3D animé'], 'NomFichier', nom_fichiers);
add_block([lib '/Bilan du plateau'], [mdl '/Bilan du plateau'], 'Position', [xa ya + 210 xa + 180 ya + 270]);
add_block([lib '/Vitesse max sûre'], [mdl '/Vitesse max sûre'], 'Position', [xa ya + 310 xa + 180 ya + 370]);
set_param([mdl '/Vitesse max sûre'], 'NomFichier', nom_fichiers);
add_block('simulink/Sinks/Display', [mdl '/Masse kg, puissance W, prix k€'], ...
    'Position', [xa + 250 ya + 215 xa + 440 ya + 265]);
add_block('simulink/Sinks/Display', [mdl '/Vitesse max en km par h'], ...
    'Position', [xa + 250 ya + 315 xa + 380 ya + 365]);
add_line(mdl, 'Plateau capteurs/1', 'Vue 3D/1', 'autorouting', 'smart');
add_line(mdl, 'Scène/1', 'Vue 3D/2', 'autorouting', 'smart');
add_line(mdl, 'Plateau capteurs/1', 'Vol 3D animé/1', 'autorouting', 'smart');
add_line(mdl, 'Scène/1', 'Vol 3D animé/2', 'autorouting', 'smart');
add_line(mdl, 'Plateau capteurs/1', 'Bilan du plateau/1', 'autorouting', 'smart');
add_line(mdl, 'Plateau capteurs/1', 'Vitesse max sûre/1', 'autorouting', 'smart');
add_line(mdl, 'Bilan du plateau/1', 'Masse kg, puissance W, prix k€/1', 'autorouting', 'smart');
add_line(mdl, 'Vitesse max sûre/1', 'Vitesse max en km par h/1', 'autorouting', 'smart');
% Fusion et suivi : bloc MATLAB System posé directement (pas de lien vers la bibliothèque), pour
% que les modèles exemples fonctionnent même avec une bibliothèque d'avant le 17/12
b = [mdl '/Fusion et suivi'];
add_block('simulink/User-Defined Functions/MATLAB System', b, 'Position', [xa ya + 410 xa + 180 ya + 480]);
set_param(b, 'System', 'SL_FusionSuivi', 'BackgroundColor', 'cyan');
set_param(b, 'NomFichier', nom_fichiers);
add_block('simulink/Sinks/Display', [mdl '/Identifiées 40 m, menaces, préavis s, fausses alertes'], ...
    'Position', [xa + 250 ya + 415 xa + 470 ya + 475]);
add_line(mdl, 'Plateau capteurs/1', 'Fusion et suivi/1', 'autorouting', 'smart');
add_line(mdl, 'Fusion et suivi/1', 'Identifiées 40 m, menaces, préavis s, fausses alertes/1', 'autorouting', 'smart');
end

function regler_pose(b, pos, lacet, site)
% Pose imposée : réglage libre, position et angles donnés
P = sl_directions();
set_param(b, 'direction', P(strcmp({P.type}, 'libre')).libelle, 'pos_x', num(pos(1)), ...
    'pos_y', num(pos(2)), 'pos_z', num(pos(3)), 'lacet_deg', num(lacet), 'site_deg', num(site), ...
    'roulis_deg', '0');
end

function t = num(x)
t = sprintf('%g', round(x * 1000) / 1000);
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
    case 'dome', invite = 'Site de l''axe du dôme (°) : -30 = vers l''avant et le bas, -90 = vers le bas';
    case '360',  invite = 'Site de l''axe de rotation (°) : 90 = monté à plat';
    otherwise,   invite = 'Site de la visée (°) : + vers le haut, - vers le bas';
end
famille = K.libelles(strcmp(K.genres, K.genres{k}));
P = sl_directions();
[~, ~, desc] = sl_capteur_bloc(cle, pos0, lacet0, site0, true);
m = Simulink.Mask.create(b);
m.Type = sprintf('Capteur : %s', C.(cle).label);
m.Description = [desc newline newline 'Modèle : liste ; « (aucun capteur) » vide l''emplacement. ' ...
    'Direction : choisir dans la liste (montage par défaut du catalogue, avant, gauche, bas…) règle ' ...
    'les curseurs ; toucher un curseur passe sur « Réglage libre ». Axe principal : visée d''un ' ...
    'capteur frontal, axe du dôme (Airy, Bpearl), axe de rotation d''un LiDAR 360°. Repère du ' ...
    'plateau : x avant, y à gauche, z en haut ; lacet + vers la gauche, site + vers le haut, ' ...
    'roulis autour de l''axe principal. Le bouton ouvre le schéma des champs de vue du modèle.'];
rappel = @(a) sprintf('sl_capteur_rappel(''%s'', gcb);', a);
m.addDialogControl('Type', 'group', 'Name', 'grp_capteur', 'Prompt', 'Capteur');
m.addParameter('Type', 'popup', 'Name', 'modele', 'Prompt', 'Modèle', 'TypeOptions', [{K.aucun}, famille], ...
    'Value', K.libelles{k}, 'Evaluate', 'off', 'Container', 'grp_capteur', 'Callback', rappel('modele'));
m.addDialogControl('Type', 'group', 'Name', 'grp_orient', 'Prompt', ...
    'Orientation de l''axe principal (visée ; dôme : axe du dôme ; LiDAR 360° : axe de rotation)');
m.addParameter('Type', 'popup', 'Name', 'direction', 'Prompt', 'Direction', 'TypeOptions', {P.libelle}, ...
    'Value', P(1).libelle, 'Evaluate', 'off', 'Container', 'grp_orient', 'Callback', rappel('direction'));
m.addParameter('Type', 'slider', 'Name', 'lacet_deg', 'Prompt', 'Lacet (°) : + vers la gauche, - vers la droite', ...
    'Value', num(lacet0), 'Range', [-180 180], 'Container', 'grp_orient', 'Callback', rappel('valeur'));
m.addParameter('Type', 'slider', 'Name', 'site_deg', 'Prompt', invite, 'Value', num(site0), ...
    'Range', [-90 90], 'Container', 'grp_orient', 'Callback', rappel('valeur'));
m.addParameter('Type', 'slider', 'Name', 'roulis_deg', 'Prompt', ...
    'Roulis autour de l''axe (°) : 90 = caméra en portrait ; sans effet pour un champ de 360°', ...
    'Value', '0', 'Range', [-180 180], 'Container', 'grp_orient', 'Callback', rappel('valeur'));
m.addDialogControl('Type', 'group', 'Name', 'grp_pos', 'Prompt', ...
    'Position sur le plateau (m) : x vers l''avant, y vers la gauche, z vers le haut');
noms_pos = {'pos_x', 'pos_y', 'pos_z'};
invites_pos = {'x (m)', 'y (m)', 'z (m)'};
for i = 1:3
    p = m.addParameter('Type', 'edit', 'Name', noms_pos{i}, 'Prompt', invites_pos{i}, ...
        'Value', num(pos0(i)), 'Container', 'grp_pos', 'Callback', rappel('valeur'));
    try   % x, y et z sur la même ligne
        p.DialogControl.PromptLocation = 'left';
        if i > 1, p.DialogControl.Row = 'current'; end
    catch
    end
end
m.addDialogControl('Type', 'pushbutton', 'Name', 'btn_schema', 'Prompt', ...
    'Voir le schéma des champs de vue du modèle', 'Callback', 'sl_schema_champs(bdroot(gcb));');
m.Initialization = ['[vec, txt, desc_, ico] = sl_capteur_bloc(modele, [pos_x pos_y pos_z], ' ...
    'lacet_deg, site_deg, direction, roulis_deg);' newline 'sl_schema_champs(''signal'', gcb);'];
m.Display = sprintf(['text(0.03, 0.5, txt, ''horizontalAlignment'', ''left'', ''verticalAlignment'', ''middle'');\n' ...
    'patch(ico.x, ico.y, [0.50 0.50 0.50]);\n' ...
    'plot(ico.cx, ico.cy);\n' ...
    'text(ico.nx, ico.ny, ico.note, ''horizontalAlignment'', ''center'');']);
set_param(b, 'BackgroundColor', couleur, 'MaskIconOpaque', 'on', 'MaskIconUnits', 'normalized');
end

function bloc_schema(lib, pos)
% Bloc sans entrée : double-clic = schéma des champs de vue des capteurs du modèle ; aussi au
% lancement de la simulation (PNG enregistré)
b = [lib '/Schéma des champs'];
add_block('simulink/Ports & Subsystems/Subsystem', b, 'Position', pos);
lignes = find_system(b, 'FindAll', 'on', 'SearchDepth', 1, 'Type', 'line');
if ~isempty(lignes), delete_line(lignes); end
delete_block([b '/In1']);
delete_block([b '/Out1']);
m = Simulink.Mask.create(b);
m.Type = 'Schéma des champs de vue';
m.Description = ['Schéma des angles de vue de tous les capteurs actifs du modèle : vue de dessus, ' ...
    'vue de côté, carte de toutes les directions (angles morts, enveloppe à 30 m et 100 m), ' ...
    'montage sur le plateau, liste des réglages. Double-clic pour l''ouvrir sans lancer la ' ...
    'simulation ; il se met à jour tout seul quand on règle un capteur, et s''affiche (PNG ' ...
    'enregistré dans simulink\figures) au lancement de la simulation.'];
m.Display = sprintf('disp(sprintf(''Schéma des champs\\ndouble-clic : ouvrir\\n(et au lancement)''))');
set_param(b, 'OpenFcn', 'sl_schema_champs(bdroot(gcb));', ...
    'StartFcn', 'sl_schema_champs(bdroot(gcb), struct(''enregistrer'', true));', ...
    'BackgroundColor', '[0.80,0.92,1.0]', 'MaskIconOpaque', 'on');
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
note(mdl, ['Double-clic sur un emplacement : choisir le modèle dans la liste (ou « (aucun capteur) » ' ...
    'pour le vider), puis sa direction et ses curseurs lacet / site / roulis. Double-clic sur ' ...
    '« Schéma des champs » pour voir les angles de vue avant de lancer ; il suit les réglages. ' ...
    'Puis Run.'], [30 40], 11, false);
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
    add_block([lib '/' slots{i, 1}], b, 'Position', [40 y0 270 y0 + 100]);
    if isempty(slots{i, 3})
        set_param(b, 'modele', K.aucun);
    else
        set_param(b, 'modele', K.libelles{strcmp(K.cles, slots{i, 3})});
    end
    pose = slots{i, 4};
    if ~isempty(pose)
        regler_pose(b, pose{1}, pose{2}, pose{3});
    end
end
yb = 80 + n * 120;
add_block('simulink/Math Operations/Matrix Concatenate', [mdl '/Plateau capteurs'], ...
    'NumInputs', num2str(n), 'ConcatenateDimension', '1', 'Position', [340 80 380 yb - 20]);
for i = 1:n
    add_line(mdl, [slots{i, 2} '/1'], sprintf('Plateau capteurs/%d', i), 'autorouting', 'smart');
end
add_block([lib '/Scène'], [mdl '/Scène'], 'Position', [40 yb 220 yb + 65]);
add_block([lib '/Schéma des champs'], [mdl '/Schéma des champs'], 'Position', [40 yb + 90 220 yb + 150]);
analyses(mdl, lib, mdl, 480);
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

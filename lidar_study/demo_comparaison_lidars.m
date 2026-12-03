%% DEMO_COMPARAISON_LIDARS
% Compare les LiDAR du tableau sur une même scène (MATLAB pur, sans toolbox) :
% sol plat, un piéton proche, un piéton dans l'axe, une voiture sur la voie de droite.
% Mêmes cibles que la feuille « Paramètres » du classeur, mais ici l'occultation,
% le FOV réel et la hauteur de montage sont pris en compte.
%
% Pré-requis : specs_capteurs_lidar_camera.xlsx dans le dossier parent.

lidars = charger_capteurs();

% --- Scène (modifiable) ---------------------------------------------------
D_proche  = 15;   D_pieton = 50;   D_voiture = 100;   % m
pieton  = [0.3 0.5 1.7];      % profondeur, largeur, hauteur (m)
voiture = [4.5 1.8 1.5];
scene.sol = 0;
scene.boites = [ ...
    D_proche,  D_proche  + pieton(1),   2.0 - pieton(2)/2,   2.0 + pieton(2)/2,  0, pieton(3);   % piéton proche, 2 m à gauche
    D_pieton,  D_pieton  + pieton(1),      -pieton(2)/2,         pieton(2)/2,    0, pieton(3);   % piéton dans l'axe
    D_voiture, D_voiture + voiture(1), -3.5 - voiture(2)/2, -3.5 + voiture(2)/2, 0, voiture(3)]; % voiture, voie de droite
noms_cibles = {'Piéton proche', 'Piéton', 'Voiture'};
hauteur_montage = 1.5;   % m
portee   = '10pct';      % 'max' ou '10pct' (cibles sombres, plus réaliste)
afficher = true;

% --- Simulation -----------------------------------------------------------
n = numel(lidars);
impacts = zeros(n, size(scene.boites, 1));
nTotal  = zeros(n, 1);
nuages  = cell(n, 1);
for k = 1:n
    L = lidars(k);
    pose.position = [0 0 hauteur_montage];
    if L.sim.ElevationLimits(1) >= 0
        pose.orientation = [180 0 0];   % capteur hémisphérique (0…90°) monté tête en bas
    else
        pose.orientation = [0 0 0];
    end
    [pts, info] = simuler_lidar(L, pose, scene, 'Portee', portee);
    for b = 1:size(scene.boites, 1)
        impacts(k, b) = nnz(info.objet == b);
    end
    nTotal(k) = info.nPoints;
    nuages{k} = reshape(pts, [], 3);
end

resultats = table(string({lidars.Modele}).', nTotal, impacts(:, 1), impacts(:, 2), impacts(:, 3), ...
    'VariableNames', {'Modele', 'Points_trame', 'Pieton_proche', 'Pieton', 'Voiture'});
disp(resultats)

% --- Figures --------------------------------------------------------------
if afficher
    figure('Name', 'Retours sur cibles');
    c = categorical(resultats.Modele, resultats.Modele);
    bar(c, [resultats.Pieton_proche resultats.Pieton resultats.Voiture]);
    set(gca, 'YScale', 'log');
    ylabel('Points par trame (échelle log)');
    legend(noms_cibles, 'Location', 'northwest');
    title(sprintf('Retours sur cibles – portée « %s », montage à %.1f m', portee, hauteur_montage));
    grid on

    choix = {'RS_M1P', 'RS_EM4', 'RS_FAIRY96', 'RS_E1R'};
    figure('Name', 'Nuages simulés');
    for i = 1:numel(choix)
        k = find(strcmp({lidars.id}, choix{i}), 1);
        if isempty(k), continue; end
        P = nuages{k};
        P = P(all(isfinite(P), 2), :);
        if size(P, 1) > 2e5
            P = P(randperm(size(P, 1), 2e5), :);
        end
        subplot(2, 2, i);
        scatter3(P(:, 1), P(:, 2), P(:, 3), 1, P(:, 3), 'filled');
        axis equal; grid on; view(-70, 15);
        xlim([0 110]); zlim([-0.5 3]);
        title(lidars(k).Modele); xlabel('x [m]'); ylabel('y [m]'); zlabel('z [m]');
    end
end

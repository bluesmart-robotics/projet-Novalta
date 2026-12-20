function R = sensor_catalog_camera_kits()
%SENSOR_CATALOG_CAMERA_KITS  Caméras des kits multi-caméras synchronisés (ajoutées à sensor_catalog).
%
%   R = sensor_catalog_camera_kits()   -> R.cam_ard_ov9782_28 / _5mm / _6mm
%   Fichier écrit à la main (pas généré) : ces caméras ne sont pas encore dans le classeur
%   docs\specs_capteurs_lidar_camera.xlsx (à y reporter après accord, fichier binaire partagé).
%
%   Kit Arducam B0331 « 1MP*4 Quadrascopic » : 4 caméras couleur global shutter OV9782
%   (1280 x 800, pixel 3 µm, capteur 1/4") + carte Camarray qui assemble les 4 images,
%   synchronisées, en une seule sortie MIPI CSI-2 2 voies (Raspberry Pi 5 / Jetson).
%   Débit annoncé : 5120 x 800 à 35 img/s (RAW10), soit chaque caméra en pleine résolution.
%   Objectif d'origine M12 2,8 mm (HFOV 75°) ; objectifs 5 mm et 6 mm = M12 du commerce (hyp.).
%   Sources : arducam.com (fiche B0331, docs « Multi-Camera CamArray »), docs\kit_arducam.md.
%
%   Valeurs hyp. : masse par caméra = 0,3 kg (kit expédié) / 4 ~ 0,06 kg avec la part de la
%   carte Camarray ; puissance 0,7 W par caméra (carte comprise) ; prix ~300 $ le kit (prix
%   constaté du kit monochrome B0267 équivalent, RobotShop, 12/2026) / 4 ; objectif M12 ~15 €.
%   Détection, bruit, latence : mêmes hypothèses que la RPi GS (sensor_catalog_camera).
%   Portée par classe et IFOV : camera_catalog_entry (pixels sur cible).
EUR_USD = 1.08;
% Paramètres du modèle : recopie de la feuille « Paramètres » (sensor_catalog_camera, 03/12)
P = struct('W_traitement', 1920, 'Sigma_px', 0.5, 'Sigma_disparite', 0.4, 'Ecart_prof', 0.1, ...
    'K_event', 1, 'Vang_min_event', 0.5, ...
    'S', [0.5 0.6 0.022 0.5 0.4 1.5], 'N', [12 11 1 12 18 22], ...
    'Kth', [2 1.5 1.5 2.3 3 2.4], 'Rho', [0.3 0.3 0.1 0.2 0.3 0.4]);
R = struct();
L = 3.84; H = 2.40;                      % capteur actif 1280 x 800 x 3 µm [mm]
obj = {'28',  2.8, 'objectif d''origine M12 2,8 mm', 0;
       '5mm', 5.0, 'objectif M12 5 mm (hyp.)', 15;
       '6mm', 6.0, 'objectif M12 6 mm (hyp.)', 15};
for k = 1:size(obj, 1)
    f = obj{k, 2};
    hfov = 2*atand(L/2/f); vfov = 2*atand(H/2/f);
    if k == 1, hfov = 75; vfov = 46.8; end          % valeurs publiées (fiche B0331)
    e = struct('id', ['ARD_OV9782_' upper(obj{k, 1})], ...
        'label', sprintf('Caméra kit Arducam OV9782 + %s', obj{k, 3}), ...
        'ref', sprintf('Arducam B0331 (OV9782 global shutter couleur) + %s', obj{k, 3}), ...
        'src', 'arducam.com, fiche B0331 et docs Multi-Camera CamArray ; objectif : hyp.', 'kind', 'mono', ...
        'type_txt', 'RGB mono, global shutter, kit 4 caméras synchronisées (1 sortie MIPI)', ...
        'rate', 30, 'w_utile', 1280, 'fov_h_deg', hfov, 'fov_v_deg', vfov, ...
        'sigma_r_m', 0, 'sigma_r_rel', 0.15, 'baseline', NaN, 'sigma_disp', NaN, ...
        'range_ref', NaN, 'rho_ref', NaN, 'beam_div_deg', NaN, 'prof_max', NaN, ...
        'latency', 0.06, 'pd_near', 0.95, 'far_rate', 0.3, 'smoke', 0.15, 'night', 0.2, ...
        'mass', 0.06, 'power', 0.7, 'price_eur', 300/4/EUR_USD + obj{k, 4}, ...
        'price_type', 'hyp. : kit ~300 $ / 4 + objectif');
    R.(['cam_ard_ov9782_' obj{k, 1}]) = camera_catalog_entry(e, P);
end
end

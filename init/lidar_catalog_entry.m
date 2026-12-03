function e = lidar_catalog_entry(e)
%LIDAR_CATALOG_ENTRY  Complète une entrée LiDAR « brute » du tableau (sensor_catalog_lidar_rs)
%   avec les champs attendus par le simulateur (sensor_catalog, sensor_budget, modèles).
%
%   e = lidar_catalog_entry(e)
%   Entrée (valeurs du classeur docs\specs_capteurs_lidar_camera.xlsx, en degrés et mètres) :
%     label, ref, rate, range_max, range10, range_min, sigma_range, az_lim_deg, el_lim_deg,
%     res_az_deg, res_el_deg, n_lines, points_per_s, mass [kg], power [W], price_eur [€ HT],
%     mount ('front' | '360' | 'dome')
%   Sortie : + kind, model, fov_h, fov_v, az_lim, el_lim, res_az, res_el [rad], range (portée
%   par classe), sigma_r, sigma_ang, sigma_vr, pd_near, far_rate, latency, smoke, night,
%   measures_range, rho, beam_div, min_pts, max_rays_obj, mount_pitch, mount_r
%
%   HYPOTHÈSES (à ajuster ici, valables pour tous les LiDAR du tableau) :
RHO = [0.30 0.30 0.10 0.20 0.30 0.40];  % réflectivité à 905/940 nm par classe : arbre, pylône/mât,
                                         % conducteur (alu oxydé), drone, oiseau, véhicule (hyp.)
BEAM_DIV = 0;        % divergence du faisceau [rad] (non publiée) : 0 = rayons idéaux, comme
                     % l'étude 3D (lidar_study) ; 1e-3 = 1 mrad pour un test de sensibilité
MIN_PTS = 2;         % impacts nécessaires dans une trame pour déclarer l'objet détecté (hyp.)
MAX_RAYS_OBJ = 1000; % rayons tirés au plus par objet épais et par trame (au-delà : 1 sur k)
PITCH = struct('front', deg2rad(-5), 'r360', 0, 'dome', deg2rad(-120));
% front : axe de visée 5° sous l'horizon (comme le radar de C) ; 360 : à plat sous le plateau ;
% dome (Bpearl, Airy, site 0..90° autour de z capteur) : dôme vers l'avant, 30° sous l'horizon

e.kind = 'lidar';
e.model = 'sensor_model_lidar_raycast';
e.az_lim = deg2rad(e.az_lim_deg(:).');
e.el_lim = deg2rad(e.el_lim_deg(:).');
e.fov_h = diff(e.az_lim); e.fov_v = diff(e.el_lim);
e.res_az = deg2rad(e.res_az_deg);
e.res_el = deg2rad(e.res_el_deg);
if ~isfinite(e.res_el), e.res_el = e.fov_v/max(e.n_lines - 1, 1); end
if ~isfinite(e.range10), e.range10 = e.range_max; end
if ~isfinite(e.range_min), e.range_min = 0.5; end
if ~isfinite(e.sigma_range), e.sigma_range = 0.05; end
e.rho = RHO;
e.range = min(e.range_max, e.range10*sqrt(RHO/0.1));   % portée par classe (sensor_budget)
e.sigma_r = [e.sigma_range 0 0];
e.sigma_ang = [e.res_az e.res_el]/sqrt(12);            % position du faisceau dans sa maille
e.sigma_vr = NaN;
e.pd_near = 0.99; e.far_rate = 0.2; e.latency = 0.05;
e.smoke = 0.3; e.night = 1.0; e.measures_range = 1;
e.beam_div = BEAM_DIV; e.min_pts = MIN_PTS; e.max_rays_obj = MAX_RAYS_OBJ;
switch e.mount
    case 'front', e.mount_pitch = PITCH.front; e.mount_r = [0.6; 0; -0.1];
    case '360',   e.mount_pitch = PITCH.r360;  e.mount_r = [0; 0; -0.5];
    case 'dome',  e.mount_pitch = PITCH.dome;  e.mount_r = [0.6; 0; -0.2];
    otherwise, error('lidar_catalog_entry:mount', 'Montage inconnu : %s', e.mount);
end
end

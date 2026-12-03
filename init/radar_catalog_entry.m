function e = radar_catalog_entry(e)
%RADAR_CATALOG_ENTRY  Complète une entrée radar « brute » du tableau (sensor_catalog_radar)
%   avec les champs attendus par le simulateur (sensor_catalog, sensor_budget, modèles).
%
%   e = radar_catalog_entry(e)
%   Entrée (valeurs du classeur docs\specs_capteurs_lidar_camera.xlsx, feuille « Radar »,
%   colonnes « Simulation MATLAB », en degrés, mètres, kg, W) :
%     label, ref, src, rate, range_ref (portée publiée), ser_ref (SER de la cible de cette
%     portée [m^2]), fov_h_deg, fov_v_deg, sigma_r, sigma_az_deg, sigma_el_deg, sigma_vr,
%     latency, pd_near, far_rate, mass [kg], power [W], price_eur [€ HT], price_type,
%     ser_classes (facultatif : SER par classe [m^2], feuille « Paramètres »)
%   Sortie : + kind, fov_h, fov_v [rad], range (portée par classe), sigma_ang [rad], smoke,
%   night, measures_range, mount_pitch, mount_r. Modèle de détection : sensor_model_objet
%   (pas de champ model : modèle par défaut, au niveau objet).
%
%   PORTÉE PAR CLASSE : une fiche donne une portée pour UNE cible (une voiture le plus souvent).
%   L'équation radar (bruit thermique, même probabilité de détection) donne les autres :
%       R = range_ref x (SER_classe / ser_ref)^(1/4)
%   HYPOTHÈSES (à ajuster ici ou dans la feuille « Paramètres », valables pour tous les radars) :
SER = [4 4 0.1 0.5 0.03 10];   % SER [m^2] par classe : arbre/terrain, pylône/mât, conducteur,
                                % drone (taille Matrice 600), oiseau (goéland), véhicule ; calée pour
                                % que radar_77g (générique) retrouve 200/200/80/120/60/250 m (hyp.)
SMOKE = 0.95;                   % facteur de portée dans la fumée dense (ondes millimétriques)
PITCH = deg2rad(-5);            % montage par défaut : vers l'avant, 5° sous l'horizon (comme C)

if isfield(e, 'ser_classes') && numel(e.ser_classes) == numel(SER) && all(isfinite(e.ser_classes))
    SER = e.ser_classes(:).';
end
e.kind = 'radar';
e.fov_h = deg2rad(e.fov_h_deg); e.fov_v = deg2rad(e.fov_v_deg);
e.range = round(e.range_ref*(SER/e.ser_ref).^(1/4));
e.sigma_r = [e.sigma_r 0 0];
e.sigma_ang = deg2rad([e.sigma_az_deg e.sigma_el_deg]);
e.smoke = SMOKE; e.night = 1.0; e.measures_range = 1;
e.mount_pitch = PITCH; e.mount_r = [0.6; 0; -0.1];
end

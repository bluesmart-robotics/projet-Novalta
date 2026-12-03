function e = camera_catalog_entry(e, P)
%CAMERA_CATALOG_ENTRY  Complète une entrée « brute » de la feuille « Caméras » (sensor_catalog_camera)
%   avec les champs attendus par le simulateur (sensor_catalog, sensor_budget, modèles, Simulink).
%
%   e = camera_catalog_entry(e, P)
%   e : valeurs du classeur docs\specs_capteurs_lidar_camera.xlsx (feuille « Caméras », colonnes
%       « Simulation MATLAB », en degrés, mètres, kg, W) : id, label, ref, src, kind, type_txt, rate,
%       w_utile, fov_h_deg, fov_v_deg, sigma_r_m, sigma_r_rel, baseline, sigma_disp, range_ref,
%       rho_ref, beam_div_deg, prof_max, latency, pd_near, far_rate, smoke, night, mass [kg],
%       power [W], price_eur [€ HT], price_type
%   P : paramètres du modèle (feuille « Paramètres », recopiés dans sensor_catalog_camera) :
%       W_traitement, Sigma_px, Sigma_disparite, Ecart_prof, K_event, Vang_min_event, et par
%       classe S (taille [m]), N (pixels), Kth (gain thermique), Rho (réflectivité à 905 nm)
%   Sortie : + fov_h, fov_v [rad], w_traitee, ifov [rad], range (portée par classe), taille,
%   sigma_r, sigma_ang, sigma_vr, measures_range, focal_px (stéréo), range_prof (stéréo),
%   min_ang_rate (événementielle), mount_pitch, mount_r. Modèle de détection : sensor_model_objet.
%
%   PORTÉE PAR CLASSE (mêmes formules que le classeur, colonnes « Portée de détection ») :
%   - caméra : R = S ÷ (N × IFOV), IFOV = champ horizontal ÷ min(largeur utile, W_traitement) :
%     le détecteur doit avoir N pixels sur la taille caractéristique S de l'objet (1 pixel sur un
%     conducteur) ; × Kth pour une thermique, × K_event pour une événementielle ; une ToF est
%     plafonnée à sa profondeur max ;
%   - télémètre : R = portée publiée × √(Rho ÷ réflectivité de la fiche), plafonnée à la portée
%     max ; pour un conducteur plus fin que la tache du faisceau, l'écho est proportionnel à la
%     part de la tache qu'il couvre : R = (Rho × S × R_fiche² ÷ (réflectivité × divergence))^(1/3).
%   S et N sont calés pour que la caméra télé générique (cam_tele : 30°, 1920 px traités)
%   retrouve ses portées, Kth pour que la thermique générique (cam_thermal) retrouve les siennes.
CLASSES = 6;
e.fov_h = deg2rad(e.fov_h_deg);
e.fov_v = deg2rad(e.fov_v_deg);
tel = strcmp(e.kind, 'telemetre');
e.taille = P.S(:).';
R = zeros(1, CLASSES);
if tel
    beam = deg2rad(e.beam_div_deg);
    e.w_traitee = NaN; e.ifov = beam;
    for c = 1:CLASSES
        R(c) = min(e.prof_max, e.range_ref*sqrt(P.Rho(c)/e.rho_ref));
        if c == 3                                    % conducteur plus fin que la tache du faisceau
            R(c) = min(R(c), (P.Rho(c)*P.S(c)*e.range_ref^2/(e.rho_ref*beam))^(1/3));
        end
    end
    e.sigma_ang = [beam beam]/2;
else
    e.w_traitee = min(e.w_utile, P.W_traitement);
    e.ifov = e.fov_h/e.w_traitee;
    switch e.kind
        case 'thermal', K = P.Kth(:).';
        case 'event',   K = P.K_event*ones(1, CLASSES);
        otherwise,      K = ones(1, CLASSES);
    end
    R = P.S(:).'./(P.N(:).'*e.ifov).*K;
    if strcmp(e.kind, 'tof'), R = min(R, e.prof_max); end
    e.sigma_ang = e.ifov*P.Sigma_px*[1 1];
end
e.range = round(R);
sr = e.sigma_r_m; if ~isfinite(sr), sr = 0; end
srr = e.sigma_r_rel; if ~isfinite(srr), srr = 0; end
if strcmp(e.kind, 'stereo')
    e.focal_px = e.w_traitee/2/tan(e.fov_h/2);
    if ~isfinite(e.sigma_disp), e.sigma_disp = P.Sigma_disparite; end
    e.sigma_r = [sr 0 NaN];                          % NaN : z^2 sigma_disp / (f b) dans le modèle
    e.range_prof = round(P.Ecart_prof*e.focal_px*e.baseline/e.sigma_disp);
else
    e.sigma_r = [sr srr 0];
end
e.sigma_vr = NaN;
e.measures_range = double(any(strcmp(e.kind, {'stereo', 'tof', 'telemetre'})));
if strcmp(e.kind, 'event'), e.min_ang_rate = deg2rad(P.Vang_min_event); end
% montage par défaut : axe sur l'horizon pour un champ vertical étroit (télé, télémètre),
% 5° sous l'horizon sinon (comme les caméras génériques)
if tel || e.fov_v_deg < 30
    e.mount_pitch = 0;
else
    e.mount_pitch = deg2rad(-5);
end
if tel, e.mount_r = [0.6; 0; -0.05]; else, e.mount_r = [0.6; 0; 0]; end
end

function L = sl_lidar_sim(cle, s, max_rayons)
%SL_LIDAR_SIM  Paramètres de simuler_lidar (lidar_study) à partir d'une entrée du catalogue.
%   L = sl_lidar_sim(cle, s, max_rayons) : au-delà de max_rayons rayons par trame, la grille est
%   allégée (affichage seulement) ; L.allege donne le facteur d'allègement par axe.
L.id = cle;
if isfield(s, 'az_lim_deg')
    sim.AzimuthLimits = s.az_lim_deg;
    sim.ElevationLimits = s.el_lim_deg;
    sim.AzimuthResolution = s.res_az_deg;
    sim.ElevationResolution = s.res_el_deg;
    sim.NbLignes = s.n_lines;
    sim.MaxRange = s.range_max;
    sim.MaxRange10 = s.range10;
    sim.MinRange = s.range_min;
    sim.RangeAccuracy = s.sigma_range;
else
    % LiDAR générique (Livox) : grille uniforme déduite du débit de points
    fh = rad2deg(s.fov_h); fv = rad2deg(s.fov_v);
    pas = sqrt(fh * fv / (s.points_per_s / s.rate));
    sim.AzimuthLimits = [-fh/2 fh/2];
    sim.ElevationLimits = [-fv/2 fv/2];
    sim.AzimuthResolution = pas;
    sim.ElevationResolution = pas;
    sim.NbLignes = NaN;
    sim.MaxRange = max(s.range);
    sim.MaxRange10 = s.range(3);          % classe ligne : réflectivité 10 %
    sim.MinRange = 0.1;
    sim.RangeAccuracy = s.sigma_r(1);
end
sim.UpdateRate = s.rate;
% nombre de rayons d'une trame, allégé au-delà de max_rayons (affichage seulement)
nAz = max(1, round(diff(sim.AzimuthLimits) / sim.AzimuthResolution));
if isfinite(sim.NbLignes) && sim.NbLignes >= 2
    nEl = sim.NbLignes;
else
    nEl = max(2, round(diff(sim.ElevationLimits) / sim.ElevationResolution) + 1);
end
L.allege = max(1, sqrt(nAz * nEl / max_rayons));
if L.allege > 1
    sim.AzimuthResolution = sim.AzimuthResolution * L.allege;
    if isfinite(sim.NbLignes) && sim.NbLignes >= 2
        sim.NbLignes = max(2, round(sim.NbLignes / L.allege));
    else
        sim.ElevationResolution = sim.ElevationResolution * L.allege;
    end
end
L.sim = sim;
end

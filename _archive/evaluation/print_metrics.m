function print_metrics(M, nom)
%PRINT_METRICS  Affiche les métriques calculées par compute_metrics.
fprintf('===== Métriques %s (t >= %.0f s) =====\n', nom, M.t_start);
for i = 1:size(M.radius_err, 1)
    fprintf('Drone %d : rayon RMS %.2f m (max %.2f) | altitude RMS %.2f m (max %.2f) | V air %.1f à %.1f m/s\n', ...
        i, M.radius_err(i, 1), M.radius_err(i, 2), M.alt_err(i, 1), M.alt_err(i, 2), ...
        M.airspeed(i, 1), M.airspeed(i, 2));
end
fprintf('Charge : écart horizontal au centre moyen %.2f m (max %.2f) | z moyen %.2f m (équilibre %.2f, écart-type %.3f)\n', ...
    M.payload_offset_mean, M.payload_offset_max, M.payload_z_mean, M.payload_z_eq, M.payload_z_std);
fprintf('Charge : balancement max %.2f deg (RMS %.2f) | inclinaison max %.2f deg | vitesse max %.2f m/s\n', ...
    M.swing_max_deg, M.swing_rms_deg, M.tilt_max_deg, M.payload_speed_max);
fprintf('Tensions [N] (équilibre %.2f) :\n', M.tension_eq);
for i = 1:numel(M.tension_mean)
    fprintf('  câble %d : moy %.2f, min %.2f, max %.2f, mou %.1f %% du temps\n', ...
        i, M.tension_mean(i), M.tension_min(i), M.tension_max(i), 100*M.slack_fraction(i));
end
end

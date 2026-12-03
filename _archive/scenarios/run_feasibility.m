%% Faisabilité de l'essaim « rotor » : N = 3/4 drones de 50 kg, charge 200/250/300 kg, R = 10 m
% Pour chaque configuration et chaque longueur de câble : vitesse orbitale qui minimise
% l'envergure requise (CL <= CL_lim à la vitesse air la plus faible), en vol stationnaire
% (translation 0) et en translation à 50 km/h. Figure : evaluation\figures\faisabilite_rotor.png
%
% Lancer depuis la racine du simulateur :  >> startup_sim ; run_feasibility

% ----------------------------------------------------------------------------
% Réglages
% ----------------------------------------------------------------------------
N_LISTE = [3 4];
MASSES = [200 250 300];             % charge [kg]
V_LISTE = 10:1:60;                  % vitesses orbitales testées [m/s]
L_LISTE = [5 8 9.6 9.7 9.8 10 10.5 11 12 13 15 20 25 30];   % longueurs de câble testées [m]
% (resserré juste au-dessus de R - r_attache = 9,55 m : câbles presque horizontaux = régime « rotor »)
V_TRANSLATION = 50/3.6;             % [m/s]

if ~exist('init_params', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end
P = init_params();
fprintf(['Hypothèses : drone %.0f kg, AR %.0f, CL_lim %.1f (CL_max %.1f), CD0 %.3f, poussée %.0f N, ' ...
    'puissance %.0f kW, n_max %.1f, V_max %.0f m/s ; R = %.0f m ; câble ≤ %.0f N\n'], P.drone.m, ...
    P.drone.AR, P.drone.CL_lim, P.drone.CL_max, P.drone.CD0, P.drone.T_max, P.drone.P_max/1e3, ...
    P.drone.n_max, P.drone.V_max, P.swarm.R, P.cable.T_max);

res = struct();
for Vt = [0, V_TRANSLATION]
    fprintf('\n================ Translation %.1f m/s ================\n', Vt);
    for N = N_LISTE
        for mp = MASSES
            Rz = rotor_feasibility(P, N, mp, V_LISTE, L_LISTE, Vt);
            cle = sprintf('N%d_%dkg_Vt%d', N, mp, round(Vt));
            res.(cle) = Rz;
            fprintf('--- N = %d, charge %d kg ---\n', N, mp);
            fprintf('   L [m] | V orb [m/s] | envergure [m] | S [m2] |  n   | φ [°] | tension [N] | puissance [kW] | accél. [g] | charge sous drones [m]\n');
            for b = Rz.best
                if isnan(b.V)
                    % raison : au V le moins défavorable en poussée
                    iL = find(L_LISTE == b.L);
                    r = Rz.ratio_T(iL, :);
                    if all(isnan(r))
                        fprintf('   %5.1f | INFAISABLE : %s\n', b.L, Rz.limit{iL, 1});
                    else
                        [rmin, iV] = min(r);
                        fprintf('   %5.1f | INFAISABLE : au mieux V = %.0f m/s, envergure %.1f m : %s (poussée requise / admise = %.1f)\n', ...
                            b.L, V_LISTE(iV), Rz.span_req(iL, iV), Rz.limit{iL, iV}, rmin);
                    end
                else
                    fprintf('   %5.1f | %11.0f | %13.2f | %6.2f | %4.2f | %5.1f | %11.0f | %14.1f | %10.1f | %8.1f\n', ...
                        b.L, b.V, b.span, b.S, b.n, b.phi_deg, b.tension, b.power_kW, b.a_lat_g, b.dz);
                end
            end
        end
    end
end

% ----------------------------------------------------------------------------
% Figure : envergure requise sur (V, L), charge 250 kg, N = 3 et 4, translation 50 km/h
% ----------------------------------------------------------------------------
dossier = fullfile(fileparts(mfilename('fullpath')), '..', 'evaluation', 'figures');
f = figure('Visible', 'off', 'Position', [100 100 1400 560]);
cles = {sprintf('N3_250kg_Vt%d', round(V_TRANSLATION)), sprintf('N4_250kg_Vt%d', round(V_TRANSLATION))};
for c = 1:2
    Rz = res.(cles{c});
    subplot(1, 2, c); hold on;
    s = Rz.span_req; s(~Rz.ok) = NaN;
    h = imagesc(V_LISTE, L_LISTE, s); set(h, 'AlphaData', ~isnan(s));
    axis xy tight; colorbar; caxis([2 12]);
    [cc, hh] = contour(V_LISTE, L_LISTE, Rz.span_req, [3 4 5 6 8 10], 'k');
    clabel(cc, hh, 'FontSize', 8);
    xlabel('vitesse orbitale V [m/s]'); ylabel('longueur de câble L [m]');
    title(sprintf('N = %d, charge 250 kg : envergure requise [m] (couleur = faisable)', Rz.N));
    grid on; box on;
end
sgtitle(sprintf(['Essaim « rotor » R = %.0f m, drones %.0f kg, translation %.1f m/s — ' ...
    'blanc : infaisable (poussée/puissance, n, φ, V_max ou tension)'], P.swarm.R, P.drone.m, V_TRANSLATION));
fig = fullfile(dossier, 'faisabilite_rotor.png');
exportgraphics(f, fig, 'Resolution', 150); close(f);
fprintf('\nFigure : %s\n', fig);
save(fullfile(dossier, '..', 'faisabilite_rotor.mat'), 'res');

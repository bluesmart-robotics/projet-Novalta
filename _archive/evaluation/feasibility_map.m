function F = feasibility_map(P_base, N_list, V_list, L_list, nom)
%FEASIBILITY_MAP  Domaine de faisabilité de l'orbite (vitesse V x longueur de câble L).
%
%   F = feasibility_map()                         valeurs par défaut (N = 3 et 4)
%   F = feasibility_map(P_base, N_list, V_list, L_list, nom)
%
%   Pour chaque (N, V, L) : équilibre sans vent (orbit_equilibrium) et critères avec marges :
%   CL <= 0,8 CL_max, poussée <= 0,8 T_max, inclinaison <= φ_max, V <= V_max.
%   F.feasible{n}(iL, iV), F.CL{n}, F.thrust{n} ; figure PNG evaluation\figures\<nom>.png ;
%   F.V_range(n, iL) = [V_min V_max] faisables pour chaque L (NaN si aucune).
if nargin < 1 || isempty(P_base), P_base = init_params(); end
if nargin < 2 || isempty(N_list), N_list = [3 4]; end
if nargin < 3 || isempty(V_list), V_list = 10:0.25:40; end
if nargin < 4 || isempty(L_list), L_list = 30:1:100; end
if nargin < 5, nom = 'faisabilite_V_L'; end

ws = warning('off', 'derive_params:equilibre');
w2 = warning('off', 'derive_params:vent');
F.N_list = N_list; F.V_list = V_list; F.L_list = L_list;
for n = 1:numel(N_list)
    Pn = P_base;
    Pn.swarm.N = N_list(n);
    fz = false(numel(L_list), numel(V_list));
    CL = nan(size(fz)); Tq = nan(size(fz)); phi = nan(size(fz));
    for iL = 1:numel(L_list)
        Pn.cable.L = L_list(iL);
        Pn = derive_params(Pn);               % raideur, attaches, etc. pour ce L
        for iV = 1:numel(V_list)
            e = orbit_equilibrium(Pn, V_list(iV));
            fz(iL, iV) = e.feasible == 1;
            CL(iL, iV) = e.CL; Tq(iL, iV) = e.thrust; phi(iL, iV) = e.phi;
        end
    end
    F.feasible{n} = fz; F.CL{n} = CL; F.thrust{n} = Tq; F.phi{n} = phi;
    for iL = 1:numel(L_list)
        v = V_list(fz(iL, :));
        if isempty(v)
            F.V_range(n, iL, :) = [NaN NaN];
        else
            F.V_range(n, iL, :) = [min(v) max(v)];
        end
    end
end
warning(ws); warning(w2);

% --- Figure (seulement si la grille est en 2D) --------------------------------------
F.figure = '';
if numel(V_list) < 2 || numel(L_list) < 2 || isempty(nom)
    return
end
dossier = fullfile(fileparts(mfilename('fullpath')), 'figures');
if ~exist(dossier, 'dir'), mkdir(dossier); end
f = figure('Visible', 'off', 'Position', [100 100 1300 520]);
for n = 1:numel(N_list)
    subplot(1, numel(N_list), n); hold on;
    imagesc(V_list, L_list, double(F.feasible{n})); axis xy tight;
    colormap(gca, [0.95 0.85 0.85; 0.75 0.92 0.75]); caxis([0 1]);
    [c, h] = contour(V_list, L_list, F.CL{n}, [0.6 0.8 0.96 1.2]*P_base.drone.CL_max/1.2, 'b');
    clabel(c, h, 'FontSize', 8, 'Color', 'b');
    contour(V_list, L_list, F.thrust{n}, 0.8*P_base.drone.T_max*[1 1], 'r', 'LineWidth', 1.5);
    contour(V_list, L_list, rad2deg(abs(F.phi{n})), rad2deg(P_base.drone.phi_max)*[1 1], 'm', 'LineWidth', 1.5);
    xline(P_base.drone.V_max, 'k--');
    yline(P_base.swarm.R, 'k:');
    xlabel('vitesse air V [m/s]'); ylabel('longueur de câble L [m]');
    title(sprintf('N = %d drones (vert = faisable)', N_list(n)));
    grid on; box on;
end
sgtitle(sprintf(['Faisabilité de l''orbite : R = %.0f m, drone %.1f kg / %.1f m d''envergure (S = %.3f m^2), ' ...
    'charge %.0f kg — bleu : CL, rouge : 80 %% T_{max}, magenta : φ_{max}'], P_base.swarm.R, ...
    P_base.drone.m, P_base.drone.span, P_base.drone.S, P_base.payload.m));
F.figure = fullfile(dossier, [nom '.png']);
exportgraphics(f, F.figure, 'Resolution', 150);
close(f);
end

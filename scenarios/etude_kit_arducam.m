function T = etude_kit_arducam(opt)
%ETUDE_KIT_ARDUCAM  Kit Arducam B0331 (4 caméras OV9782 synchronisées, 1 sortie MIPI) contre la
%   base V8 (Airy + 3 RPi GS 6 mm) : identification, couverture, bilan, scénario unique.
%
%   T = etude_kit_arducam()        calcul géométrique + bilan + scénario unique (SU), ~2 min / archi
%   T = etude_kit_arducam(opt)     opt.archs ({'V8','K2','K3','K4'}), opt.su (true), opt.figures (true)
%   Sorties : tableau T (une ligne par architecture), evaluation\kit_arducam.csv,
%   docs\figures\kit_arducam.png. Explication : docs\kit_arducam.md.
%
%   Distance d'identification théorique : d = S / (N_ident x IFOV), S = 0,5 m (arbre, classe 1),
%   N_ident = 20 px (hyp. H80, identification_params). Couverture : union des champs horizontaux
%   des caméras (lacet ± HFOV/2) comparée à l'exigence ±60° ; champ vertical : site ± VFOV/2
%   comparé à -30° / +10°. Bilan : sl_bilan avec Orin Nano et avec Pi 5 + Hailo-8.
if nargin < 1, opt = struct(); end
if ~isfield(opt, 'archs'), opt.archs = {'V8', 'K2', 'K3', 'K4'}; end
if ~isfield(opt, 'su'), opt.su = true; end
if ~isfield(opt, 'figures'), opt.figures = true; end
C = sensor_catalog(); P = identification_params(); E = exigences();
racine = fileparts(fileparts(mfilename('fullpath')));
n = numel(opt.archs);
nom = strings(n, 1); ncam = zeros(n, 1); hfov = zeros(n, 1); d_id = zeros(n, 1);
couv_h = zeros(n, 1); couv_v = zeros(n, 2); ok_h = false(n, 1);
m_orin = zeros(n, 1); w_orin = zeros(n, 1); e_orin = zeros(n, 1);
m_pi = zeros(n, 1); w_pi = zeros(n, 1); e_pi = zeros(n, 1);
su_ok = nan(n, 1); su_n = nan(n, 1); su_pre = nan(n, 1); su_fa = nan(n, 1); su_mauv = nan(n, 1);
for i = 1:n
    A = sensor_architecture(opt.archs{i});
    nom(i) = string(opt.archs{i});
    cams = arrayfun(@(m) strcmp(C.(m.sensor).kind, 'mono'), A.mounts);
    Mc = A.mounts(cams); ncam(i) = numel(Mc);
    c = C.(Mc(1).sensor);
    hfov(i) = rad2deg(c.fov_h);
    d_id(i) = c.taille(1)/(P.N_ident*c.ifov);
    az = -90:0.25:90; vu = false(size(az));
    for m = Mc(:).'
        cc = C.(m.sensor);
        vu = vu | abs(mod(az - rad2deg(m.yaw) + 180, 360) - 180) <= rad2deg(cc.fov_h)/2;
    end
    bord = az(find(~vu & az >= 0, 1)); if isempty(bord), bord = 90; end
    couv_h(i) = bord - 0.25;
    ok_h(i) = all(vu(az >= E.champ_az(1) & az <= E.champ_az(2)));
    couv_v(i, :) = rad2deg(Mc(1).pitch) + [-1 1]*rad2deg(c.fov_v)/2;
    B1 = sl_bilan(A, struct('calculateur', 'cpu_orin_nano'));
    B2 = sl_bilan(A, struct('calculateur', 'cpu_pi5_hailo8'));
    m_orin(i) = B1.masse; w_orin(i) = B1.puissance; e_orin(i) = B1.prix;
    m_pi(i) = B2.masse; w_pi(i) = B2.puissance; e_pi(i) = B2.prix;
    if opt.su
        [R, y] = sl_fusion_suivi(A, struct('figures', false, 'verbose', false));
        su_ok(i) = y(1); su_n(i) = y(2); su_pre(i) = y(3); su_fa(i) = y(4);
        if isfield(R, 'I') && isfield(R.I, 'n_mauvaise'), su_mauv(i) = R.I.n_mauvaise; end
        fprintf('%s : %d / %d identifiées à >= 40 m, préavis %.1f s, %d fausses alertes\n', ...
            nom(i), y(1), y(2), y(3), y(4));
    end
end
T = table(nom, ncam, hfov, d_id, couv_h, ok_h, couv_v(:, 1), couv_v(:, 2), ...
    m_orin, w_orin, e_orin, m_pi, w_pi, e_pi, su_ok, su_n, su_pre, su_fa, su_mauv, ...
    'VariableNames', {'archi', 'cameras', 'hfov_deg', 'd_id_m', 'couv_h_deg', 'couv_60', ...
    'v_bas_deg', 'v_haut_deg', 'masse_orin_kg', 'puiss_orin_W', 'prix_orin_eur', ...
    'masse_pi5_kg', 'puiss_pi5_W', 'prix_pi5_eur', 'su_id40', 'su_menaces', 'su_preavis_s', ...
    'su_fausses_alertes', 'su_mauvaise_classe'});
disp(T)
dossier = fullfile(racine, 'evaluation'); if ~exist(dossier, 'dir'), mkdir(dossier); end
writetable(T, fullfile(dossier, 'kit_arducam.csv'));
if opt.figures
    f = figure('Visible', 'off', 'Position', [100 100 1100 420]);
    subplot(1, 2, 1);
    bar(categorical(nom, nom), d_id); yline(E.d_id, 'r--', 'exigence 40 m', 'LineWidth', 1.5);
    ylabel('distance d''identification théorique [m]'); title('Identification (20 px sur un arbre de 0,5 m)');
    subplot(1, 2, 2);
    bar(categorical(nom, nom), [m_pi e_pi/1000]); legend({'masse [kg]', 'prix [k€]'}, 'Location', 'northwest');
    title('Bilan plateau avec Pi 5 + Hailo-8 (+20 %)');
    dfig = fullfile(racine, 'docs', 'figures'); if ~exist(dfig, 'dir'), mkdir(dfig); end
    exportgraphics(f, fullfile(dfig, 'kit_arducam.png'), 'Resolution', 150); close(f);
end
end

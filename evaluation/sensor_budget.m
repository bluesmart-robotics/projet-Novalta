function B = sensor_budget(arch, lidar360, afficher)
%SENSOR_BUDGET  Bilan masse / puissance et conformité aux exigences d'une architecture capteurs
%   montée sur le PLATEAU (la charge).
%
%   B = sensor_budget('C')                    architecture C, sans LiDAR 360°
%   B = sensor_budget('C', 1)                 + LiDAR Mid-360 sous le plateau
%   B = sensor_budget('all')                  compare A, B, C, D, les architectures LiDAR L1 à L4,
%                                             C avec le radar ARS 548 et les architectures radar R1 à R4
%   B = sensor_budget({'C', 'R1', 'C+radar_mr72@90'})   liste d'architectures au choix
%   B = sensor_budget('LIDAR_RS_EM4')         un LiDAR du tableau seul (voir sensor_architecture)
%   B = sensor_budget('RADAR_ARS548')         un radar du tableau seul
%
%   Sorties : masse [kg] et puissance [W] par capteur, total du plateau (capteurs + calculateur
%   + 20 % de fixations / câblage / conversion, + LiDAR 360° en option) ; énergie sur 1 h ;
%   coût d'achat indicatif des capteurs et du calculateur (price_eur du catalogue, € HT à
%   l'unité, hors intégration ; NaN si un prix manque) ;
%   conformité par classe de cible : portée >= 30 m (cible 100 m), fréquence >= 20 Hz, temps
%   d'alerte portée / V_essaim, en clair / fumée / nuit ; couverture azimutale des secteurs
%   FIXES (le plateau ne tourne pas : un secteur ne balaie pas l'horizon).
%   Géométrie des champs (tous capteurs, quelle que soit leur cadence) :
%     rate_band    rafraîchissement nominal de la tranche de vol vue à 100 m devant [Hz] : somme
%                  des cadences des capteurs qui voient TOUTE la tranche (site de dz_bas à dz_haut
%                  de l'enveloppe à 100 m) et portent à 100 m (classe pylône / mât) ;
%     el_front     site couvert dans l'axe [min max] [°] ; el_front_gap : 1 si trou dans ce site ;
%     az_coverage_all  part de l'horizon (site 0) vue par au moins un capteur.
%   Le budget masse / énergie disponible sur le plateau n'est pas connu (03_QUESTIONS_CLIENT).
if nargin < 1 || isempty(arch), arch = 'C'; end
if nargin < 2 || isempty(lidar360), lidar360 = 0; end
if nargin < 3, afficher = true; end
if iscell(arch) || strcmpi(arch, 'all')
    liste = arch;
    if ~iscell(arch), liste = {'A', 'B', 'C', 'D', 'L1', 'L2', 'L3', 'L4', 'C_ARS548', 'R1', 'R2', 'R3', 'R4'}; end
    B = struct([]);
    for a = liste(:).'
        b = sensor_budget(a{1}, lidar360, false);
        B = [B, b]; %#ok<AGROW>
    end
    if afficher, afficher_comparaison(B); end
    return
end

EXIG.range_min = 30; EXIG.range_cible = 100; EXIG.rate_min = 20; EXIG.rate_max = 50;
FRAIS_INTEGRATION = 0.20;                % fixations, câbles, conversion d'énergie (hyp.)
V_essaim = 50/3.6;                       % vitesse du plateau pour le temps d'alerte [m/s]

C = sensor_catalog(); A = sensor_architecture(arch);
nS = numel(A.mounts);
B.arch = A.name; B.label = A.label; B.lidar360 = lidar360;
B.sensors = cell(nS, 1); B.mass = zeros(nS, 1); B.power = zeros(nS, 1); B.rate = zeros(nS, 1);
B.price = nan(nS, 1);
B.range = zeros(nS, numel(C.classes)); B.fov_h = zeros(nS, 1); B.yaw = zeros(nS, 1);
for k = 1:nS
    s = C.(A.mounts(k).sensor);
    B.sensors{k} = A.mounts(k).sensor; B.mass(k) = s.mass; B.power(k) = s.power;
    B.rate(k) = s.rate; B.range(k, :) = s.range; B.fov_h(k) = s.fov_h; B.yaw(k) = A.mounts(k).yaw;
    B.smoke(k, 1) = s.smoke; B.night(k, 1) = s.night;
    if isfield(s, 'price_eur'), B.price(k) = s.price_eur; end
end
cpu = C.(A.computer);
B.computer = A.computer;
l360 = C.lidar_mid360;
B.platform_mass = (sum(B.mass) + cpu.mass + lidar360*l360.mass)*(1 + FRAIS_INTEGRATION);
B.platform_power = (sum(B.power) + cpu.power + lidar360*l360.power)*(1 + FRAIS_INTEGRATION);
% Coût d'achat indicatif (€ HT, à l'unité, hors intégration)
B.cost_eur = sum(B.price) + prix(cpu) + lidar360*prix(l360);
% Énergie sur 1 h de mission et masse de batterie dédiée (Li-ion 200 Wh/kg, hyp.)
B.energy_1h_Wh = B.platform_power*1;
B.battery_kg_1h = B.energy_1h_Wh/200;

% Géométrie des champs, toutes cadences (montages réels : lacet, site, champ asymétrique)
env = collision_envelope(init_platform());
el_band = atan2(linspace(env.dz_bas, env.dz_haut, 7), 100);
el_axe = deg2rad(-60:0.25:60);
az = linspace(-pi, pi, 721);
vu_band = zeros(size(el_band)); vu_axe = false(size(el_axe)); vu_az = false(size(az));
B.covers_band = false(nS, 1);
for k = 1:nS
    s = C.(A.mounts(k).sensor); m = A.mounts(k);
    if max(s.range([1 2])) >= 100
        vb = voit_(s, m, zeros(size(el_band)), el_band);
        vu_band = vu_band + s.rate*vb;
        B.covers_band(k) = all(vb);
    end
    vu_axe = vu_axe | voit_(s, m, zeros(size(el_axe)), el_axe);
    vu_az = vu_az | voit_(s, m, az, zeros(size(az)));
end
B.rate_band = min(vu_band);
B.el_front = rad2deg([min(el_axe(vu_axe)), max(el_axe(vu_axe))]);
if isempty(B.el_front), B.el_front = [NaN NaN]; end
B.el_front_gap = any(vu_axe) && any(~vu_axe(find(vu_axe, 1):find(vu_axe, 1, 'last')));
B.az_coverage_all = mean(vu_az);
% Conformité par classe : meilleure portée parmi les capteurs dont la fréquence suffit. Un capteur
% plus lent compte s'il voit toute la tranche de vol à 100 m et que les capteurs qui la voient la
% rafraîchissent ensemble à 20 Hz ou plus (deux LiDAR à 10 Hz qui se recouvrent, en opposition de phase)
ok_rate = B.rate >= EXIG.rate_min | (B.covers_band & B.rate_band >= EXIG.rate_min);
B.range_fused = max(B.range.*ok_rate, [], 1);           % portée « utile » (>= 20 Hz)
B.range_any = max(B.range, [], 1);                        % portée tous capteurs confondus
B.range_smoke = max(B.range.*B.smoke.*ok_rate, [], 1);
B.range_night = max(B.range.*B.night.*ok_rate, [], 1);
B.warning_time = B.range_fused/V_essaim;
B.ok_30 = B.range_fused >= EXIG.range_min;
B.ok_100 = B.range_fused >= EXIG.range_cible;
B.rate_ok = ok_rate;
% Couverture azimutale : part de l'horizon (site 0) rafraîchie à 20 Hz ou plus par les secteurs
% FIXES, cadences des capteurs qui se recouvrent additionnées (LiDAR 360° en option : compté à part)
rate_az = zeros(size(az));
for k = 1:nS
    rate_az = rate_az + B.rate(k)*voit_(C.(B.sensors{k}), A.mounts(k), az, zeros(size(az)));
end
B.az_coverage = mean(rate_az >= EXIG.rate_min);          % part de l'horizon vue à >= 20 Hz
B.az_coverage_any = min(1, B.az_coverage + lidar360);     % avec le LiDAR 360° (10 Hz)

if afficher
    fprintf('\n===== Architecture %s sur le plateau (LiDAR 360° : %d) =====\n', A.label, lidar360);
    fprintf('%-14s %-44s %7s %7s %6s %7s\n', 'capteur', 'référence', 'masse', 'W', 'Hz', 'champ');
    for k = 1:nS
        s = C.(B.sensors{k});
        fprintf('%-14s %-44s %5.2f kg %5.1f W %4.0f %5.0f°\n', B.sensors{k}, s.ref, s.mass, ...
            s.power, s.rate, rad2deg(s.fov_h));
    end
    fprintf('%-14s %-44s %5.2f kg %5.1f W\n', B.computer, cpu.ref, cpu.mass, cpu.power);
    if lidar360, fprintf('%-14s %-44s %5.2f kg %5.1f W\n', 'lidar_mid360', l360.ref, l360.mass, l360.power); end
    fprintf(['PLATEAU (+%.0f %% intégration) : %.2f kg, %.0f W ; 1 h = %.0f Wh = %.2f kg de batterie\n'], ...
        100*FRAIS_INTEGRATION, B.platform_mass, B.platform_power, B.energy_1h_Wh, B.battery_kg_1h);
    fprintf('Coût d''achat indicatif (capteurs + calculateur, à l''unité, hors intégration) : %s\n', euros(B.cost_eur));
    fprintf('Exigences : portée >= %d m (cible %d m), %d-%d Hz, temps d''alerte à %.1f m/s\n', ...
        EXIG.range_min, EXIG.range_cible, EXIG.rate_min, EXIG.rate_max, V_essaim);
    fprintf('  capteurs à 20 Hz ou plus (seuls ou par recouvrement) : %s\n', strjoin(B.sensors(ok_rate).', ', '));
    fprintf('  %-14s %9s %8s %8s %10s %6s %6s\n', 'classe', 'portée', 'fumée', 'nuit', 'alerte', '30 m', '100 m');
    for c = 1:numel(C.classes)
        fprintf('  %-14s %7.0f m %6.0f m %6.0f m %8.1f s %6s %6s\n', C.classes{c}, B.range_fused(c), ...
            B.range_smoke(c), B.range_night(c), B.warning_time(c), oui(B.ok_30(c)), oui(B.ok_100(c)));
    end
    fprintf('  couverture azimutale (secteurs fixes, >= 20 Hz) : %.0f %% de l''horizon\n', 100*B.az_coverage);
    fprintf(['  toutes cadences : horizon vu à %.0f %% ; site couvert dans l''axe %+.1f° à %+.1f°%s ; ' ...
        'tranche de vol à 100 m rafraîchie à %.0f Hz\n'], 100*B.az_coverage_all, B.el_front, ...
        trou_(B.el_front_gap), B.rate_band);
end
end

function afficher_comparaison(B)
C = sensor_catalog();
fprintf('\n===== Comparaison des architectures sur le plateau =====\n');
fprintf('%-9s %-62s %7s %5s %6s %6s %6s %13s %7s | portée utile (>= 20 Hz) par classe [m]\n', 'arch', '', ...
    'kg', 'W', 'k€ HT', 'azim.', 'horiz.', 'site axe', 'tranche');
fprintf('%-9s %-62s %7s %5s %6s %6s %6s %13s %7s | %s\n', '', '', '', '', '', '>=20Hz', 'tout', '[°]', '[Hz]', ...
    strjoin(C.classes, ' / '));
for b = B
    fprintf('%-9s %-62s %7.2f %5.0f %6.1f %5.0f%% %5.0f%% %6.0f/%+4.0f%s %7.0f | %s\n', b.arch, b.label, b.platform_mass, ...
        b.platform_power, b.cost_eur/1e3, 100*b.az_coverage, 100*b.az_coverage_all, b.el_front, ...
        trou_(b.el_front_gap, '*'), b.rate_band, sprintf('%4.0f ', b.range_fused));
end
fprintf(['azim. >=20Hz : horizon vu par les capteurs à 20 Hz ou plus ; horiz. tout : par tous les capteurs ; ' ...
    'site axe : site couvert devant (* : avec un trou) ;\ntranche : rafraîchissement nominal de la tranche de ' ...
    'vol à 100 m (deux LiDAR à 10 Hz qui se recouvrent : 20 Hz)\n']);
fprintf('Fumée dense : portée utile par classe [m]\n');
for b = B, fprintf('  %s : %s\n', b.arch, sprintf('%4.0f ', b.range_smoke)); end
fprintf('Nuit : portée utile par classe [m]\n');
for b = B, fprintf('  %s : %s\n', b.arch, sprintf('%4.0f ', b.range_night)); end
end

function v = voit_(s, m, az, el)
% Directions (az, el) du repère plateau vues par le capteur s monté selon m (lacet, site)
Rm = [cos(m.yaw) -sin(m.yaw) 0; sin(m.yaw) cos(m.yaw) 0; 0 0 1]* ...
     [cos(-m.pitch) 0 sin(-m.pitch); 0 1 0; -sin(-m.pitch) 0 cos(-m.pitch)];
V = Rm.'*[cos(el).*cos(az); cos(el).*sin(az); sin(el)];
a = atan2(V(2, :), V(1, :)); e = atan2(V(3, :), hypot(V(1, :), V(2, :)));
if isfield(s, 'az_lim')
    al = s.az_lim; elim = s.el_lim;
else
    al = [-1 1]*s.fov_h/2; elim = [-1 1]*s.fov_v/2;
end
if al(2) - al(1) >= 2*pi - 1e-6
    vaz = true(size(a));
else
    vaz = a >= al(1) - 1e-9 & a <= al(2) + 1e-9;
end
v = vaz & e >= elim(1) - 1e-9 & e <= elim(2) + 1e-9;
end

function t = trou_(g, marque)
if nargin < 2, marque = ' (avec un trou)'; end
if g, t = marque; elseif nargin < 2, t = ''; else, t = ' '; end
end

function p = prix(c)
if isfield(c, 'price_eur'), p = c.price_eur; else, p = NaN; end
end

function s = euros(x)
if isnan(x), s = 'prix manquant'; else, s = sprintf('%.0f € HT', x); end
end

function s = oui(b)
if b, s = 'oui'; else, s = 'NON'; end
end

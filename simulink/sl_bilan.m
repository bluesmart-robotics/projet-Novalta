function B = sl_bilan(A, opt)
%SL_BILAN  Bilan d'une architecture montée sur le plateau : masse, puissance, prix, portée dans
%   l'axe de vol par classe d'obstacle et vitesse maximale sûre.
%
%   B = sl_bilan(A)          A : sl_architecture (bloc Simulink) ou sensor_architecture
%   B = sl_bilan(A, opt)     options (valeurs par défaut) :
%     calculateur ('auto')   'auto' | 'cpu_orin_nano' | 'cpu_orin_nx' | 'cpu_agx_orin' | 'aucun'
%                            auto (hyp.) : Orin Nano jusqu'à 1,5 Mpts/s de LiDAR et 1 caméra,
%                            Orin NX jusqu'à 6 Mpts/s, AGX Orin au-delà
%     frais (0,20)           fixations, câbles, conversion d'énergie (comme sensor_budget)
%     f_min (10 Hz)          rafraîchissement exigé dans l'axe ; deux capteurs identiques qui
%                            voient l'axe s'additionnent (empilés, en opposition de phase)
%     t_reaction (1 s)       détection, décision et début du freinage
%     decel (1,5 m/s²)       décélération de l'essaim avec la charge
%     marge (18 m)           rayon de l'enveloppe à protéger autour de la charge
%     classes                classes prises pour la vitesse max (terrain / arbre, pylône / mât,
%                            ligne, drone ; l'oiseau et le véhicule sont affichés à part)
%     couverture ('enveloppe')  'enveloppe' : la portée d'une classe ne compte que si, à cette
%                            distance, toute la section de l'enveloppe est vue (voir ci-dessous) ;
%                            'axe' : ancien calcul, la portée des capteurs qui voient l'axe de vol
%     dz_haut (6,2 m), dz_bas (-5,4 m)  haut et bas de l'enveloppe autour du centre du plateau
%                            (collision_envelope) ; sa demi-largeur est la marge
%
%   Vitesse max sûre pour une classe : la plus grande vitesse v telle que l'essaim s'arrête avant
%   que l'obstacle n'entre dans l'enveloppe, soit  d_détection >= marge + v t_reaction + v²/(2 decel).
%   Portée utile d'une classe (couverture 'enveloppe', depuis le 03/12/2026) : la plus grande
%   distance d telle que chaque direction de la section de l'enveloppe à la distance d (±marge en
%   largeur, dz_bas..dz_haut en hauteur ; hauteur seule pour la ligne : un fil qui croise la route
%   traverse tout le champ) est vue par des capteurs qui portent à d sur cette classe et dont les
%   cadences cumulées atteignent f_min. Un capteur étroit (télé, télémètre) ne compte donc que là
%   où son champ couvre l'enveloppe ; deux capteurs côte à côte peuvent se compléter. Pour les
%   LiDAR, radars et caméras grand angle des architectures précédentes, le résultat est le même
%   qu'avec l'ancien calcul « dans l'axe ».
%   La portée de détection par classe est celle du catalogue (modèle objet de sensor_catalog) :
%   la géométrie fine (câbles minces entre deux nappes du LiDAR) est vue dans le bloc « Vue 3D ».
%
%   B.masse [kg], B.puissance [W], B.prix [€] : plateau complet (capteurs + calculateur + frais)
%   B.portee (1 x 6) [m], B.vmax (1 x 6) [m/s], B.vmax_globale [m/s], B.classe_limitante
%   B.horizon : part de l'horizon vue par au moins un capteur ; B.dessous : voit sous la charge

if nargin < 2, opt = struct(); end
def = struct('calculateur', 'auto', 'frais', 0.20, 'f_min', 10, 't_reaction', 1.0, ...
    'decel', 1.5, 'marge', 18, 'classes', {{'terrain_arbre', 'pylone_mat', 'ligne', 'drone'}}, ...
    'couverture', 'enveloppe', 'dz_haut', 6.2, 'dz_bas', -5.4);
opt = completer(opt, def);
C = sensor_catalog();
n = numel(A.mounts);
B.label = A.label;
if isfield(A, 'courts'), B.courts = A.courts; else, B.courts = {A.mounts.sensor}; end
B.sensors = {A.mounts.sensor};
B.mass = zeros(n, 1); B.power = zeros(n, 1); B.price = nan(n, 1); B.rate = zeros(n, 1);
B.pps = zeros(n, 1); B.camera = false(n, 1);
B.range = zeros(n, numel(C.classes));
B.axe = false(n, 1);
for k = 1:n
    s = C.(A.mounts(k).sensor);
    m = A.mounts(k);
    B.mass(k) = s.mass;
    B.power(k) = s.power;
    if isfield(s, 'price_eur'), B.price(k) = s.price_eur; end
    B.rate(k) = s.rate;
    if strcmp(s.kind, 'lidar'), B.pps(k) = debit_lidar(s); end
    B.camera(k) = any(strcmp(s.kind, {'stereo', 'mono', 'thermal', 'event', 'tof'}));
    B.range(k, :) = s.range;
    B.axe(k) = voit(s, m, 0, 0);
end

% Rafraîchissement dans l'axe et portée par classe
B.rate_axe = zeros(n, 1);
for k = 1:n
    meme = strcmp(B.sensors(:), B.sensors{k}) & B.axe;
    B.rate_axe(k) = sum(B.rate(meme));
end
B.compte = B.axe & B.rate_axe >= opt.f_min - 1e-9;
B.portee_axe = max([zeros(1, numel(C.classes)); B.range(B.compte, :)], [], 1);
B.classes = C.classes;
if strcmpi(opt.couverture, 'axe')
    B.portee = B.portee_axe;
else
    [B.portee, B.utiles] = portee_enveloppe(A, C, B, opt);
    B.compte = any(B.utiles, 2);              % capteurs qui comptent pour au moins une classe
end
B.vmax = vitesse_max(B.portee, opt);
idx = find(ismember(C.classes, opt.classes));
[B.vmax_globale, j] = min(B.vmax(idx));
B.classe_limitante = C.classes{idx(j)};

% Horizon et dessous
az = linspace(-pi, pi, 361);
vu = false(size(az));
B.dessous = false;
for k = 1:n
    s = C.(A.mounts(k).sensor);
    vu = vu | voit(s, A.mounts(k), az, zeros(size(az)));
    B.dessous = B.dessous | voit(s, A.mounts(k), 0, -pi/2 + 1e-3);
end
B.horizon = mean(vu);

% Calculateur et plateau
cle = opt.calculateur;
if strcmpi(cle, 'auto')
    P = sum(B.pps);
    if P <= 1.5e6 && nnz(B.camera) <= 1
        cle = 'cpu_orin_nano';
    elseif P <= 6e6
        cle = 'cpu_orin_nx';
    else
        cle = 'cpu_agx_orin';
    end
end
if strcmpi(cle, 'aucun')
    cpu = struct('ref', 'aucun', 'mass', 0, 'power', 0, 'price_eur', 0);
else
    cpu = C.(cle);
end
B.calculateur = cle;
B.calculateur_ref = cpu.ref;
B.cpu = [cpu.mass, cpu.power, cpu.price_eur];
B.masse = (sum(B.mass) + cpu.mass) * (1 + opt.frais);
B.puissance = (sum(B.power) + cpu.power) * (1 + opt.frais);
B.prix = sum(B.price) + cpu.price_eur;
B.opt = opt;
end

% -----------------------------------------------------------------------------------------
function [portee, utiles] = portee_enveloppe(A, C, B, opt)
% Portée utile par classe : plus grande distance d (parmi les portées des capteurs) telle que la
% section de l'enveloppe à la distance d est entièrement vue, à f_min ou plus, par les capteurs
% qui portent à d. utiles(k, c) : le capteur k contribue à la portée de la classe c.
ncl = numel(C.classes);
n = numel(A.mounts);
portee = zeros(1, ncl);
utiles = false(n, ncl);
ys = opt.marge * [-1 -0.5 0 0.5 1];
zs = [opt.dz_bas, opt.dz_bas / 2, 0, opt.dz_haut / 2, opt.dz_haut];
for c = 1:ncl
    if strcmp(C.classes{c}, 'ligne'), yc = 0; else, yc = ys; end   % un fil traverse le champ
    [Y, Z] = meshgrid(yc, zs);
    rc = B.range(:, c);
    for d = sort(unique(rc(rc > 0)), 'descend').'
        az = atan2(Y(:).', d);
        el = atan2(Z(:).', hypot(d, Y(:).'));
        cumul = zeros(size(az));
        vus = false(n, 1);
        for k = find(rc >= d - 1e-9).'
            v = voit(C.(A.mounts(k).sensor), A.mounts(k), az, el);
            cumul = cumul + B.rate(k) * v;
            vus(k) = any(v);
        end
        if all(cumul >= opt.f_min - 1e-9)
            portee(c) = d;
            utiles(:, c) = vus;
            break
        end
    end
end
end

function v = vitesse_max(d, opt)
% plus grande vitesse v telle que marge + v t + v²/(2a) <= d
a = opt.decel;
t = opt.t_reaction;
libre = max(d - opt.marge, 0);
v = a * (-t + sqrt(t^2 + 2 * libre / a));
end

function v = voit(s, m, az, el)
% Directions (az, el) du repère plateau vues par le capteur s monté selon m (lacet, site),
% comme dans sensor_budget
Rm = [cos(m.yaw) -sin(m.yaw) 0; sin(m.yaw) cos(m.yaw) 0; 0 0 1] * ...
     [cos(-m.pitch) 0 sin(-m.pitch); 0 1 0; -sin(-m.pitch) 0 cos(-m.pitch)];
V = Rm.' * [cos(el) .* cos(az); cos(el) .* sin(az); sin(el) + zeros(size(az))];
a = atan2(V(2, :), V(1, :));
e = atan2(V(3, :), hypot(V(1, :), V(2, :)));
if isfield(s, 'az_lim')
    al = s.az_lim;
    elim = s.el_lim;
else
    al = [-1 1] * s.fov_h / 2;
    elim = [-1 1] * s.fov_v / 2;
end
if al(2) - al(1) >= 2*pi - 1e-6
    vaz = true(size(a));
else
    vaz = a >= al(1) - 1e-9 & a <= al(2) + 1e-9;
end
v = vaz & e >= elim(1) - 1e-9 & e <= elim(2) + 1e-9;
end

function p = debit_lidar(s)
% points par seconde d'un LiDAR ; s'il manque au catalogue, estimé à partir de la grille de balayage
p = NaN;
if isfield(s, 'points_per_s'), p = s.points_per_s; end
if isfinite(p), return, end
if isfield(s, 'az_lim_deg') && isfield(s, 'res_az_deg')
    nAz = diff(s.az_lim_deg) / s.res_az_deg;
    if isfield(s, 'n_lines') && isfinite(s.n_lines)
        nEl = s.n_lines;
    else
        nEl = diff(s.el_lim_deg) / s.res_el_deg;
    end
    p = nAz * nEl * s.rate;
else
    p = 0;
end
end

function o = completer(o, d)
f = fieldnames(d);
for k = 1:numel(f)
    if ~isfield(o, f{k}) || isempty(o.(f{k})), o.(f{k}) = d.(f{k}); end
end
end

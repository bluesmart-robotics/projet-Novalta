function M = sensor_model_lidar_raycast(c, ctx)
%SENSOR_MODEL_LIDAR_RAYCAST  LiDAR à balayage réel : lancer de rayons sur sa grille de tir.
%
%   M = sensor_model_lidar_raycast(c, ctx)      (même interface que sensor_model_objet)
%   Branché par le champ « model » des entrées lidar_rs_* du catalogue (sensor_catalog,
%   sensor_catalog_lidar_rs). Voir docs\lidar_robosense.md.
%
%   Contrairement au modèle par défaut (un point par objet, portée par classe), ce modèle
%   tire les VRAIS rayons du LiDAR (grille azimut x site de la fiche : résolution, nombre de
%   lignes, champ) et compte ceux qui touchent chaque obstacle. Un objet fin (conducteur de
%   ligne HT, mât lointain, oiseau) n'est donc vu que si la grille est assez serrée.
%
%   Pour rester rapide, les rayons ne sont tirés QUE dans les fenêtres angulaires des
%   obstacles à portée (lancer « fenêtré ») :
%     - conducteurs fins (segments de rayon <= 0,1 m) : colonne par colonne, seulement les
%       2 ou 3 lignes qui encadrent le fil (calcul exact, sans sous-échantillonnage) ;
%     - cylindres, segments épais, sphères, boîtes : rectangle angulaire englobant ; au-delà
%       de c.max_rays_obj rayons, on garde une colonne et une ligne sur k (poids k^2) : les
%       gros objets (arbres, pylônes) restent largement détectés, pour un calcul borné.
%   Chaque rayon est testé contre l'obstacle visé ET les obstacles qui peuvent le masquer
%   (cônes englobants qui se recoupent) et le relief : seul le premier impact compte.
%
%   Portée d'un impact : min(range_max, range10 * sqrt(rho_eff / 0,1)) x facteur fumée,
%   rho = réflectivité de la classe (c.rho), rho_eff = rho x taux de remplissage du
%   faisceau pour les objets fins si c.beam_div > 0 (divergence du faisceau, rad).
%   Détection : au moins c.min_pts impacts sur l'objet dans la trame ; on rend alors
%   ctx.lidar_pts points répartis sur l'objet (comme le modèle par défaut) et le nombre
%   d'impacts (champ n_hits, ignoré par la chaîne).
%   Pas d'impacts au sol (comme le modèle par défaut) ; fausses alarmes : Poisson (far_rate).
%
%   Champs du catalogue utilisés (sensor_catalog_lidar_rs / lidar_catalog_entry) :
%     az_lim, el_lim [rad] (repère capteur), res_az, res_el [rad], n_lines, range_max,
%     range10, range_min, rho (6 classes), sigma_r, sigma_ang, smoke, night, beam_div,
%     min_pts, max_rays_obj, far_rate
rs = ctx.rs; sp = ctx.sp; Rs = ctx.Rs; world = ctx.world; t = ctx.t;
G = grid_(c);
O = world.objects;

% ------------------------------------------------------------------ candidats
[Cc, ~, cls, ids] = world_closest_points(world, t, sp);
dist = sqrt(sum((Cc - sp).^2, 1));
Rcls = c.range(max(cls, 1)).*(cls > 0);
cand = find(dist <= Rcls & dist > c.range_min);
% tri rapide sur le champ : cône englobant de chaque obstacle (géométrie au temps t) vs fenêtre
% site x azimut du capteur
bc0 = zeros(3, numel(cand)); br0 = zeros(1, numel(cand));
for q = 1:numel(cand)
    [bc0(:, q), br0(q)] = bounding_(O(ids(cand(q))), t);
end
P = Rs.'*(bc0 - sp); d0 = max(sqrt(sum(P.^2, 1)), 1e-9);
ang = asin(min(1, br0./d0)); ang(d0 <= br0) = pi;
az0 = atan2(P(2, :), P(1, :)); el0 = atan2(P(3, :), hypot(P(1, :), P(2, :)));
vu = el0 + ang >= c.el_lim(1) & el0 - ang <= c.el_lim(2);
if c.az_lim(2) - c.az_lim(1) < 2*pi - 1e-6
    mil = mean(c.az_lim); dem = (c.az_lim(2) - c.az_lim(1))/2;
    vu = vu & abs(wrap_(az0 - mil)) <= dem + ang./max(cos(min(pi/2, abs(el0) + ang)), 0.05);
end
cand = cand(vu | ang >= pi/2);
nc = numel(cand);
geo = cell(1, nc); bc = zeros(3, nc); br = zeros(1, nc); bd = zeros(1, nc); Rl = zeros(1, nc);
for q = 1:nc
    j = cand(q);
    g = geometry_(O(ids(j)), t);
    fac = 1 - smoke_density(world, sp, Cc(:, j))*(1 - c.smoke);
    if world.night, fac = fac*c.night; end
    Rl(q) = Rcls(j)*fac;                              % portée maxi sur cet objet
    geo{q} = g; bc(:, q) = g.bc; br(q) = g.br; bd(q) = norm(g.bc - sp);
end
% cône englobant de chaque candidat (vu du capteur) : axe u, demi-angle a
u = (bc - sp)./max(bd, 1e-9);
a = asin(min(1, br./max(bd, 1e-9))); a(bd <= br) = pi;
zt_max = world.z0 + sum(max(world.hills(:, 3), 0));  % plus haut point possible du relief
kdiv = tan(c.beam_div/2);

% ------------------------------------------------------------------ rayons par objet
R_ = zeros(0, 1); AZ = zeros(0, 1); EL = zeros(0, 1); TR = zeros(0, 1); CL = zeros(0, 1); NH = zeros(0, 1);
for q = 1:nc
    j = cand(q); g = geo{q};
    if Rl(q) <= c.range_min, continue, end
    [ia, ie, w] = rays_for_(g, G, c, sp, Rs, Rl(q));
    if isempty(ia), continue, end
    ia = ia(:); ie = ie(:);
    azr = G.az0 + (ia - 1)*G.dA; elr = G.el0 + (ie - 1)*G.dE;
    Ds = [cos(elr).*cos(azr), cos(elr).*sin(azr), sin(elr)];
    Dw = Ds*Rs.';                                     % directions monde (N x 3)
    th = hit_(g, sp, Dw, kdiv);
    ok = isfinite(th) & th >= c.range_min & th <= Rl(q);
    if ~any(ok), continue, end
    Dw = Dw(ok, :); th = th(ok); azr = azr(ok); elr = elr(ok);
    % portée selon la réflectivité (et le remplissage du faisceau pour les objets fins)
    rho = c.rho(O(ids(j)).class)*ones(size(th));
    if c.beam_div > 0 && any(strcmp(g.type, {'seg', 'sphere'}))
        rho = rho.*min(1, 2*g.r./(th*c.beam_div)).^(1 + strcmp(g.type, 'sphere'));
    end
    rlim = min(c.range_max, c.range10*sqrt(rho/0.1))*(Rl(q)/Rcls(j));
    ok = th <= rlim;
    % masquage par les autres obstacles (cônes qui se recoupent)
    cosang = u(:, q).'*u;
    occ = setdiff(find(acos(min(1, max(-1, cosang))) <= a(q) + a + 1e-6 & bd - br < max(th)), q);
    for k = occ
        tk = hit_(geo{k}, sp, Dw(ok, :), kdiv);
        oki = find(ok); ok(oki(tk < th(oki))) = false;
    end
    % masquage par le relief
    if any(ok) && sp(3) + min(0, min(th(ok).*Dw(ok, 3))) < zt_max
        oki = find(ok); ok(oki(terrain_blocks_(world, sp, Dw(oki, :), th(oki)))) = false;
    end
    nh = nnz(ok)*w;
    if nh < c.min_pts, continue, end
    oki = find(ok);
    np = min(numel(oki), ctx.lidar_pts);
    sel = oki(round(linspace(1, numel(oki), np)));
    R_ = [R_; th(sel)]; AZ = [AZ; azr(sel)]; EL = [EL; elr(sel)]; %#ok<AGROW>
    TR = [TR; ids(j)*ones(np, 1)]; CL = [CL; O(ids(j)).class*ones(np, 1)]; NH = [NH; nh*ones(np, 1)]; %#ok<AGROW>
end

% ------------------------------------------------------------------ fausses alarmes
nfa = poissrnd_(c.far_rate*ctx.Tk, rs);
for q = 1:nfa
    R_(end+1, 1) = 5 + (0.8*c.range_max - 5)*rs.rand; %#ok<AGROW>
    AZ(end+1, 1) = c.az_lim(1) + diff(c.az_lim)*rs.rand; %#ok<AGROW>
    EL(end+1, 1) = c.el_lim(1) + diff(c.el_lim)*rs.rand; %#ok<AGROW>
    TR(end+1, 1) = 0; CL(end+1, 1) = 0; NH(end+1, 1) = 0; %#ok<AGROW>
end

% ------------------------------------------------------------------ mesures bruitées
n = numel(R_);
if n == 0
    M = struct('r', {}, 'az', {}, 'el', {}, 'sr', {}, 'sa', {}, 'se', {}, 'vr', {}, ...
        'truth', {}, 'class', {}, 'n_hits', {});
    return
end
sr = c.sigma_r(1); sa = c.sigma_ang(1); se = c.sigma_ang(2);
rm = max(R_ + sr*rs.randn(n, 1), 0.3);
azm = AZ + sa*rs.randn(n, 1); elm = EL + se*rs.randn(n, 1);
M = struct('r', num2cell(rm), 'az', num2cell(azm), 'el', num2cell(elm), 'sr', sr, 'sa', sa, 'se', se, ...
    'vr', NaN, 'truth', num2cell(TR), 'class', num2cell(CL), 'n_hits', num2cell(NH));
M = M(:).';
end

% =====================================================================================
function G = grid_(c)
% Grille de tir uniforme : colonne k -> azimut az0 + (k-1) dA ; ligne i -> site el0 + (i-1) dE
fov_h = c.az_lim(2) - c.az_lim(1);
G.full = fov_h >= 2*pi - 1e-6;
if G.full
    G.naz = max(1, round(2*pi/c.res_az)); G.dA = 2*pi/G.naz; G.az0 = -pi;
else
    G.dA = c.res_az; G.naz = floor(fov_h/c.res_az + 1e-9) + 1; G.az0 = c.az_lim(1);
end
G.el0 = c.el_lim(1);
if isfinite(c.n_lines) && c.n_lines >= 2
    G.nel = c.n_lines; G.dE = (c.el_lim(2) - c.el_lim(1))/(c.n_lines - 1);
else
    G.dE = c.res_el; G.nel = floor((c.el_lim(2) - c.el_lim(1))/c.res_el + 1e-9) + 1;
end
end

function [bc, br] = bounding_(o, t)
% Sphère englobante de l'obstacle à l'instant t
p = obstacle_state(o, t);
switch o.shape
    case 'cyl',    bc = p + [0; 0; o.h/2]; br = hypot(o.r, o.h/2);
    case 'seg',    bc = p + (o.p2 - o.p)/2; br = norm(o.p2 - o.p)/2 + o.r;
    case 'sphere', bc = p; br = o.r;
    case 'box',    bc = p; br = norm(o.p2);
end
end

function g = geometry_(o, t)
% Géométrie monde de l'obstacle à l'instant t + sphère englobante (bc, br)
p = obstacle_state(o, t);
g.type = o.shape; g.r = o.r;
switch o.shape
    case 'cyl'
        g.a = p; g.b = p + [0; 0; o.h];
        g.bc = p + [0; 0; o.h/2]; g.br = hypot(o.r, o.h/2);
    case 'seg'
        g.a = p; g.b = p + (o.p2 - o.p);
        g.bc = (g.a + g.b)/2; g.br = norm(g.b - g.a)/2 + o.r;
    case 'sphere'
        g.bc = p; g.br = o.r;
    case 'box'
        g.lo = p - o.p2; g.hi = p + o.p2;
        g.bc = p; g.br = norm(o.p2);
end
end

% -------------------------------------------------------------------------------------
function [ia, ie, w] = rays_for_(g, G, c, sp, Rs, Rlim)
% Indices (colonne, ligne) des rayons de la grille à tester contre l'obstacle g, et poids w
% (1 rayon sur k en colonne et en ligne quand la fenêtre dépasse c.max_rays_obj : w = k^2)
ia = zeros(0, 1); ie = zeros(0, 1); w = 1; sub = [];
step = max(G.dA, G.dE);
switch g.type
    case 'sphere'
        P = Rs.'*(g.bc - sp); d = norm(P);
        if d <= g.r, return, end
        ang = asin(min(1, (g.r + d*tan(c.beam_div/2))/d)) + step;
        [az, el] = azel_(P);
        win = [az - ang/cosc_(el, ang), az + ang/cosc_(el, ang), el - ang, el + ang];
    case 'box'
        if all(sp >= g.lo & sp <= g.hi), return, end   % capteur dans la boîte
        X = [g.lo(1) g.hi(1)]; Y = [g.lo(2) g.hi(2)]; Z = [g.lo(3) g.hi(3)];
        [xx, yy, zz] = ndgrid(X, Y, Z);
        P = Rs.'*([xx(:) yy(:) zz(:)].' - sp);
        [az, el] = azel_(P); az0 = azel_(Rs.'*(g.bc - sp));
        daz = wrap_(az - az0);
        e1 = min(el) - step; e2 = max(el) + step; cz = cosc_(max(abs([e1 e2])), 0);
        win = [az0 + min(daz) - step/cz, az0 + max(daz) + step/cz, e1, e2];
    otherwise                                          % 'cyl', 'seg'
        A = Rs.'*(g.a - sp); B = Rs.'*(g.b - sp);
        [s1, s2] = clip_(A, B, Rlim + g.r);
        if s1 > s2, return, end
        A2 = A + s1*(B - A); B2 = A + s2*(B - A);
        if strcmp(g.type, 'seg') && g.r <= 0.1
            [ia, ie] = thin_wire_(G, c, A2, B2, g.r);
            if ~isempty(ia) || span_cols_(G, A2, B2) >= 3, return, end
        end
        [win, sub] = axis_windows_(c, A2, B2, g.r, step);
        if strcmp(g.type, 'cyl'), sub = []; end         % cylindre vertical : un seul rectangle
end
% pas de sous-échantillonnage d'après le rectangle englobant
K = cols_(G, win(1) - (~G.full)*2*pi*round(mean(win(1:2))/(2*pi)), win(2) - (~G.full)*2*pi*round(mean(win(1:2))/(2*pi)));
I = rows_(G, win(3), win(4));
k = max(1, ceil(sqrt(numel(K)*numel(I)/c.max_rays_obj)));
w = k^2;
if isempty(sub)
    [ia, ie] = window_(G, win, k);
    return
end
IA = cell(1, size(sub, 1)); IE = IA;
for q = 1:size(sub, 1), [IA{q}, IE{q}] = window_(G, sub(q, :), k); end
ia = vertcat(IA{:}); ie = vertcat(IE{:});
if isempty(ia), return, end
lin = unique((ie - 1)*G.naz + ia);
ia = mod(lin - 1, G.naz) + 1; ie = floor((lin - 1)/G.naz) + 1;
end

function [win, sub] = axis_windows_(c, A, B, r, step)
% Rectangles angulaires le long de l'axe A -> B (sous-segments de 1° au plus) et leur union
L = norm(B - A);
dmin = max(dist_seg_(A, B), 1e-3);
ns = min(400, max(2, ceil(rad2deg(L/dmin)) + 1));
s = linspace(0, 1, ns);
P = A + (B - A).*s;
[az, el] = azel_(P);
d = sqrt(sum(P.^2, 1));
az = az(1) + [0, cumsum(wrap_(diff(az)))];       % azimut continu le long de l'axe
dk = max(min(d(1:end-1), d(2:end)), 1e-3);
pad = asin(min(1, (r + dk*tan(c.beam_div/2))./dk)) + step;
e1 = min(el(1:end-1), el(2:end)) - pad; e2 = max(el(1:end-1), el(2:end)) + pad;
cz = max(cos(min(pi/2, max(abs(e1), abs(e2)))), 0.05);
a1 = min(az(1:end-1), az(2:end)) - pad./cz; a2 = max(az(1:end-1), az(2:end)) + pad./cz;
sub = [a1(:), a2(:), e1(:), e2(:)];
win = [min(a1), max(a2), min(e1), max(e2)];
end

function [ia, ie] = thin_wire_(G, c, A, B, r)
% Fil fin : pour chaque colonne de la grille, le point du fil à cet azimut, puis les lignes
% voisines seulement (calcul exact, sans sous-échantillonnage)
ia = zeros(0, 1); ie = zeros(0, 1);
[azA, ~] = azel_(A); [azB, ~] = azel_(B);
a1 = azA; a2 = azA + wrap_(azB - azA);
if a2 < a1, [a1, a2] = deal(a2, a1); end
K = cols_(G, a1, a2);
if isempty(K), return, end
azk = G.az0 + (K - 1)*G.dA;
D = B - A;
num = -(A(2)*cos(azk) - A(1)*sin(azk));
den = D(2)*cos(azk) - D(1)*sin(azk);
s = num./den;
P = A + D.*s.';                                   % 3 x nK
fwd = P(1, :).*cos(azk.') + P(2, :).*sin(azk.') > 0;
ok = abs(den.') > 1e-12 & s.' >= 0 & s.' <= 1 & fwd;
if ~any(ok), return, end
K = K(ok); P = P(:, ok);
d = sqrt(sum(P.^2, 1)); el = atan2(P(3, :), hypot(P(1, :), P(2, :)));
pad = asin(min(1, (r + d*tan(c.beam_div/2))./d));
slope = [diff(el), 0]/G.dA; slope = max(abs(slope), abs([0, diff(el)]/G.dA));
pad = pad.*sqrt(1 + slope.^2) + 0.51*G.dE;       % lignes qui encadrent le fil
i1 = max(1, ceil((el - pad - G.el0)/G.dE) + 1); i2 = min(G.nel, floor((el + pad - G.el0)/G.dE) + 1);
n = max(i2 - i1 + 1, 0);
if sum(n) == 0, return, end
ia = repelem(K(:), n(:)); ia = ia(:);              % (repelem d'un scalaire rend une ligne)
ie = zeros(sum(n), 1); q = 0;
for k = find(n)
    ie(q + (1:n(k))) = (i1(k):i2(k)).'; q = q + n(k);
end
end

function n = span_cols_(G, A, B)
[azA, ~] = azel_(A); [azB, ~] = azel_(B);
n = abs(wrap_(azB - azA))/G.dA;
end

function K = cols_(G, a1, a2)
% Colonnes dont l'azimut est dans [a1, a2] (a1 <= a2, angles continus)
k1 = ceil((a1 - G.az0)/G.dA - 1e-9) + 1; k2 = floor((a2 - G.az0)/G.dA + 1e-9) + 1;
if G.full
    if k2 - k1 + 1 >= G.naz, K = (1:G.naz).'; return, end
    K = mod((k1:k2).' - 1, G.naz) + 1;
else
    K = (max(1, k1):min(G.naz, k2)).';
end
end

function I = rows_(G, e1, e2)
% Lignes dont le site est dans [e1, e2]
i1 = max(1, ceil((e1 - G.el0)/G.dE - 1e-9) + 1); i2 = min(G.nel, floor((e2 - G.el0)/G.dE + 1e-9) + 1);
I = (i1:i2).';
end

function [ia, ie] = window_(G, win, k)
% Rayons de la grille dans le rectangle angulaire win = [a1 a2 e1 e2] (1 colonne / ligne sur k)
a1 = win(1); a2 = win(2);
I = rows_(G, win(3), win(4));
if isempty(I) || a2 < a1, ia = zeros(0, 1); ie = zeros(0, 1); return, end
if ~G.full                                        % ramène la fenêtre dans [-pi, pi]
    s = 2*pi*round(((a1 + a2)/2)/(2*pi)); a1 = a1 - s; a2 = a2 - s;
end
K = cols_(G, a1, a2);
if k > 1, K = K(mod(K, k) == 0); I = I(mod(I, k) == 0); end
[KK, II] = ndgrid(K, I);
ia = KK(:); ie = II(:);
end

% -------------------------------------------------------------------------------------
function th = hit_(g, o, D, kdiv)
% Distance du premier impact de chaque rayon (lignes de D, origine o) sur l'obstacle g
switch g.type
    case 'cyl',    th = hit_vcyl_(o, D, g.a, g.r, g.b(3) - g.a(3));
    case 'seg',    th = hit_tube_(o, D, g.a, g.b, g.r, kdiv);
    case 'sphere', th = hit_sphere_(o, D, g.bc, g.r, kdiv);
    case 'box',    th = hit_box_(o, D, g.lo, g.hi);
end
end

function th = hit_vcyl_(o, D, p, r, h)
% Cylindre vertical plein (faces latérale et supérieure / inférieure)
th = inf(size(D, 1), 1);
w = o(1:2) - p(1:2);
A = D(:, 1).^2 + D(:, 2).^2; B = 2*(D(:, 1)*w(1) + D(:, 2)*w(2)); C = w.'*w - r^2;
disc = B.^2 - 4*A.*C;
t1 = (-B - sqrt(max(disc, 0)))./(2*max(A, 1e-12));
z1 = o(3) + t1.*D(:, 3);
ok = disc >= 0 & A > 1e-12 & t1 > 0 & z1 >= p(3) & z1 <= p(3) + h & C > 0;
th(ok) = t1(ok);
for zc = [p(3) + h, p(3)]                         % disques supérieur et inférieur
    tc = (zc - o(3))./D(:, 3);
    xc = o(1) + tc.*D(:, 1) - p(1); yc = o(2) + tc.*D(:, 2) - p(2);
    okc = tc > 0 & xc.^2 + yc.^2 <= r^2 & tc < th;
    th(okc) = tc(okc);
end
end

function th = hit_tube_(o, D, a, b, r, kdiv)
% Tube de rayon r autour du segment a -> b (rayon élargi par la divergence du faisceau)
th = inf(size(D, 1), 1);
ax = b - a; L = norm(ax); uu = ax/max(L, 1e-12);
w = o - a; wu = w.'*uu; wp = w - wu*uu;
du = D*uu; Dp = D - du.*uu.';
A = sum(Dp.^2, 2); B = 2*(Dp*wp);
reff = r;
if kdiv > 0, reff = r + kdiv*max(-B./(2*max(A, 1e-12)), 0); end
disc = B.^2 - 4*A.*(wp.'*wp - reff.^2);
t1 = (-B - sqrt(max(disc, 0)))./(2*max(A, 1e-12));
s = wu + t1.*du;
ok = disc >= 0 & A > 1e-12 & t1 > 0 & s >= 0 & s <= L;
th(ok) = t1(ok);
end

function th = hit_sphere_(o, D, c, r, kdiv)
th = inf(size(D, 1), 1);
w = o - c;
reff = r + kdiv*norm(w);
B = 2*(D*w); C = w.'*w - reff^2;
disc = B.^2 - 4*C;
t1 = (-B - sqrt(max(disc, 0)))/2;
ok = disc >= 0 & t1 > 0;
th(ok) = t1(ok);
end

function th = hit_box_(o, D, lo, hi)
iv = 1./D;
t1 = (lo.' - o.').*iv; t2 = (hi.' - o.').*iv;
tmin = max(min(t1, t2), [], 2); tmax = min(max(t1, t2), [], 2);
th = inf(size(D, 1), 1);
ok = tmax >= tmin & tmin > 0;
th(ok) = tmin(ok);
end

function b = terrain_blocks_(world, o, D, th)
% Le relief coupe-t-il le trajet capteur -> impact ? (échantillonnage tous les ~5 m, 12 max)
ns = min(12, max(4, ceil(max(th)/5)));
f = (1:ns)/(ns + 1);
X = o(1) + D(:, 1).*th.*f; Y = o(2) + D(:, 2).*th.*f; Z = o(3) + D(:, 3).*th.*f;
b = any(Z < terrain_height(X, Y, world) - 0.5, 2);
end

% -------------------------------------------------------------------------------------
function [az, el] = azel_(P)
az = atan2(P(2, :), P(1, :)); el = atan2(P(3, :), hypot(P(1, :), P(2, :)));
end

function a = wrap_(a)
a = mod(a + pi, 2*pi) - pi;
end

function cz = cosc_(el, ang)
% cos du site le plus haut de la fenêtre (élargit l'azimut près du zénith ; 0,05 mini)
cz = max(cos(min(pi/2, abs(el) + ang)), 0.05);
end

function [s1, s2] = clip_(A, B, R)
% Partie du segment A -> B (paramètre s dans [0, 1]) à moins de R de l'origine
D = B - A; a = D.'*D; b = 2*(A.'*D); cc = A.'*A - R^2;
if a < 1e-12
    if cc <= 0, s1 = 0; s2 = 1; else, s1 = 1; s2 = 0; end
    return
end
disc = b^2 - 4*a*cc;
if disc < 0, s1 = 1; s2 = 0; return, end
s1 = max(0, (-b - sqrt(disc))/(2*a)); s2 = min(1, (-b + sqrt(disc))/(2*a));
end

function d = dist_seg_(A, B)
D = B - A; s = max(0, min(1, -(A.'*D)/max(D.'*D, 1e-12)));
d = norm(A + s*D);
end

function k = poissrnd_(lambda, rs)
L = exp(-lambda); k = 0; p = rs.rand;
while p > L, k = k + 1; p = p*rs.rand; end
end

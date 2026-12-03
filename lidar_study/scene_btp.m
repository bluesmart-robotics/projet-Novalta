function scene = scene_btp(graine)
%SCENE_BTP  Chantier BTP : grue à tour, câble de levage, ligne électrique, bâtiment en
%construction avec échafaudage (scène drone).
%
%   scene = scene_btp()   ou   scene = scene_btp(graine)
%
%   Repère monde : x = sens de vol, y à gauche, z vers le haut, sol en z = 0.
%   - Ligne HTA traversant l'axe de vol vers x ≈ 31 m : 3 conducteurs Ø 25 mm à ~16 m
%     à mi-portée + câble de garde Ø 16 mm à ~17,7 m (presque à l'altitude de vol).
%   - Grue à tour en treillis (mât 42 m en x = 60 m, flèche de 50 m au-dessus de l'axe),
%     câble de levage Ø 16 mm descendant à 1 m de l'axe de vol, élingues et colis.
%   - Bâtiment R+4 en construction (planchers, poteaux, noyau, fers en attente) et
%     échafaudage tubulaire Ø 48 mm sur la façade face au drone.
%   - Mâts d'éclairage, conteneurs, pelle, tas de matériaux, rangée d'arbres au fond.
%   Altitude conseillée de la charge : 18 m.

if nargin < 1, graine = 11; end
rs = RandStream('mt19937ar', 'Seed', graine);
TRONC = 2; FEUIL = 3; CABLE = 5; BETON = 6; GRUE = 7; ECHAF = 8; ENGIN = 9; POTEAU = 10;

B = zeros(0, 6);  Bc = zeros(0, 1);
Cy = zeros(0, 7); Cc = zeros(0, 1);
E = zeros(0, 6);  Ec = zeros(0, 1);

% ---------------------------------------------------------------- Ligne électrique
pA = [28 -50];  pB = [34 50];  hP = 19;
u = (pB - pA) / norm(pB - pA);
perp = [-u(2) u(1)];
for q = {pA, pB}
    qq = q{1};
    cyl([qq 0], [qq hP + 1.5], 0.2, POTEAU);
    cyl([qq - 1.4 * perp, hP], [qq + 1.4 * perp, hP], 0.07, POTEAU);
end
for off = [-1.2 0 1.2]
    caten([pA + off * perp, hP - 0.1], [pB + off * perp, hP - 0.1], 2.8, 20, 0.0125);
end
caten([pA hP + 1.5], [pB hP + 1.5], 2.8, 20, 0.008);      % câble de garde

% ---------------------------------------------------------------- Grue à tour
xc = 60;  yc = -14;  hm = 42;  a = 0.8;  pasT = 2.5;
coins = [xc - a yc - a; xc + a yc - a; xc + a yc + a; xc - a yc + a];
for i = 1:4
    cyl([coins(i, :) 0], [coins(i, :) hm], 0.08, GRUE);
end
for i = 1:4
    c1 = coins(i, :);  c2 = coins(mod(i, 4) + 1, :);  sens = 1;
    for z0 = 0:pasT:hm - pasT
        if sens > 0
            cyl([c1 z0], [c2 z0 + pasT], 0.04, GRUE);
        else
            cyl([c2 z0], [c1 z0 + pasT], 0.04, GRUE);
        end
        sens = -sens;
    end
end
y0 = yc;  y1 = yc + 50;  zh = hm + 1.6;                        % flèche le long de y
cyl([xc - 0.6 y0 hm], [xc - 0.6 y1 hm], 0.07, GRUE);
cyl([xc + 0.6 y0 hm], [xc + 0.6 y1 hm], 0.07, GRUE);
cyl([xc y0 zh], [xc y1 zh], 0.07, GRUE);
for yy = y0:pasT:y1 - pasT
    for dx = [-0.6 0.6]
        cyl([xc + dx yy hm], [xc yy + pasT / 2 zh], 0.035, GRUE);
        cyl([xc yy + pasT / 2 zh], [xc + dx yy + pasT hm], 0.035, GRUE);
    end
    cyl([xc - 0.6 yy hm], [xc + 0.6 yy hm], 0.03, GRUE);
end
boite([xc - 0.8 xc + 0.8 yc - 16 yc - 0.8 hm hm + 0.5], GRUE);    % contre-flèche
boite([xc - 1.2 xc + 1.2 yc - 16 yc - 13 hm - 2.5 hm], BETON);    % lest
boite([xc + 0.8 xc + 2.6 yc - 1 yc + 1 hm - 3 hm - 0.5], GRUE);   % cabine
cyl([xc yc hm], [xc yc hm + 8], 0.1, GRUE);                        % porte-flèche
cyl([xc yc hm + 8], [xc yc + 32 zh], 0.04, GRUE);                 % tirants
cyl([xc yc hm + 8], [xc yc - 15 hm + 0.5], 0.04, GRUE);
yt = 1;  zc = 11;                                                  % chariot à 1 m de l'axe
boite([xc - 0.7 xc + 0.7 yt - 0.7 yt + 0.7 hm - 0.6 hm], GRUE);
cyl([xc - 0.15 yt hm - 0.6], [xc - 0.15 yt zc], 0.008, CABLE);    % câble de levage (2 brins)
cyl([xc + 0.15 yt hm - 0.6], [xc + 0.15 yt zc], 0.008, CABLE);
boite([xc - 0.3 xc + 0.3 yt - 0.3 yt + 0.3 zc - 0.8 zc], GRUE);  % moufle / crochet
coinsC = [xc - 1.5 yt - 1.2; xc + 1.5 yt - 1.2; xc + 1.5 yt + 1.2; xc - 1.5 yt + 1.2];
for i = 1:4
    cyl([xc yt zc - 0.8], [coinsC(i, :) zc - 3], 0.008, CABLE); % élingues
end
boite([xc - 1.5 xc + 1.5 yt - 1.2 yt + 1.2 zc - 4 zc - 3], ENGIN); % colis levé

% ---------------------------------------------------------------- Bâtiment en construction
xb = [82 102];  yb = [6 24];  niv = 0:3.2:12.8;
for z = niv
    if z < 12.8
        boite([xb yb z z + 0.25], BETON);
    else
        boite([xb(1) 92 yb z z + 0.25], BETON);                    % dernier plancher partiel
    end
end
xp = [82.2 87 92 97 101.6];  yp = [6.2 12 18 23.6];
for k = 1:numel(niv) - 1
    for ix = xp
        for iy = yp
            boite([ix - 0.2 ix + 0.2 iy - 0.2 iy + 0.2 niv(k) + 0.25 niv(k + 1)], BETON);
        end
    end
end
boite([95 99 18 22 0 16.5], BETON);                                % noyau
for ix = xp(xp <= 92)                                              % fers en attente
    for iy = yp
        for dx = [-0.12 0.12]
            for dy = [-0.12 0.12]
                cyl([ix + dx iy + dy 13.05], [ix + dx iy + dy 14.3], 0.008, ECHAF);
            end
        end
    end
end

% ---------------------------------------------------------------- Échafaudage (façade x = 82)
ys = linspace(6, 24, 8);  xe = [80.6 81.6];  ztop = 16;
for xx = xe
    for yy = ys
        cyl([xx yy 0], [xx yy ztop], 0.024, ECHAF);
    end
end
for zz = 2:2:ztop
    for xx = xe
        cyl([xx 6 zz], [xx 24 zz], 0.024, ECHAF);
    end
    for yy = ys
        cyl([80.6 yy zz], [81.6 yy zz], 0.024, ECHAF);
    end
    if mod(zz, 4) == 0
        boite([80.6 81.6 6 24 zz zz + 0.05], ECHAF);
    end
end
for k = 1:2:numel(ys) - 1
    cyl([80.6 ys(k) 0], [80.6 ys(k + 1) ztop], 0.024, ECHAF);
end

% ---------------------------------------------------------------- Équipements de chantier
mats = [15 25; 70 -40; 115 32];
for i = 1:size(mats, 1)
    cyl([mats(i, :) 0], [mats(i, :) 14], 0.12, POTEAU);
    boite([mats(i, 1) - 0.5 mats(i, 1) + 0.5 mats(i, 2) - 0.3 mats(i, 2) + 0.3 14 14.6], POTEAU);
end
boite([18 24.06 -22 -19.56 0 2.59], ENGIN);                       % conteneurs
boite([18 24.06 -22 -19.56 2.59 5.18], ENGIN);
boite([18 24.06 -19.4 -16.96 0 2.59], ENGIN);
boite([-15 -9 10 13 0 2.8], ENGIN);                                % base vie
boite([43 47 12.5 13.2 0 1], ENGIN);                               % pelle
boite([43 47 14.8 15.5 0 1], ENGIN);
boite([43.5 46.5 12.75 15.25 1 2.6], ENGIN);
cyl([46.5 14 2.3], [50 14 5.2], 0.25, ENGIN);
cyl([50 14 5.2], [52.2 14 1.6], 0.18, ENGIN);
ell([36 -26 0 4 3 2.4], ENGIN);                                    % tas de matériaux
ell([42 -31 0 3 2.5 1.8], ENGIN);
for yy = -45:9:45                                                  % arbres en fond de chantier
    xt = 122 + 4 * rand(rs);  h = 12 + 6 * rand(rs);
    cyl([xt yy 0], [xt yy 0.7 * h], 0.2, TRONC);
    ell([xt yy 0.72 * h 3 3 0.28 * h], FEUIL);
end

% ---------------------------------------------------------------- Assemblage
scene.nom = 'Chantier BTP';
scene.sol = 0;
scene.sol_classe = 1;
scene.boites = B;        scene.boites_classe = Bc;
scene.cylindres = Cy;    scene.cylindres_classe = Cc;
scene.ellipsoides = E;   scene.ellipsoides_classe = Ec;
scene.classes = classes_scene();
scene.limites = [-25 135 -50 50 0 52];
scene.altitude = 18;

    % ---- ajout de primitives (fonctions imbriquées)
    function cyl(q0, q1, r, c)
        Cy(end + 1, :) = [q0 q1 r];
        Cc(end + 1, 1) = c;
    end
    function boite(b, c)
        B(end + 1, :) = b;
        Bc(end + 1, 1) = c;
    end
    function ell(e, c)
        E(end + 1, :) = e;
        Ec(end + 1, 1) = c;
    end
    function caten(q0, q1, fleche, nseg, r)
        sc = linspace(0, 1, nseg + 1).';
        Pts = q0 + sc .* (q1 - q0);
        Pts(:, 3) = Pts(:, 3) - fleche * 4 * sc .* (1 - sc);
        Cy = [Cy; Pts(1:end - 1, :) Pts(2:end, :) r + zeros(nseg, 1)];
        Cc = [Cc; CABLE + zeros(nseg, 1)];
    end
end

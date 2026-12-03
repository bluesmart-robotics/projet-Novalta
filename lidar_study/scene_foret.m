function scene = scene_foret(graine)
%SCENE_FORET  Forêt mixte avec clairière, arbre mort et ligne électrique (scène drone).
%
%   scene = scene_foret()   ou   scene = scene_foret(graine)
%
%   Repère monde : x = sens de vol, y à gauche, z vers le haut, sol en z = 0.
%   - ~300 arbres (60 % feuillus, 40 % résineux) de 12 à 24 m, sur une grille perturbée
%     de 6,5 m, avec branches basses ; deux émergents de 28 et 30 m.
%   - Arbre mort de 26 m, branches nues, juste dans l'axe de vol (x ≈ 38 m).
%   - Clairière de 20 m de rayon centrée en x ≈ 78 m, avec buissons.
%   - Ligne moyenne tension : 3 conducteurs Ø 25 mm, poteaux de 12 m, flèche 1,8 m,
%     qui traverse la clairière en biais.
%   Altitude conseillée de la charge : 22 m (au ras des houppiers).

if nargin < 1, graine = 7; end
rs = RandStream('mt19937ar', 'Seed', graine);
TRONC = 2; FEUIL = 3; BRANCHE = 4; CABLE = 5; POTEAU = 10;

B = zeros(0, 6);  Bc = zeros(0, 1);
Cy = zeros(0, 7); Cc = zeros(0, 1);
E = zeros(0, 6);  Ec = zeros(0, 1);

% ---------------------------------------------------------------- Arbres
pA = [58 -48];  pB = [92 48];             % ligne électrique
[gx, gy] = meshgrid(-22:6.5:135, -46:6.5:46);
x = gx(:) + (rand(rs, numel(gx), 1) - 0.5) * 4.5;
y = gy(:) + (rand(rs, numel(gy), 1) - 0.5) * 4.5;
garder = hypot(x - 78, y - 2) > 20 & dist_segment([x y], pA, pB) > 5 & ...
         hypot(x - 38, y - 1.5) > 4 & hypot(x, y) > 6;
x = x(garder);  y = y(garder);
H = 12 + 12 * rand(rs, numel(x), 1);
resineux = rand(rs, numel(x), 1) < 0.4;
x = [x; 55; 104];  y = [y; -5; -14];  H = [H; 30; 28];  resineux = [resineux; false; true];

for i = 1:numel(x)
    if resineux(i)
        cyl([x(i) y(i) 0], [x(i) y(i) 0.95 * H(i)], 0.10 + 0.12 * rand(rs), TRONC);
        f = 0.8 + 0.4 * rand(rs);
        niv = [0.42 0.62 0.82];  ray = [2.6 1.8 1.0] * f;  hc = [0.17 0.14 0.12];
        for n = 1:3
            ell([x(i) y(i) niv(n) * H(i) ray(n) ray(n) hc(n) * H(i)], FEUIL);
        end
    else
        cyl([x(i) y(i) 0], [x(i) y(i) 0.7 * H(i)], 0.12 + 0.18 * rand(rs), TRONC);
        a = 2 + 2 * rand(rs);
        ell([x(i) y(i) 0.72 * H(i) a a * (0.85 + 0.3 * rand(rs)) 0.28 * H(i)], FEUIL);
        for n = 1:3
            z0 = (0.45 + 0.15 * rand(rs)) * H(i);
            az = 360 * rand(rs);  ph = 25 + 20 * rand(rs);  lb = 2 + 1.5 * rand(rs);
            q1 = [x(i) + lb * cosd(ph) * cosd(az), y(i) + lb * cosd(ph) * sind(az), z0 + lb * sind(ph)];
            cyl([x(i) y(i) z0], q1, 0.04 + 0.04 * rand(rs), BRANCHE);
        end
    end
end

% ---------------------------------------------------------------- Arbre mort dans l'axe
xs = 38;  ys = 1.5;
cyl([xs ys 0], [xs ys 26], 0.28, TRONC);
azb = [20 95 160 230 300 340];  zb = [11 13.5 16 18 20.5 23];
for n = 1:numel(azb)
    lb = 2 + 2 * rand(rs);  ph = 15 + 30 * rand(rs);
    q1 = [xs + lb * cosd(ph) * cosd(azb(n)), ys + lb * cosd(ph) * sind(azb(n)), zb(n) + lb * sind(ph)];
    cyl([xs ys zb(n)], q1, 0.06 + 0.04 * rand(rs), BRANCHE);
end

% ---------------------------------------------------------------- Buissons de la clairière
for n = 1:12
    az = 360 * rand(rs);  rr = 18 * sqrt(rand(rs));
    xb = 78 + rr * cosd(az);  yb = 2 + rr * sind(az);
    if dist_segment([xb yb], pA, pB) < 4, continue; end
    a = 1 + rand(rs);  c = 0.8 + 0.5 * rand(rs);
    ell([xb yb 0.6 * c a a c], FEUIL);
end

% ---------------------------------------------------------------- Ligne électrique
hP = 12;
u = (pB - pA) / norm(pB - pA);
perp = [-u(2) u(1)];
for q = {pA, pB}
    qq = q{1};
    cyl([qq 0], [qq hP], 0.15, POTEAU);
    cyl([qq - 1.1 * perp, hP - 0.3], [qq + 1.1 * perp, hP - 0.3], 0.06, POTEAU);
end
for off = [-0.9 0 0.9]
    caten([pA + off * perp, hP - 0.2], [pB + off * perp, hP - 0.2], 1.8, 16, 0.0125);
end

% ---------------------------------------------------------------- Assemblage
scene.nom = 'Forêt';
scene.sol = 0;
scene.sol_classe = 1;
scene.boites = B;        scene.boites_classe = Bc;
scene.cylindres = Cy;    scene.cylindres_classe = Cc;
scene.ellipsoides = E;   scene.ellipsoides_classe = Ec;
scene.classes = classes_scene();
scene.limites = [-25 135 -48 48 0 32];
scene.altitude = 22;

    % ---- ajout de primitives (fonctions imbriquées)
    function cyl(q0, q1, r, c)
        Cy(end + 1, :) = [q0 q1 r];
        Cc(end + 1, 1) = c;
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

function dd = dist_segment(P, a, b)
ab = b - a;
t = min(max(((P - a) * ab.') / (ab * ab.'), 0), 1);
dd = sqrt(sum((P - (a + t .* ab)).^2, 2));
end

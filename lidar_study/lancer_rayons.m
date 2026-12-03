function [t, objet, classe] = lancer_rayons(o, d, scene, divergence)
%LANCER_RAYONS  Premier impact de chaque rayon dans une scène de primitives simples.
%
%   [t, objet, classe] = lancer_rayons(o, d, scene)
%   [t, objet, classe] = lancer_rayons(o, d, scene, divergence)
%
%   o          : origine 1x3 (m), repère monde (x avant, y gauche, z haut)
%   d          : M x 3 directions unitaires (repère monde)
%   divergence : divergence totale du faisceau (rad, défaut 0). Élargit les
%                objets fins (câbles) de distance × tan(divergence/2).
%   scene      : champs optionnels
%       .sol          hauteur du sol horizontal (m)              .sol_classe
%       .boites       N x 6 [xmin xmax ymin ymax zmin zmax]       .boites_classe
%       .cylindres    N x 7 [x0 y0 z0 x1 y1 z1 rayon] (segments)  .cylindres_classe
%       .ellipsoides  N x 6 [xc yc zc a b c] (axes alignés)       .ellipsoides_classe
%       .classes      structure de classes_scene() : .opacite < 1 = objet
%                     semi-transparent (feuillage), tiré au hasard par rayon
%
%   t      : distance du premier impact (Inf si aucun)
%   objet  : 0 = sol, k = k-ième primitive dans l'ordre [boîtes ; cylindres ;
%            ellipsoïdes], NaN = aucun impact
%   classe : numéro de classe de l'objet touché (0 si non renseigné, NaN si rien)
%
%   Les rayons sont rangés par cases de 1° (azimut × élévation) : chaque
%   primitive n'est testée que contre les rayons de son cône englobant, ce qui
%   permet des scènes de plusieurs milliers d'objets avec des millions de rayons.

if nargin < 4 || isempty(divergence)
    divergence = 0;
end
kdiv = tan(divergence / 2);
o = o(:).';
M = size(d, 1);
t = inf(M, 1);
objet = nan(M, 1);
classe = nan(M, 1);

% ------------------------------------------------------------------ Sol
if isfield(scene, 'sol') && ~isempty(scene.sol)
    tz = (scene.sol - o(3)) ./ d(:, 3);
    ok = d(:, 3) < 0 & tz > 0;
    t(ok) = tz(ok);
    objet(ok) = 0;
    classe(ok) = champ(scene, 'sol_classe', 0);
end

% ------------------------------------------------------------------ Primitives
[B, Bc] = lire(scene, 'boites', 6);
[Cy, Cc] = lire(scene, 'cylindres', 7);
[E, Ec] = lire(scene, 'ellipsoides', 6);
nB = size(B, 1);
nC = size(Cy, 1);
nE = size(E, 1);
if nB + nC + nE == 0
    return
end
opac = [];
if isfield(scene, 'classes') && ~isempty(scene.classes)
    opac = [scene.classes.opacite];
end

% Sphères englobantes
centres = [(B(:, [1 3 5]) + B(:, [2 4 6])) / 2; ...
           (Cy(:, 1:3) + Cy(:, 4:6)) / 2; ...
           E(:, 1:3)];
rayons  = [sqrt(sum((B(:, [2 4 6]) - B(:, [1 3 5])).^2, 2)) / 2; ...
           sqrt(sum((Cy(:, 4:6) - Cy(:, 1:3)).^2, 2)) / 2 + Cy(:, 7); ...
           max(E(:, 4:6), [], 2)];

% Index des rayons par case angulaire (monde)
pas = 1;
nA = 360 / pas;
nEl = 180 / pas;
azw = atan2d(d(:, 2), d(:, 1));
elw = asind(min(max(d(:, 3), -1), 1));
ia = min(max(floor((azw + 180) / pas) + 1, 1), nA);
ie = min(max(floor((elw + 90) / pas) + 1, 1), nEl);
[cases, ordre] = sort(ia + (ie - 1) * nA);
debut = [0; cumsum(accumarray(cases, 1, [nA * nEl 1]))];

for p = 1:(nB + nC + nE)
    v = centres(p, :) - o;
    dist = norm(v);
    rb = rayons(p) + kdiv * (dist + rayons(p)) + 1e-6;
    if dist <= rb
        idx = (1:M).';
    else
        idx = candidats(v, dist, rb);
    end
    if isempty(idx)
        continue
    end
    D = d(idx, :);
    if p <= nB
        cls = Bc(p);
        [th, ok] = inter_boite(o, D, B(p, :));
    elseif p <= nB + nC
        q = p - nB;
        cls = Cc(q);
        [th, ok] = inter_cylindre(o, D, Cy(q, :), kdiv);
    else
        q = p - nB - nC;
        cls = Ec(q);
        [th, ok] = inter_ellipsoide(o, D, E(q, :));
    end
    ok = ok & th < t(idx);
    if cls >= 1 && cls <= numel(opac) && opac(cls) < 1
        ok = ok & rand(numel(idx), 1) < opac(cls);
    end
    if any(ok)
        j = idx(ok);
        t(j) = th(ok);
        objet(j) = p;
        classe(j) = cls;
    end
end

    % ---- rayons candidats pour un cône englobant (fonction imbriquée)
    function idx = candidats(v, dist, rb)
        ang = asind(min(rb / dist, 1));
        elc = asind(v(3) / dist);
        azc = atan2d(v(2), v(1));
        je1 = min(max(floor((elc - ang + 90) / pas) + 1, 1), nEl);
        je2 = min(max(floor((elc + ang + 90) / pas) + 1, 1), nEl);
        if abs(elc) + ang >= 89.5
            plages = [1 nA];
        else
            daz = asind(min(1, sind(ang) / cosd(elc)));
            plages = plages_az(azc - daz, azc + daz);
        end
        morceaux = cell(1, (je2 - je1 + 1) * size(plages, 1));
        n = 0;
        for je = je1:je2
            for r = 1:size(plages, 1)
                b1 = plages(r, 1) + (je - 1) * nA;
                b2 = plages(r, 2) + (je - 1) * nA;
                i1 = debut(b1) + 1;
                i2 = debut(b2 + 1);
                if i2 >= i1
                    n = n + 1;
                    morceaux{n} = ordre(i1:i2);
                end
            end
        end
        if n == 0
            idx = zeros(0, 1);
        else
            idx = vertcat(morceaux{1:n});
        end
    end

    function pl = plages_az(a1, a2)
        if a1 < -180
            pl = [case_az(a1 + 360) nA; 1 case_az(a2)];
        elseif a2 >= 180
            pl = [case_az(a1) nA; 1 case_az(a2 - 360)];
        else
            pl = [case_az(a1) case_az(a2)];
        end
    end

    function b = case_az(a)
        b = min(max(floor((a + 180) / pas) + 1, 1), nA);
    end
end

% ======================================================================
function [th, ok] = inter_boite(o, D, Bx)
inv = 1 ./ D;
t1 = (Bx([1 3 5]) - o) .* inv;
t2 = (Bx([2 4 6]) - o) .* inv;
tmin = max(min(t1, t2), [], 2);
tmax = min(max(t1, t2), [], 2);
ok = tmax >= tmin & tmin > 0;
th = tmin;
end

function [th, ok] = inter_cylindre(o, D, Cq, kdiv)
P0 = Cq(1:3);
ax = Cq(4:6) - P0;
Lc = norm(ax);
u = ax / Lc;
w = o - P0;
wu = w * u.';
wp = w - wu * u;
du = D * u.';
Dp = D - du .* u;
A = sum(Dp.^2, 2);
Bq = 2 * (Dp * wp.');
reff = Cq(7);
if kdiv > 0
    reff = Cq(7) + kdiv * max(-Bq ./ (2 * A), 0);
end
disc = Bq.^2 - 4 * A .* (wp * wp.' - reff.^2);
th = (-Bq - sqrt(max(disc, 0))) ./ (2 * A);
s = wu + th .* du;
ok = disc >= 0 & A > 1e-12 & th > 0 & s >= 0 & s <= Lc;
end

function [th, ok] = inter_ellipsoide(o, D, Eq)
ab = Eq(4:6);
op = (o - Eq(1:3)) ./ ab;
Dp = D ./ ab;
A = sum(Dp.^2, 2);
Bq = 2 * (Dp * op.');
disc = Bq.^2 - 4 * A * (op * op.' - 1);
th = (-Bq - sqrt(max(disc, 0))) ./ (2 * A);
ok = disc >= 0 & th > 0;
end

function [X, c] = lire(scene, nom, ncol)
if isfield(scene, nom) && ~isempty(scene.(nom))
    X = scene.(nom);
    nc = [nom '_classe'];
    if isfield(scene, nc) && numel(scene.(nc)) == size(X, 1)
        c = scene.(nc)(:);
    else
        c = zeros(size(X, 1), 1);
    end
else
    X = zeros(0, ncol);
    c = zeros(0, 1);
end
end

function v = champ(s, f, defaut)
if isfield(s, f) && ~isempty(s.(f))
    v = s.(f);
else
    v = defaut;
end
end

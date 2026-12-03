function [pts, info] = simuler_lidar(L, pose, scene, varargin)
%SIMULER_LIDAR  Simule une trame d'un LiDAR du tableau dans une scène 3D simple.
%
%   [pts, info] = simuler_lidar(L, pose, scene)
%   [pts, info] = simuler_lidar(L, pose, scene, 'Portee', 'reflectivite', 'Bruit', true)
%
%   L     : un élément de charger_capteurs()
%   pose  : .position    [x y z] (m), repère monde x avant, y gauche, z haut
%           .orientation [roulis tangage lacet] (°), R = Rz(lacet)*Ry(tangage)*Rx(roulis)
%           (tangage > 0 = nez vers le bas)
%   scene : voir lancer_rayons (sol, boîtes, cylindres, ellipsoïdes, classes)
%
%   Options :
%     'Bruit'           (true)  bruit gaussien de σ = L.sim.RangeAccuracy sur la distance
%     'Portee'          ('max') 'max'          -> L.sim.MaxRange pour tout objet
%                               '10pct'        -> L.sim.MaxRange10 (cibles sombres)
%                               'reflectivite' -> portée selon la réflectivité ρ de la
%                                  classe touchée : min(MaxRange, MaxRange10·√(ρ/0.1)),
%                                  avec ρ·cos(incidence) sur le sol (incidence rasante)
%     'Divergence_mrad' (0)     divergence du faisceau (non publiée sur les fiches)
%
%   pts  : nEl x nAz x 3, points dans le repère monde (NaN = pas de retour)
%   info : .objet    (0 = sol, k = primitive k, NaN = rien)   .classe (n° de classe)
%          .distance (m)   .az, .el (°, repère capteur)   .nPoints
%
%   Modèle simple : pas de retours multiples, ni de distorsion due au mouvement.

p = inputParser;
addParameter(p, 'Bruit', true);
addParameter(p, 'Portee', 'max');
addParameter(p, 'Divergence_mrad', 0);
parse(p, varargin{:});

s = L.sim;
[az, el] = grille_lidar(L);
d = [cosd(el(:)) .* cosd(az(:)), cosd(el(:)) .* sind(az(:)), sind(el(:))];   % repère capteur
a = pose.orientation;
R = rotz_(a(3)) * roty_(a(2)) * rotx_(a(1));
d = d * R.';                                                                % repère monde
o = pose.position(:).';

[t, obj, cls] = lancer_rayons(o, d, scene, p.Results.Divergence_mrad * 1e-3);
M = numel(t);

% Portée utile
R10 = s.MaxRange10;
if ~isfinite(R10), R10 = s.MaxRange; end
switch lower(p.Results.Portee)
    case 'max'
        rlim = s.MaxRange + zeros(M, 1);
    case '10pct'
        rlim = R10 + zeros(M, 1);
    case 'reflectivite'
        rho = 0.1 + zeros(M, 1);
        if isfield(scene, 'classes') && ~isempty(scene.classes)
            refl = [scene.classes.reflectivite];
            k = isfinite(cls) & cls >= 1 & cls <= numel(refl);
            rho(k) = refl(cls(k));
        end
        sol = obj == 0;
        rho(sol) = rho(sol) .* abs(d(sol, 3));
        rlim = min(s.MaxRange, R10 * sqrt(rho / 0.1));
    otherwise
        error('simuler_lidar:portee', 'Option Portee inconnue : %s', p.Results.Portee);
end
rmin = s.MinRange;
if ~isfinite(rmin), rmin = 0; end

r = t;
r(r < rmin | r > rlim) = inf;
touche = isfinite(r);
if p.Results.Bruit && isfinite(s.RangeAccuracy)
    r(touche) = r(touche) + s.RangeAccuracy * randn(nnz(touche), 1);
end

P = nan(M, 3);
P(touche, :) = o + r(touche) .* d(touche, :);
obj(~touche) = NaN;
cls(~touche) = NaN;
r(~touche) = NaN;

sz = size(az);
pts = reshape(P, [sz 3]);
info.objet    = reshape(obj, sz);
info.classe   = reshape(cls, sz);
info.distance = reshape(r, sz);
info.az       = az;
info.el       = el;
info.nPoints  = nnz(touche);
end

function R = rotx_(a)
R = [1 0 0; 0 cosd(a) -sind(a); 0 sind(a) cosd(a)];
end

function R = roty_(a)
R = [cosd(a) 0 sind(a); 0 1 0; -sind(a) 0 cosd(a)];
end

function R = rotz_(a)
R = [cosd(a) -sind(a) 0; sind(a) cosd(a) 0; 0 0 1];
end

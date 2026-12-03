function z = sensor_range(p, q, r_b, dir_b, s, world, bruit)
%SENSOR_RANGE  Télémètre à faisceau conique (ToF, ultrason) : distance du premier écho.
%
%   z = sensor_range(p, q, r_b, dir_b, s, world, bruit)
%   p, q    : position (3x1) et quaternion (4x1) de la charge
%   r_b     : position du capteur (corps) ; dir_b : direction de visée (corps, unitaire)
%   s       : paramètres (range_min, range_max, sigma, sigma_rel, cone_half_angle)
%   bruit   : tirage N(0,1) (scalaire) ; 0 pour une mesure parfaite
%   z       : distance mesurée [m], NaN hors plage (pas d'écho ou trop près)
%
%   Le cône est échantillonné par l'axe + 8 rayons sur le bord : on garde le plus court
%   (premier écho), comme un vrai capteur à ultrasons ou ToF.
R = quat_to_rotmat(q);
o = p(:) + R*r_b(:);
a = R*dir_b(:);
% base orthonormée autour de l'axe
if abs(a(3)) < 0.9, e = [0; 0; 1]; else, e = [1; 0; 0]; end
u = cross(a, e); u = u/norm(u);
v = cross(a, u);
phi = (0:7)*pi/4;
ca = cos(s.cone_half_angle); sa = sin(s.cone_half_angle);
dirs = [a, ca*a + sa*(u*cos(phi) + v*sin(phi))];
t = raycast_world(o, dirs, s.range_max, world);
d = min(t);
if ~isfinite(d)
    z = NaN;
    return
end
z = d + (s.sigma + s.sigma_rel*d)*bruit;
if z < s.range_min || z > s.range_max
    z = NaN;
end
end

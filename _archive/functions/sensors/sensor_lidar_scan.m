function [pts_s, pts_w] = sensor_lidar_scan(p, q, L, world, flux, parfait)
%SENSOR_LIDAR_SCAN  Une trame du LiDAR (type Livox Mid-360) : nuage de points.
%
%   [pts_s, pts_w] = sensor_lidar_scan(p, q, L, world, flux, parfait)
%   p, q   : pose de la charge (monde)
%   L      : S.lidar (champ, portée, bruits, montage r et R_bs, points_per_frame_sim)
%   flux   : RandStream (directions et bruits) ; parfait = true : sans bruit
%   pts_s  : M x 3 points dans le repère CAPTEUR (comme le driver Livox / AirSim SensorLocalFrame)
%   pts_w  : M x 3 mêmes points dans le monde, calculés avec la VRAIE pose (vérité)
%
%   Le balayage non répétitif du Mid-360 est approché par des directions tirées au hasard,
%   uniformes en azimut et en sinus de l'élévation dans le champ de vue. Bruit gaussien en
%   distance et en angle. Les rayons sans écho dans la portée ne donnent pas de point.
n = L.points_per_frame_sim;
az = L.fov_h(1) + (L.fov_h(2) - L.fov_h(1))*rand(flux, 1, n);
s_el = sin(L.fov_v(1)) + (sin(L.fov_v(2)) - sin(L.fov_v(1)))*rand(flux, 1, n);
el = asin(s_el);
d_s = [cos(el).*cos(az); cos(el).*sin(az); sin(el)];          % repère capteur
R = quat_to_rotmat(q);
R_ws = R*L.R_bs;
o = p(:) + R*L.r(:);
t = raycast_world(o, R_ws*d_s, L.range_max, world);
ok = isfinite(t) & t >= L.range_min;
t = t(ok); az = az(ok); el = el(ok);
if ~parfait
    m = numel(t);
    t = t + L.sigma_range*randn(flux, 1, m);
    az = az + L.sigma_angle*randn(flux, 1, m);
    el = el + L.sigma_angle*randn(flux, 1, m);
end
pts_s = (t.*[cos(el).*cos(az); cos(el).*sin(az); sin(el)]).';
pts_w = (o + R_ws*pts_s.').';
end

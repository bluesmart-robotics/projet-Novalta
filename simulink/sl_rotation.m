function R = sl_rotation(m, montage)
%SL_ROTATION  Rotation du repère d'un capteur vers le repère du plateau.
%
%   R = sl_rotation(m)            m : un élément de A.mounts (yaw, pitch en rad ; roll facultatif)
%   R = sl_rotation(m, montage)   montage 'front' | 'dome' | '360' (sinon lu dans sl_catalogue)
%
%   R = Rz(lacet) · Ry(-pitch) · Raxe(roulis). Un vecteur v du repère capteur s'écrit R * v dans
%   le repère plateau (x avant, y à gauche, z en haut). Le roulis fait tourner le capteur autour de
%   son axe principal : la visée (axe x) pour un capteur frontal, l'axe du dôme ou de rotation
%   (axe z) pour un dôme ou un LiDAR 360° (sans effet : leur champ fait 360° en azimut).
%   Même convention que sensor_budget et sensor_architecture quand le roulis est nul.

if nargin < 2 || isempty(montage)
    montage = 'front';
    if isfield(m, 'montage') && ~isempty(m.montage)
        montage = m.montage;
    elseif isfield(m, 'sensor')
        K = sl_catalogue();
        i = find(strcmp(K.cles, m.sensor), 1);
        if ~isempty(i), montage = K.montages{i}; end
    end
end
roll = 0;
if isfield(m, 'roll') && ~isempty(m.roll), roll = m.roll; end
cy = cos(m.yaw);  sy = sin(m.yaw);
cp = cos(-m.pitch); sp = sin(-m.pitch);
cr = cos(roll);   sr = sin(roll);
Rz = [cy -sy 0; sy cy 0; 0 0 1];
Ry = [cp 0 sp; 0 1 0; -sp 0 cp];
if any(strcmp(montage, {'dome', '360'}))
    Ra = [cr -sr 0; sr cr 0; 0 0 1];
else
    Ra = [1 0 0; 0 cr -sr; 0 sr cr];
end
R = Rz * Ry * Ra;
end

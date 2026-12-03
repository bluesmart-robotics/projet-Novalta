function [position, lacet, site] = sl_montage_defaut(cle)
%SL_MONTAGE_DEFAUT  Montage par défaut d'un capteur du catalogue, avec la convention des blocs
%   Simulink (sl_capteur_bloc) : position sur le plateau [x y z] (m), lacet (°), site de l'axe (°).
%   LiDAR avant, radar, caméra : site de la visée (montage du catalogue, sinon -5°).
%   Dôme : site de l'axe du dôme (-30° : vers l'avant et le bas). 360° : axe de rotation (90° : à plat).
C = sensor_catalog();
K = sl_catalogue();
s = C.(cle);
montage = K.montages{strcmp(K.cles, cle)};
if isfield(s, 'mount_r')
    position = s.mount_r(:).';
elseif strcmp(montage, '360')
    position = [0 0 -0.5];
else
    position = [0.6 0 0];
end
if isfield(s, 'mount_pitch')
    p = rad2deg(s.mount_pitch);
    if any(strcmp(montage, {'dome', '360'})), site = p + 90; else, site = p; end
elseif strcmp(montage, 'dome')
    site = -30;
elseif strcmp(montage, '360')
    site = 90;
else
    site = -5;
end
site = round(site * 10) / 10;
lacet = 0;
end

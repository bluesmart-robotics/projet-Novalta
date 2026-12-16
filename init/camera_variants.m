function noms = camera_variants(liste)
%CAMERA_VARIANTS  Listes d'architectures pour l'étude des caméras réelles (docs\cameras_reelles.md).
%
%   noms = camera_variants()            campagne au niveau détection : l'Airy seul (référence
%                                       légère), V1 à V8_AXE, et C_ARS548 (référence lourde)
%   noms = camera_variants('legeres')   V1 à V8_AXE seulement (V8 : base proposée le 09/12)
%   Listes utilisées par run_camera_detection_study, mc_summary('cameras_detection') et
%   camera_benchmark. N'importe quel nom accepté par sensor_architecture convient
%   ('CAM_RPI_GS16', 'LIDAR_AIRY+cam_bfs_51s5c_25', 'V1+telem_tf03_180'...).
if nargin < 1 || isempty(liste), liste = 'detection'; end
legeres = {'V1', 'V2', 'V3', 'V4', 'V5', 'V6', 'V7', 'V8', 'V8_AXE'};
switch lower(liste)
    case 'detection'
        noms = [{'LIDAR_AIRY'}, legeres, {'C_ARS548'}];
    case 'legeres'
        noms = legeres;
    otherwise
        error('camera_variants:liste', 'Liste inconnue : %s (detection | legeres)', liste);
end
end

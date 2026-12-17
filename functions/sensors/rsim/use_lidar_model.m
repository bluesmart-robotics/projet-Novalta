function C = use_lidar_model(C, modele)
%USE_LIDAR_MODEL  Change le modèle de tous les LiDAR à grille de tir du catalogue (lidar_rs_*).
%   C = use_lidar_model(sensor_catalog(), 'sensor_model_rsim')   LiDAR simulés par RSim
%   C = use_lidar_model(C, 'sensor_model_lidar_raycast')         retour au modèle MATLAB
%   Les LiDAR « objet » sans grille (Mid-360, Avia) gardent leur modèle.
noms = fieldnames(C);
for k = 1:numel(noms)
    c = C.(noms{k});
    if isstruct(c) && isfield(c, 'kind') && strcmp(c.kind, 'lidar') && isfield(c, 'res_az')
        C.(noms{k}).model = modele;
    end
end
end

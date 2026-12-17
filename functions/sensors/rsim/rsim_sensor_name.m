function nom = rsim_sensor_name(capteur, s)
%RSIM_SENSOR_NAME  Nom, dans RSim, du capteur n° s d'une architecture : '<capteur>_<s>'
%   (ex. 'lidar_rs_airy_1'). Même nom dans export_rsim et sensor_model_rsim.
nom = sprintf('%s_%d', capteur, s);
end

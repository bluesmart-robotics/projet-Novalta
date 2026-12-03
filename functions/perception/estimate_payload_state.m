function E = estimate_payload_state(D, S, init, reglage)
%ESTIMATE_PAYLOAD_STATE  Estimation de la pose de la charge : IMU + magnétomètre + GNSS.
%
%   E = estimate_payload_state(D, S, init)
%   D    : mesures (generate_sensor_data)
%   S    : paramètres capteurs (les bruits du filtre en sont déduits)
%   init : état initial supposé : init.pos (1x3), init.vel (1x3), init.q (1x4 [w x y z])
%   E    : t, pos, vel (K x 3, ENU), q (K x 4), à la cadence de l'IMU
%
%   Filtre de Kalman étendu insfilterMARG (Sensor Fusion and Tracking Toolbox), repère ENU :
%   prédiction à chaque échantillon IMU, fusion du magnétomètre à S.imu.mag_rate, fusion du
%   GNSS (position + vitesse) à chaque nouvelle mesure. Le baromètre n'est pas fusionné ici.
% reglage (optionnel) : champs gyro_bias_noise, gyro_bias_cov0, mag_bias_cov0, mag_extra_var, q_cov0
if nargin < 4, reglage = struct(); end
% Réglage retenu pour une charge qui tourne à ~4 rad/s (R = 10 m) ; à cette vitesse de rotation
% l'attitude reste à ~8° RMS (assiette mal observée avec un GNSS à 1,5 m) : voir docs.
r = struct('gyro_bias_noise', 1e-9, 'gyro_bias_cov0', 1e-5, 'mag_bias_cov0', 1, 'mag_extra_var', 0.01, 'q_cov0', 1e-3);
fn = fieldnames(reglage); for k = 1:numel(fn), r.(fn{k}) = reglage.(fn{k}); end
fs = 1/mean(diff(D.imu.t));
f = insfilterMARG('ReferenceFrame', 'ENU', 'IMUSampleRate', fs, 'ReferenceLocation', S.ref_lla);
% Bruits du filtre (variances par échantillon) déduits des densités de bruit des capteurs
f.GyroscopeNoise = S.imu.gyro_noise_density^2*fs;
f.AccelerometerNoise = S.imu.accel_noise_density^2*fs;
f.GyroscopeBiasNoise = r.gyro_bias_noise;   % la charge tourne à ~4 rad/s : le biais gyro doit être appris
f.AccelerometerBiasNoise = 1e-7;
f.GeomagneticVectorNoise = 1e-6;
f.MagnetometerBiasNoise = 1e-4;

st = f.State;
st(1:4) = init.q(:);
st(5:7) = init.pos(:);
st(8:10) = init.vel(:);
st(11:16) = 0;
st(17:19) = S.mag_field_enu(:);
st(20:22) = 0;
f.State = st;
f.StateCovariance = diag([r.q_cov0*ones(1, 4), 4*ones(1, 3), 1*ones(1, 3), ...
    r.gyro_bias_cov0*ones(1, 3), 1e-4*ones(1, 3), 1e-2*ones(1, 3), r.mag_bias_cov0*ones(1, 3)]);

R_pos = [S.gnss.sigma_h^2, S.gnss.sigma_h^2, S.gnss.sigma_v^2];
R_vel = S.gnss.sigma_vel^2;
R_mag = S.imu.mag_noise_density^2*fs + r.mag_extra_var;
k_mag = max(1, round(fs/S.imu.mag_rate));

nI = numel(D.imu.t);
nG = numel(D.gnss.t);
E.t = D.imu.t;
E.pos = zeros(nI, 3); E.vel = zeros(nI, 3); E.q = zeros(nI, 4);
g = 1;
for j = 1:nI
    predict(f, D.imu.acc(j, :), D.imu.gyro(j, :));
    if mod(j - 1, k_mag) == 0
        fusemag(f, D.imu.mag(j, :), R_mag);
    end
    while g <= nG && D.gnss.t(g) <= D.imu.t(j) + 1e-9
        fusegps(f, D.gnss.lla(g, :), R_pos, D.gnss.vel(g, :), R_vel);
        g = g + 1;
    end
    [p, q, v] = pose(f);
    E.pos(j, :) = p;
    E.vel(j, :) = v;
    E.q(j, :) = compact(q);
end
end

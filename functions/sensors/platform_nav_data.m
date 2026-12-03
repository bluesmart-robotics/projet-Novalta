function D = platform_nav_data(PF, S, T)
%PLATFORM_NAV_DATA  Mesures des capteurs de POSITION du plateau : IMU (+ magnétomètre) et GNSS.
%
%   D = platform_nav_data(PF, S, T)      PF : init_platform, S : init_sensor_params, T : durée [s]
%   D.imu  : t, acc (m/s^2, corps), gyro (rad/s, corps), mag (µT, corps), truth (t, pos, vel, q)
%   D.gnss : t, lla, vel (ENU), truth (t, pos, vel)
%   Même modèles et paramètres que le kit de la charge (init_sensor_params : IMU type
%   ICM-42688-P, GNSS type NEO-M9N sans RTK), mais la vérité vient de la trajectoire imposée
%   du plateau (platform_state) et non plus de la dynamique de l'essaim.
% ------------------------------------------------------------------ vérité à la cadence IMU
ti = (0:1/S.imu.rate:T).';
Ti = truth_(PF, ti);
imu = imuSensor('accel-gyro-mag', 'ReferenceFrame', 'ENU', 'SampleRate', S.imu.rate, ...
    'MagneticField', S.mag_field_enu.', 'RandomStream', 'mt19937ar with seed', 'Seed', S.seed + 1);
imu.Accelerometer = accelparams('MeasurementRange', S.imu.accel_range, ...
    'NoiseDensity', S.imu.accel_noise_density, 'BiasInstability', S.imu.accel_bias_instability, ...
    'ConstantBias', S.imu.accel_const_bias.');
imu.Gyroscope = gyroparams('MeasurementRange', S.imu.gyro_range, ...
    'NoiseDensity', S.imu.gyro_noise_density, 'BiasInstability', S.imu.gyro_bias_instability, ...
    'ConstantBias', S.imu.gyro_const_bias.');
imu.Magnetometer = magparams('NoiseDensity', S.imu.mag_noise_density, ...
    'ConstantBias', S.imu.mag_const_bias.');
[acc, gyro, mag] = imu(zeros(numel(ti), 3), zeros(numel(ti), 3), quaternion(Ti.q));  % vitesse constante
D.imu = struct('t', ti, 'acc', acc, 'gyro', gyro, 'mag', mag, 'truth', Ti);
% ------------------------------------------------------------------ GNSS
tg = (0:1/S.gnss.rate:T).';
Tg = truth_(PF, tg);
gps = gpsSensor('ReferenceFrame', 'ENU', 'SampleRate', S.gnss.rate, ...
    'ReferenceLocation', S.ref_lla, 'RandomStream', 'mt19937ar with seed', 'Seed', S.seed + 2);
gps.HorizontalPositionAccuracy = S.gnss.sigma_h;
gps.VerticalPositionAccuracy = S.gnss.sigma_v;
gps.VelocityAccuracy = S.gnss.sigma_vel;
gps.DecayFactor = S.gnss.decay;
[lla, gvel] = gps(Tg.pos, Tg.vel);
D.gnss = struct('t', tg, 'lla', lla, 'vel', gvel, 'truth', Tg);
end

function T = truth_(PF, t)
K = numel(t);
T.t = t; T.pos = zeros(K, 3); T.vel = zeros(K, 3);
for k = 1:K
    [p, v] = platform_state(PF, t(k));
    T.pos(k, :) = p.'; T.vel(k, :) = v.';
end
T.q = repmat([cos(PF.cap/2), 0, 0, sin(PF.cap/2)], K, 1);   % lacet = route, [w x y z] corps -> monde
end

function D = generate_sensor_data(log, P, S, world, parfait)
%GENERATE_SENSOR_DATA  Mesures de tous les capteurs de la charge à partir d'un vol simulé.
%
%   D = generate_sensor_data(log, P, S, world)          mesures bruitées
%   D = generate_sensor_data(log, P, S, world, true)    mesures parfaites (tests)
%
%   Chaîne « vérité -> capteurs », séparée de la dynamique (comme le projet Drone
%   intercepteur) : on simule d'abord le vol, puis on génère les mesures à leurs fréquences.
%   IMU (+ magnétomètre) et GNSS : imuSensor et gpsSensor (Sensor Fusion and Tracking Toolbox),
%   en repère ENU. Baromètre, ToF, ultrason, LiDAR : modèles du projet (lancer de rayons sur
%   le monde init_world).
%
%   D.imu   : t, acc (m/s^2, corps), gyro (rad/s, corps), mag (µT, corps), truth (payload_truth)
%   D.gnss  : t, lla, vel (ENU), truth
%   D.baro  : t, alt, truth_alt
%   D.tof   : t, range (K x 4, NaN = pas d'écho), D.sonar : t, range (K x 1)
%   D.lidar : t, pts_s (cellule de M x 3, repère capteur), pts_w (vérité monde), truth
if nargin < 5, parfait = false; end
dt = P.sim.dt;
n = numel(log.t);
pas = @(f) max(1, round(1/(f*dt)));
indices = @(f) (1:pas(f):n).';
flux = RandStream('mt19937ar', 'Seed', S.seed);

% ------------------------------------------------------------------ IMU + magnétomètre
k = indices(S.imu.rate);
T = payload_truth(log, P, k);
imu = imuSensor('accel-gyro-mag', 'ReferenceFrame', 'ENU', 'SampleRate', 1/(pas(S.imu.rate)*dt), ...
    'MagneticField', S.mag_field_enu.', 'RandomStream', 'mt19937ar with seed', 'Seed', S.seed + 1);
if ~parfait
    imu.Accelerometer = accelparams('MeasurementRange', S.imu.accel_range, ...
        'NoiseDensity', S.imu.accel_noise_density, 'BiasInstability', S.imu.accel_bias_instability, ...
        'ConstantBias', S.imu.accel_const_bias.');
    imu.Gyroscope = gyroparams('MeasurementRange', S.imu.gyro_range, ...
        'NoiseDensity', S.imu.gyro_noise_density, 'BiasInstability', S.imu.gyro_bias_instability, ...
        'ConstantBias', S.imu.gyro_const_bias.');
    imu.Magnetometer = magparams('NoiseDensity', S.imu.mag_noise_density, ...
        'ConstantBias', S.imu.mag_const_bias.');
else
    imu.Accelerometer = accelparams('MeasurementRange', S.imu.accel_range);
    imu.Gyroscope = gyroparams('MeasurementRange', S.imu.gyro_range);
end
[acc, gyro, mag] = imu(T.acc, T.omega_w, quaternion(T.q));
D.imu = struct('t', T.t, 'acc', acc, 'gyro', gyro, 'mag', mag, 'truth', T);

% ------------------------------------------------------------------ GNSS
k = indices(S.gnss.rate);
Tg = payload_truth_light(log, P, k);
gps = gpsSensor('ReferenceFrame', 'ENU', 'SampleRate', 1/(pas(S.gnss.rate)*dt), ...
    'ReferenceLocation', S.ref_lla, 'RandomStream', 'mt19937ar with seed', 'Seed', S.seed + 2);
if ~parfait
    gps.HorizontalPositionAccuracy = S.gnss.sigma_h;
    gps.VerticalPositionAccuracy = S.gnss.sigma_v;
    gps.VelocityAccuracy = S.gnss.sigma_vel;
    gps.DecayFactor = S.gnss.decay;
else
    gps.HorizontalPositionAccuracy = 0;
    gps.VerticalPositionAccuracy = 0;
    gps.VelocityAccuracy = 0;
end
[lla, gvel] = gps(Tg.pos, Tg.vel);
D.gnss = struct('t', Tg.t, 'lla', lla, 'vel', gvel, 'truth', Tg);

% ------------------------------------------------------------------ Baromètre
k = indices(S.baro.rate);
Tb = payload_truth_light(log, P, k);
b = ~parfait;
D.baro = struct('t', Tb.t, 'alt', Tb.pos(:, 3) + b*(S.baro.bias + S.baro.sigma*randn(flux, numel(k), 1)), ...
    'truth_alt', Tb.pos(:, 3));

% ------------------------------------------------------------------ ToF et ultrason
k = indices(S.tof.rate);
Tt = payload_truth_light(log, P, k);
rg = nan(numel(k), 4);
for j = 1:numel(k)
    for c = 1:4
        rg(j, c) = sensor_range(Tt.pos(j, :).', Tt.q(j, :).', S.tof.r(:, c), S.tof.dir(:, c), ...
            S.tof, world, b*randn(flux));
    end
end
D.tof = struct('t', Tt.t, 'range', rg);

k = indices(S.sonar.rate);
Ts = payload_truth_light(log, P, k);
rg = nan(numel(k), 1);
for j = 1:numel(k)
    rg(j) = sensor_range(Ts.pos(j, :).', Ts.q(j, :).', S.sonar.r, S.sonar.dir, S.sonar, world, ...
        b*randn(flux));
end
D.sonar = struct('t', Ts.t, 'range', rg, 'truth', Ts);

% ------------------------------------------------------------------ LiDAR
k = indices(S.lidar.rate);
Tl = payload_truth_light(log, P, k);
pts_s = cell(numel(k), 1); pts_w = cell(numel(k), 1);
for j = 1:numel(k)
    [pts_s{j}, pts_w{j}] = sensor_lidar_scan(Tl.pos(j, :).', Tl.q(j, :).', S.lidar, world, flux, parfait);
end
D.lidar = struct('t', Tl.t, 'truth', Tl);
D.lidar.pts_s = pts_s;
D.lidar.pts_w = pts_w;
end

function T = payload_truth_light(log, P, k)
% Position, vitesse et attitude seulement (pas besoin de l'accélération)
ip = P.idx.payload;
T.t = log.t(k);
T.pos = log.X(k, ip(1:3));
T.vel = log.X(k, ip(4:6));
T.q = log.X(k, ip(7:10));
end

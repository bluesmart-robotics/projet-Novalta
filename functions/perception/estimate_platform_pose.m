function E = estimate_platform_pose(PF, S, T, err0)
%ESTIMATE_PLATFORM_POSE  Position et attitude estimées du plateau : IMU + magnétomètre + GNSS.
%
%   E = estimate_platform_pose(PF, S, T)           erreurs initiales par défaut (2 m, 10° de cap)
%   E = estimate_platform_pose(PF, S, T, err0)     err0.pos (3x1) [m], err0.yaw [rad]
%   E : t, pos, vel (K x 3), q (K x 4 [w x y z]) à la cadence IMU (EKF insfilterMARG,
%       estimate_payload_state) ; e_pos (K x 1, norme) [m], e_yaw (K x 1) [rad] ;
%       rms_pos, rms_yaw : après 10 s de convergence.
%   Les détections des capteurs de perception sont projetées dans le monde avec cette pose
%   estimée (platform_sensor_detections, opt.nav) : l'erreur de localisation se propage.
if nargin < 4, err0 = struct('pos', [2; -1; 1], 'yaw', deg2rad(10)); end
D = platform_nav_data(PF, S, T);
T0 = D.imu.truth;
init.pos = T0.pos(1, :) + err0.pos(:).';
init.vel = T0.vel(1, :);
init.q = quat_multiply(quat_from_euler(0, 0, err0.yaw), T0.q(1, :).').';
% Réglage pour un plateau qui ne manœuvre pas (vitesse constante, pas de rotation) : les biais
% IMU et l'attitude sont alors mal observables, et l'erreur GNSS (corrélée dans le temps)
% bascule l'attitude si on fait trop confiance au GNSS. On gonfle donc le bruit GNSS vu par le
% filtre (position x3, vitesse x10 : réglage empirique 26/11/2026), on suppose le fer dur du
% magnétomètre calibré (biais initial ~0,1 µT) et on élargit l'incertitude initiale d'attitude.
Sf = S;
Sf.gnss.sigma_h = 3*S.gnss.sigma_h; Sf.gnss.sigma_v = 3*S.gnss.sigma_v; Sf.gnss.sigma_vel = 10*S.gnss.sigma_vel;
E = estimate_payload_state(D, Sf, init, struct('gyro_bias_noise', 1e-10, 'q_cov0', 1e-2, 'mag_bias_cov0', 0.01));
E.e_pos = vecnorm(E.pos - T0.pos, 2, 2);
E.e_yaw = zeros(numel(E.t), 1);
for j = 1:numel(E.t)
    dq = quat_multiply([E.q(j, 1); -E.q(j, 2:4).'], T0.q(j, :).');
    E.e_yaw(j) = 2*acos(min(1, abs(dq(1))));      % erreur d'attitude totale (≈ cap)
end
conv = E.t >= min(10, T/2);
E.rms_pos = sqrt(mean(E.e_pos(conv).^2));
E.rms_yaw = sqrt(mean(E.e_yaw(conv).^2));
end

function a = rsim_mount(m)
%RSIM_MOUNT  Montage d'un capteur (sensor_architecture, repère plateau FLU) -> champs AirSim / RSim
%   du settings.json (repère corps FRD).
%   a = rsim_mount(m)   m : struct r [m], yaw, pitch [rad] ; a : X, Y, Z [m], Roll, Pitch, Yaw [degrés]
%   Rotation de montage Novalta : rotz(yaw) * roty(-pitch) (FLU) ; AirSim : Rz(Yaw) * Ry(Pitch) (FRD),
%   d'où Yaw = -yaw et Pitch = pitch (vérifié par test_rsim/testMountsGiveTheSamePose).
a = struct('X', m.r(1), 'Y', -m.r(2), 'Z', -m.r(3), 'Roll', 0, ...
    'Pitch', rad2deg(m.pitch), 'Yaw', -rad2deg(m.yaw));
end

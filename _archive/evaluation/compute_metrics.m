function M = compute_metrics(log, P, t_start)
%COMPUTE_METRICS  Métriques d'un vol : tenue d'orbite des drones, charge, tensions.
%
%   M = compute_metrics(log, P, t_start)   métriques calculées pour t >= t_start
%
%   Balancement de la charge : angle entre la verticale et le segment
%   (barycentre des drones -> centre de masse de la charge) ; 0 = charge à l'aplomb.
%   Inclinaison de la charge : angle entre son axe z corps et la verticale.
if nargin < 3, t_start = 0; end
N = P.swarm.N;
sel = log.t >= t_start;
c = P.swarm.center(:).' + log.t*P.swarm.center_vel(:).';   % centre (mobile en croisière), n x 2

M.t_start = t_start;
M.radius_err = zeros(N, 2);    % [RMS, max |.|] par drone [m]
M.alt_err = zeros(N, 2);       % [RMS, max |.|] [m]
M.airspeed = zeros(N, 2);      % [min, max] [m/s]
bary = zeros(numel(log.t), 3);
for i = 1:N
    id = P.idx.drone(:, i);
    pos = log.X(:, id(1:3));
    bary = bary + pos/N;
    er = hypot(pos(:, 1) - c(:, 1), pos(:, 2) - c(:, 2)) - P.swarm.R;
    eh = pos(:, 3) - P.swarm.h;
    M.radius_err(i, :) = [sqrt(mean(er(sel).^2)), max(abs(er(sel)))];
    M.alt_err(i, :) = [sqrt(mean(eh(sel).^2)), max(abs(eh(sel)))];
    V = log.X(sel, id(4));
    M.airspeed(i, :) = [min(V), max(V)];
end

ip = P.idx.payload;
pp = log.X(:, ip(1:3));
q = log.X(:, ip(7:10));
rel = pp - bary;
swing = atan2(hypot(rel(:, 1), rel(:, 2)), -rel(:, 3));
tilt = acos(min(1, max(-1, 1 - 2*(q(:, 2).^2 + q(:, 3).^2))));
off = hypot(pp(:, 1) - c(:, 1), pp(:, 2) - c(:, 2));

M.swing_deg = rad2deg(swing);            % série complète (pour les tracés)
M.tilt_deg = rad2deg(tilt);
M.swing_max_deg = max(M.swing_deg(sel));
M.swing_rms_deg = sqrt(mean(M.swing_deg(sel).^2));
M.tilt_max_deg = max(M.tilt_deg(sel));
M.payload_offset_mean = mean(off(sel));  % écart horizontal au centre de l'orbite [m]
M.payload_offset_max = max(off(sel));
M.payload_z_mean = mean(pp(sel, 3));
M.payload_z_std = std(pp(sel, 3));
M.payload_z_eq = P.eq.payload_z;
M.payload_speed_max = max(vecnorm(log.X(sel, ip(4:6)), 2, 2));

T = log.tension(sel, :);
M.tension_mean = mean(T, 1);
M.tension_min = min(T, [], 1);
M.tension_max = max(T, [], 1);
M.tension_eq = P.eq.cable_tension;
M.slack_fraction = mean(T <= 0, 1);      % part du temps où le câble est mou
end

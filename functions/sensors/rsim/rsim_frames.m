function [p_ned, R_ned] = rsim_frames(p_enu, R_enu, origin_enu)
%RSIM_FRAMES  Repères Novalta (monde ENU, corps / capteur FLU) -> RSim et AirSim (monde NED, corps FRD).
%
%   [p_ned, R_ned] = rsim_frames(p_enu, R_enu)               origine NED = origine ENU
%   [p_ned, R_ned] = rsim_frames(p_enu, R_enu, origin_enu)   point ENU placé à l'origine NED de RSim
%   p_ned = M (p_enu - origin_enu) ; R_ned = M R_enu D, avec
%     M = [0 1 0; 1 0 0; 0 0 -1]  (ENU -> NED : x Nord, y Est, z Bas)
%     D = diag([1 -1 -1])         (FRD -> FLU)
%   R_enu : rotation corps FLU -> monde ENU (platform_state, ctx.Rs) ; R_ned : corps FRD -> monde NED.
%   Une seule rotation, jamais de signes changés à la main (règle du guide RSim § 4.1).
%   Montage d'un capteur (sensor_architecture, FLU) -> champs AirSim du settings.json (FRD) :
%     X = r(1), Y = -r(2), Z = -r(3), Pitch = pitch, Yaw = -yaw (degrés), Roll = 0.
if nargin < 3 || isempty(origin_enu), origin_enu = [0; 0; 0]; end
M = [0 1 0; 1 0 0; 0 0 -1];
D = diag([1 -1 -1]);
p_ned = M*(p_enu(:) - origin_enu(:));
if nargout > 1, R_ned = M*R_enu*D; end
end

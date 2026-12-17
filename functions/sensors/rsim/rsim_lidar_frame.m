function F = rsim_lidar_frame(capteur, vehicule, pp, Rbw, Tk, origin_enu)
%RSIM_LIDAR_FRAME  Une trame d'un LiDAR de RSim, le plateau placé à une pose Novalta.
%
%   F = rsim_lidar_frame('lidar_rs_airy_1', 'Charge', pp, Rbw, Tk)
%   F = rsim_lidar_frame(..., origin_enu)
%   pp : position ENU du centre du plateau [m] ; Rbw : rotation plateau FLU -> monde ENU ;
%   Tk : période du capteur [s] ; origin_enu : point ENU placé à l'origine NED de RSim ([0; 0; 0]).
%   Déroulé : RSim en pause, avance de Tk (les colonnes tirées pendant Tk forment la trame ; RSim
%   lancé avec --fast pour ne pas attendre le temps réel), plateau placé à (pp, Rbw), lecture.
%   F.P     : points 3 x N, repère capteur FLU [m] (comme les détections Novalta)
%   F.cls   : 1 x N, classe de l'impact (0 décor, 1..6 classes Novalta, -1 fausse alarme)
%   F.R_ned : orientation du capteur rendue par RSim (capteur FRD -> monde NED), pour vérifier le montage
%   F.t_ns  : horodatage RSim [ns]
if nargin < 6 || isempty(origin_enu), origin_enu = [0; 0; 0]; end
if ~logical(rsim_call('simIsPaused')), rsim_call('simPause', true); end
rsim_call('simContinueForTime', Tk);
t0 = tic;
while ~logical(rsim_call('simIsPaused'))
    if toc(t0) > 120
        error('rsim_lidar_frame:temps', 'RSim ne revient pas en pause après %.3f s simulées', Tk);
    end
    pause(0.001);
end
[p_ned, R_ned] = rsim_frames(pp, Rbw, origin_enu);
q = rotmat_to_quat(R_ned);
rsim_call('simSetVehiclePose', {p_ned.', q.'}, true, vehicule);
L = cell(rsim_call('getLidarData', capteur, vehicule));
P = reshape(double(py.array.array('d', L{2})), 3, []);
F.P = [P(1, :); -P(2, :); -P(3, :)];                 % capteur FRD -> FLU
F.cls = double(py.array.array('q', L{4}));
pose = cell(L{3});
F.R_ned = quat_to_rotmat(double(py.array.array('d', pose{2})).');
F.t_ns = double(L{1});
end

function [al, el] = sl_limites_champ(s)
%SL_LIMITES_CHAMP  Limites du champ de vue d'un capteur du catalogue, dans son repère [rad].
%   [al, el] = sl_limites_champ(s) : azimut [min max] et site [min max]
if isfield(s, 'az_lim')
    al = s.az_lim; el = s.el_lim;
else
    al = [-1 1] * s.fov_h / 2; el = [-1 1] * s.fov_v / 2;
end
end

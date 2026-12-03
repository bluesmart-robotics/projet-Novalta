function [p, v, Rbw] = platform_state(PF, t)
%PLATFORM_STATE  État du plateau porte-capteurs à l'instant t (trajectoire imposée).
%
%   [p, v, Rbw] = platform_state(PF, t)      PF : init_platform
%   p (3x1) position du centre [m, ENU], v (3x1) vitesse [m/s],
%   Rbw (3x3) rotation repère plateau (FLU : x vers l'avant = route sol) -> monde.
%   Mouvement rectiligne uniforme, attitude fixe (pas de roulis, tangage ni balancement).
p = PF.p0 + PF.vel*t;
v = PF.vel;
c = cos(PF.cap); s = sin(PF.cap);
Rbw = [c -s 0; s c 0; 0 0 1];
end

function dx = fixedwing_pointmass_deriv(x, u, Fext, wind, p) %#codegen
%FIXEDWING_POINTMASS_DERIV  Drone à voilure fixe, modèle point matériel à 3 DDL de translation.
%
%   dx = fixedwing_pointmass_deriv(x, u, Fext, wind, p)
%
%   x    = [x; y; z; V; γ; χ]   position ENU [m], vitesse AIR [m/s], pente [rad], cap [rad]
%   u    = [T; n; φ]            poussée [N], facteur de charge L/(m g) [-], inclinaison [rad]
%   Fext = force extérieure (câble) dans le repère monde [N]
%   wind = vent dans le repère monde [m/s] (uniforme ; sa dérivée temporelle est négligée)
%   p    = P.drone (m, S, CD0, k, rho, g)
%
% Repère vitesse air : e_V (le long de la vitesse air), e_γ (perpendiculaire, vers le haut
% dans le plan vertical), e_χ (horizontal, vers la gauche). La portance L = n m g est
% inclinée de φ autour de e_V : L (cos φ e_γ + sin φ e_χ). φ > 0 fait tourner à gauche (χ croît).
%   m dV/dt         = T - D - m g sin γ + Fext·e_V
%   m V dγ/dt       = L cos φ - m g cos γ + Fext·e_γ
%   m V cos γ dχ/dt = L sin φ + Fext·e_χ
%   dp/dt           = V e_V + wind
% La force externe est projetée sur les trois axes : elle agit donc sur la vitesse,
% la pente ET le cap (c'est ce qui permet au câble de fournir une partie de la force centripète).

V = x(4); gam = x(5); chi = x(6);
T = u(1); n = u(2); phi = u(3);

cg = cos(gam); sg = sin(gam); cc = cos(chi); sc = sin(chi);
eV = [cg*cc; cg*sc; sg];
eG = [-sg*cc; -sg*sc; cg];
eC = [-sc; cc; 0];

qS = 0.5*p.rho*V^2*p.S;
L = n*p.m*p.g;
CL = L/max(qS, 1e-6);
D = qS*(p.CD0 + p.k*CL^2);

Vs = max(V, 1.0);              % protège les divisions (le drone ne vole jamais si lentement)
cgs = max(cg, 1e-3);

dx = zeros(6, 1);
dx(1:3) = V*eV + wind(:);
dx(4) = (T - D + Fext(:).'*eV)/p.m - p.g*sg;
dx(5) = (L*cos(phi) + Fext(:).'*eG)/(p.m*Vs) - p.g*cg/Vs;
dx(6) = (L*sin(phi) + Fext(:).'*eC)/(p.m*Vs*cgs);
end

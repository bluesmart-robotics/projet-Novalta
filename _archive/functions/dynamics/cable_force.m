function [F_drone, tension, stretch] = cable_force(p_drone, v_drone, p_attach, v_attach, cable) %#codegen
%CABLE_FORCE  Câble sans masse, ressort-amortisseur UNILATÉRAL (ne travaille qu'en traction).
%
%   [F_drone, tension, stretch] = cable_force(p_drone, v_drone, p_attach, v_attach, cable)
%
%   p_*, v_* : positions et vitesses (monde) des deux extrémités [m, m/s]
%   cable    : P.cable (L longueur au repos, k raideur, c amortissement)
%   F_drone  : force exercée SUR LE DRONE (monde) [N] ; la charge reçoit -F_drone
%   tension  : tension >= 0 [N] ; stretch : allongement ell - L [m] (négatif si mou)
%
%   tension = max(0, k*(ell - L) + c*d(ell)/dt)  si ell > L,  0 sinon.
%   Le max(0, ...) empêche l'amortisseur de « pousser » quand le câble se détend vite.
d = p_drone(:) - p_attach(:);
ell = norm(d);
stretch = ell - cable.L;
F_drone = zeros(3, 1);
tension = 0;
if stretch > 0 && ell > 0
    u = d/ell;                                  % direction attache -> drone
    ell_dot = u.'*(v_drone(:) - v_attach(:));   % vitesse d'allongement
    tension = max(0, cable.k*stretch + cable.c*ell_dot);
    F_drone = -tension*u;                       % le câble tire le drone vers la charge
end
end

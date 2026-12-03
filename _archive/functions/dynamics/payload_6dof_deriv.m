function dx = payload_6dof_deriv(x, F, M, p) %#codegen
%PAYLOAD_6DOF_DERIV  Charge rigide à 6 DDL (Newton-Euler, quaternion).
%
%   dx = payload_6dof_deriv(x, F, M, p)
%
%   x = [p (3); v (3); q (4); ω (3)]   position et vitesse monde, quaternion corps -> monde
%                                      [w;x;y;z], vitesse angulaire dans le repère CORPS
%   F = somme des forces extérieures HORS poids, repère monde [N] (câbles + traînée)
%   M = somme des moments au centre de masse, repère corps [N.m]
%   p = P.payload (m, J, J_inv, g)
%
%   m dv/dt = F + m g_W ,  dq/dt = 1/2 q ⊗ [0; ω] ,  J dω/dt = M - ω × (J ω)
v = x(4:6);
q = x(7:10);
w = x(11:13);
dx = zeros(13, 1);
dx(1:3) = v;
dx(4:6) = F(:)/p.m + [0; 0; -p.g];
dx(7:10) = quat_derivative(q, w);
dx(11:13) = p.J_inv*(M(:) - cross(w, p.J*w));
end

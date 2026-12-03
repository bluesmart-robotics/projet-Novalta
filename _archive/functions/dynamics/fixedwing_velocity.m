function v = fixedwing_velocity(x, wind) %#codegen
%FIXEDWING_VELOCITY  Vitesse sol (repère monde) d'un drone d'état [x;y;z;V;γ;χ].
V = x(4); gam = x(5); chi = x(6);
v = V*[cos(gam)*cos(chi); cos(gam)*sin(chi); sin(gam)] + wind(:);
end

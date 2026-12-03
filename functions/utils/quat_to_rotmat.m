function R = quat_to_rotmat(q) %#codegen
%QUAT_TO_ROTMAT  Matrice de rotation corps -> monde :  v_monde = R * v_corps.
%   q = [w; x; y; z] (scalaire en premier), supposé normé.
w = q(1); x = q(2); y = q(3); z = q(4);
R = [1 - 2*(y^2 + z^2),   2*(x*y - w*z),       2*(x*z + w*y);
     2*(x*y + w*z),       1 - 2*(x^2 + z^2),   2*(y*z - w*x);
     2*(x*z - w*y),       2*(y*z + w*x),       1 - 2*(x^2 + y^2)];
end

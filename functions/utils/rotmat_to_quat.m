function q = rotmat_to_quat(R)
%ROTMAT_TO_QUAT  Quaternion [w; x; y; z] (w >= 0) d'une matrice de rotation (inverse de quat_to_rotmat).
%   Méthode de Shepperd : on part du plus grand des quatre termes diagonaux (pas de division par ~0).
t = trace(R);
d = [t, R(1, 1), R(2, 2), R(3, 3)];
[~, k] = max(d);
switch k
    case 1
        w = sqrt(1 + t)/2;
        q = [w; (R(3, 2) - R(2, 3))/(4*w); (R(1, 3) - R(3, 1))/(4*w); (R(2, 1) - R(1, 2))/(4*w)];
    case 2
        x = sqrt(1 + 2*R(1, 1) - t)/2;
        q = [(R(3, 2) - R(2, 3))/(4*x); x; (R(1, 2) + R(2, 1))/(4*x); (R(1, 3) + R(3, 1))/(4*x)];
    case 3
        y = sqrt(1 + 2*R(2, 2) - t)/2;
        q = [(R(1, 3) - R(3, 1))/(4*y); (R(1, 2) + R(2, 1))/(4*y); y; (R(2, 3) + R(3, 2))/(4*y)];
    otherwise
        z = sqrt(1 + 2*R(3, 3) - t)/2;
        q = [(R(2, 1) - R(1, 2))/(4*z); (R(1, 3) + R(3, 1))/(4*z); (R(2, 3) + R(3, 2))/(4*z); z];
end
q = q/norm(q);
if q(1) < 0, q = -q; end
end

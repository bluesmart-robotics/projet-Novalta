function q = quat_normalize(q) %#codegen
%QUAT_NORMALIZE  Ramène le quaternion à la norme 1.
q = q/norm(q);
end

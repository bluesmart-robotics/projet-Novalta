function e = quat_to_euler(q) %#codegen
%QUAT_TO_EULER  Angles [roulis; tangage; lacet] (ZYX) [rad] d'un quaternion [w;x;y;z].
w = q(1); x = q(2); y = q(3); z = q(4);
roll  = atan2(2*(w*x + y*z), 1 - 2*(x^2 + y^2));
s = max(-1, min(1, 2*(w*y - z*x)));
pitch = asin(s);
yaw   = atan2(2*(w*z + x*y), 1 - 2*(y^2 + z^2));
e = [roll; pitch; yaw];
end

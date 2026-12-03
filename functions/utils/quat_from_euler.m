function q = quat_from_euler(roll, pitch, yaw) %#codegen
%QUAT_FROM_EULER  Quaternion [w;x;y;z] corps -> monde depuis les angles ZYX (lacet, tangage, roulis) [rad].
cr = cos(roll/2);  sr = sin(roll/2);
cp = cos(pitch/2); sp = sin(pitch/2);
cy = cos(yaw/2);   sy = sin(yaw/2);
q = [cr*cp*cy + sr*sp*sy;
     sr*cp*cy - cr*sp*sy;
     cr*sp*cy + sr*cp*sy;
     cr*cp*sy - sr*sp*cy];
end

function a = wrap_pi(a) %#codegen
%WRAP_PI  Ramène un angle dans ]-pi, pi].
a = a - 2*pi*floor((a + pi)/(2*pi));
end

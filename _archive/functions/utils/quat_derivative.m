function dq = quat_derivative(q, omega_body) %#codegen
%QUAT_DERIVATIVE  dq/dt = 1/2 * q ⊗ [0; ω], ω exprimé dans le repère corps.
dq = 0.5*quat_multiply(q, [0; omega_body(:)]);
end

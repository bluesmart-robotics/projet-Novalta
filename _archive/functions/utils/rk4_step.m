function x_next = rk4_step(f, t, x, dt)
%RK4_STEP  Un pas de Runge-Kutta d'ordre 4 à pas fixe.
%   x_next = rk4_step(f, t, x, dt)  avec  f(t, x) -> dx/dt.
%   Utilisé par les tests ; la boucle de simulation (simulate_swarm) déroule le même
%   schéma en ligne pour récupérer aussi les tensions au début du pas.
k1 = f(t, x);
k2 = f(t + dt/2, x + dt/2*k1);
k3 = f(t + dt/2, x + dt/2*k2);
k4 = f(t + dt, x + dt*k3);
x_next = x + dt/6*(k1 + 2*k2 + 2*k3 + k4);
end

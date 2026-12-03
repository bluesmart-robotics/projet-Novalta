function [p, v] = obstacle_state(o, t)
%OBSTACLE_STATE  Position de référence et vitesse d'un obstacle à l'instant t (vérité terrain).
%
%   [p, v] = obstacle_state(o, t)     p, v : 3 x 1 [m], [m/s]
%   Pour 'seg' et 'box', p est le point p de l'objet (le segment / la boîte se translate en bloc).
switch o.motion
    case 'static'
        p = o.p; v = [0; 0; 0];
    case 'cv'
        p = o.p + o.v*t; v = o.v;
    case 'loiter'
        c = o.mp(1:2).'; rr = o.mp(3); w = o.mp(4);
        a0 = atan2(o.p(2) - c(2), o.p(1) - c(1));
        a = a0 + w*t;
        p = [c + rr*[cos(a); sin(a)]; o.p(3)];
        v = [rr*w*[-sin(a); cos(a)]; 0];
    case 'wander'
        A = o.mp(1); Tp = o.mp(2); ph = o.mp(3);
        u = o.v/max(norm(o.v), 1e-9);
        n = [-u(2); u(1); 0];
        w = 2*pi/Tp;
        p = o.p + o.v*t + A*sin(w*t + ph)*n;
        v = o.v + A*w*cos(w*t + ph)*n;
    otherwise
        error('obstacle_state:motion', 'Mouvement inconnu : %s', o.motion);
end
end

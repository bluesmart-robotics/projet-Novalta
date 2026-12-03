function [c, d, v] = obstacle_closest_point(o, t, q)
%OBSTACLE_CLOSEST_POINT  Point de la surface d'un obstacle le plus proche d'un point q.
%
%   [c, d, v] = obstacle_closest_point(o, t, q)
%   q : 3 x 1 ; c : point le plus proche (3 x 1) ; d : distance [m] (0 si q est dedans) ;
%   v : vitesse de l'obstacle (3 x 1). Sert aux modèles de détection et à la vérité du risque.
[p, v] = obstacle_state(o, t);
switch o.shape
    case 'sphere'
        w = q - p; nw = norm(w);
        if nw <= o.r, c = q; else, c = p + o.r*w/nw; end
    case 'cyl'
        z = min(max(q(3), p(3)), p(3) + o.h);  % hauteur bornée au cylindre
        wh = q(1:2) - p(1:2); nh = norm(wh);
        if nh <= o.r, c = [q(1:2); z];         % au-dessus / au-dessous / dedans
        else,         c = [p(1:2) + o.r*wh/nh; z]; end
    case 'seg'
        a = p; b = p + (o.p2 - o.p);
        ab = b - a; s = max(0, min(1, ((q - a).'*ab)/max(ab.'*ab, 1e-12)));
        m = a + s*ab; w = q - m; nw = norm(w);
        if nw <= o.r, c = q; else, c = m + o.r*w/nw; end
    case 'box'
        c = min(max(q, p - o.p2), p + o.p2);
    otherwise
        error('obstacle_closest_point:forme', 'Forme inconnue : %s', o.shape);
end
d = norm(q - c);
end

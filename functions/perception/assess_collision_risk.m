function [ttc, dmin, niveau, tcpa] = assess_collision_risk(p, v, t, PF, env)
%ASSESS_COLLISION_RISK  Risque de collision d'un objet avec l'enveloppe du plateau (CPA / TTC).
%
%   [ttc, dmin, niveau, tcpa] = assess_collision_risk(p, v, t, PF)      PF : init_platform
%   [...] = assess_collision_risk(p, v, t, PF, env)      env : collision_envelope(PF)
%   p, v : position et vitesse de l'objet (3 x 1, monde) à l'instant t (prédiction à vitesse
%          constante sur l'horizon env.horizon).
%   Enveloppe (collision_envelope) : cylindre vertical centré sur le plateau (qui suit sa
%   trajectoire imposée, connue), de rayon env.R (orbite + demi-envergure + marge), entre
%   env.dz_bas (dessous du plateau - marge) et env.dz_haut (drones + marge), relatifs au
%   centre du plateau : elle contient plateau, câbles et drones (non simulés).
%   ttc   : temps avant l'entrée dans l'enveloppe [s] (0 : déjà dedans ; Inf : pas dans l'horizon)
%   dmin  : distance horizontale minimale au centre sur l'horizon [m] ; tcpa : instant associé [s]
%   niveau: 0 aucun, 1 information (ttc <= env.t_info), 2 alerte (<= env.t_alerte),
%           3 danger (<= env.t_danger)
if nargin < 5, env = collision_envelope(PF); end
% Objet quasi immobile (|v| < env.v_static) : classé statique, vitesse annulée (le bruit de
% vitesse des pistes d'arbres ou de pylônes créerait sinon de fausses routes de collision)
if norm(v) < env.v_static, v = [0; 0; 0]; end
[pc, vc] = platform_state(PF, t);
c = pc + [0; 0; env.dz_mid];
r0 = p(:) - c; vr = v(:) - vc;
H = env.horizon;
% distance horizontale minimale sur [0, H]
a = vr(1)^2 + vr(2)^2; b = 2*(r0(1)*vr(1) + r0(2)*vr(2)); c0 = r0(1)^2 + r0(2)^2;
if a > 1e-12, tcpa = min(max(-b/(2*a), 0), H); else, tcpa = 0; end
dmin = sqrt(max(a*tcpa^2 + b*tcpa + c0, 0));
% premier instant où l'objet est dans le disque ET dans la tranche d'altitude
ttc = Inf;
if c0 <= env.R^2
    t_in = 0; t_out = H;
    if a > 1e-12
        disc = b^2 - 4*a*(c0 - env.R^2); t_out = min(H, (-b + sqrt(max(disc, 0)))/(2*a));
    end
else
    disc = b^2 - 4*a*(c0 - env.R^2);
    if a > 1e-12 && disc >= 0
        t_in = (-b - sqrt(disc))/(2*a); t_out = (-b + sqrt(disc))/(2*a);
        if t_out < 0 || t_in > H, t_in = Inf; end
        t_in = max(t_in, 0); t_out = min(t_out, H);
    else
        t_in = Inf; t_out = -Inf;
    end
end
if isfinite(t_in)
    % altitude relative pendant la traversée du disque (affine en temps)
    dz = @(tt) r0(3) + vr(3)*tt;
    lo = env.dz_bas - env.dz_mid; hi = env.dz_haut - env.dz_mid;
    tt = linspace(t_in, max(t_in, t_out), 15);
    z = dz(tt);
    k = find(z >= lo & z <= hi, 1);
    if ~isempty(k), ttc = tt(k); end
end
if ttc <= env.t_danger, niveau = 3;
elseif ttc <= env.t_alerte, niveau = 2;
elseif ttc <= env.t_info, niveau = 1;
else, niveau = 0; end
end

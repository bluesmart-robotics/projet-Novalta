function u = orbit_guidance(x_drone, i, t, P) %#codegen
%ORBIT_GUIDANCE  Loi minimale de suivi de cercle + maintien d'altitude et de vitesse.
%
%   u = orbit_guidance(x_drone, i, t, P)  ->  u = [T; n; φ] saturés
%
%   Commande volontairement simple (hors périmètre du projet perception) :
%   - champ de vecteurs vers le cercle (Beard & McLain) sur le cap SOL :
%       χ_d = θ + λ (π/2 + atan(k_orbit (d - R)/R))
%   - accélération latérale = centripète (V_sol^2/d) + k_χ V_sol (χ_d - χ_sol)
%   - altitude : pente de consigne γ_c = k_h (h_ref - z)/V, puis boucle de pente k_γ
%   - espacement : position angulaire de référence θ_i(t) = θ0 + λ(2π(i-1)/N + Ω t) ; l'erreur
%     de phase corrige la vitesse sol désirée  Vg_c = Vg_ref + k_phase R e_θ , convertie en
%     vitesse air (vent moyen) puis saturée dans [V_min, V_max]. Sans cela les drones se
%     regroupent dans le vent (ils vont plus vite vent arrière) et la charge est entraînée.
%   - vitesse air : boucle proportionnelle k_V + compensation de la traînée et de la pente
%   - anticipation (ff_cable) de la force de câble d'équilibre P.eq (le drone « sait » qu'il
%     porte un quart de la charge) ; le reste est corrigé par les boucles.
%   Le vent utilisé est le vent moyen P.wind.const (supposé connu) ; les rafales ne le sont pas.
%   i (numéro du drone) et t (temps) fixent la position angulaire de référence.
G = P.guid; d = P.drone; g = P.env.g; m = d.m;
lam = P.swarm.dir;

pos = x_drone(1:3);
V = x_drone(4); gam = x_drone(5);

% --- Latéral : suivi du cercle (dans le repère du centre, qui avance à v_c) -----
vc = P.swarm.center_vel(:);
vg = fixedwing_velocity(x_drone, P.wind.const);
vg_rel = vg(1:2) - vc;
Vg = max(hypot(vg_rel(1), vg_rel(2)), 1.0);
chi_g = atan2(vg_rel(2), vg_rel(1));
rel = pos(1:2) - (P.swarm.center(:) + vc*t);
dist = max(hypot(rel(1), rel(2)), 1.0);
th = atan2(rel(2), rel(1));
chi_d = th + lam*(pi/2 + atan(G.k_orbit*(dist - P.swarm.R)/P.swarm.R));
a_lat = lam*Vg^2/dist + G.k_chi*Vg*wrap_pi(chi_d - chi_g);   % > 0 : vers la gauche de la route sol
% Force horizontale à produire par le drone : m a_désirée - force de câble d'équilibre (vers le centre).
% En translation, la vitesse air n'est pas alignée avec la route relative : on projette cette force
% sur l'axe air (-> poussée) et sur sa normale (-> composante horizontale de la portance).
a_des = a_lat*[-sin(chi_g); cos(chi_g)];
F_h = m*a_des + G.ff_cable*P.eq.F_in*rel/dist;   % le câble tire vers le centre : on le retranche
chi = x_drone(6);
e_air = [cos(chi); sin(chi)]; e_gauche = [-sin(chi); cos(chi)];
Lh = F_h.'*e_gauche;
F_av = F_h.'*e_air;                              % part le long de la vitesse air (poussée)

% --- Vertical : altitude puis pente -------------------------------------------
gam_c = sat(G.k_h*(P.swarm.h - pos(3))/max(V, 1.0), -d.gamma_max, d.gamma_max);
Lv = m*g*cos(gam) + G.ff_cable*P.eq.F_down + m*V*G.k_gamma*(gam_c - gam);
Lv = max(Lv, 0.1*m*g);

% --- Inclinaison et facteur de charge (priorité à la tenue verticale) --------
phi = sat(atan2(Lh, Lv), -d.phi_max, d.phi_max);
qS = 0.5*d.rho*max(V, 1.0)^2*d.S;
n_max = qS*d.CL_max/(m*g);
n = sat(Lv/cos(phi)/(m*g), 0, n_max);

% --- Espacement angulaire -> vitesse air de consigne ----------------------------
N = P.swarm.N;
th_ref = P.swarm.theta0 + lam*(2*pi*(i - 1)/N + P.swarm.Omega*t);
e_th = lam*wrap_pi(th_ref - th);                 % > 0 : le drone est en retard
Vg_c = P.swarm.Vg_ref + G.k_phase*P.swarm.R*e_th;
v_air_c = Vg_c*[cos(chi_g); sin(chi_g)] + vc - P.wind.const(1:2);
V_c = sat(hypot(v_air_c(1), v_air_c(2)), d.V_min, d.V_max);

% --- Poussée -------------------------------------------------------------------
CL = n*m*g/qS;
D = qS*(d.CD0 + d.k*CL^2);
T = sat(D + m*g*sin(gam) + F_av + m*G.k_V*(V_c - V), 0, d.T_max);

u = [T; n; phi];
end

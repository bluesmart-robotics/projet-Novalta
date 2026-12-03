function M = sensor_model_objet(c, ctx)
%SENSOR_MODEL_OBJET  Modèle de capteur par défaut, « au niveau objet » (radar, caméras, LiDAR).
%
%   M = sensor_model_objet(c, ctx)
%   C'est le modèle utilisé quand l'entrée du catalogue n'a pas de champ « model ».
%   Il sert aussi de GABARIT pour brancher un modèle réaliste (LiDAR, caméra...) :
%   voir docs\brancher_modele_capteur.md. Un modèle reçoit et rend EXACTEMENT ceci :
%
%   Entrées
%     c   : entrée du catalogue (sensor_catalog), avec les champs du modèle (range par classe,
%           fov_h, fov_v, sigma_r, sigma_ang, sigma_vr, pd_near, far_rate, smoke, night...)
%     ctx : contexte d'UNE mesure du capteur à l'instant ctx.t
%       t      instant [s]
%       sp     position vraie du capteur (3x1, monde ENU) [m]
%       Rs     rotation vraie repère capteur -> monde (x = axe de visée, z vers le haut)
%       vs     vitesse du capteur (3x1) [m/s]
%       world  monde (init_world) : world_closest_points(world, t, sp), smoke_density,
%              terrain_height, world.night...
%       rs     générateur aléatoire (RandStream) à utiliser pour TOUS les tirages
%       Tk     période du capteur [s] ; lidar_pts : points simulés par objet (LiDAR)
%   Sortie
%     M : tableau de structures, une ligne par détection, dans le REPÈRE CAPTEUR :
%       r, az, el    distance [m], azimut, site [rad] mesurés (bruités)
%       sr, sa, se   écarts-types 1 sigma de r, az, el (servent à la covariance)
%       vr           vitesse radiale mesurée [m/s] (NaN si le capteur ne la mesure pas)
%       truth, class indice de l'objet vrai (0 = fausse alarme) et sa classe (évaluation)
%   La projection dans le monde (avec la pose estimée du plateau) et la covariance sont faites
%   par platform_sensor_detections : un modèle n'a pas à s'en occuper.
%
%   Modèle par défaut :
%     1. pour chaque obstacle : point le plus proche du capteur (world_closest_points) ;
%     2. visible si : dans le champ, à moins de la portée de sa classe x facteurs fumée (le long
%        de la ligne de visée) et nuit, non masqué par le relief ;
%     3. détecté avec Pd = pd_near / (1 + (r/portée)^8) ;
%        caméra événementielle : il faut aussi que l'objet défile dans l'image, ou que ses bords
%        grossissent (objet qui s'approche, caméras du tableau : champ taille) d'au moins min_ang_rate ;
%     4. bruit en (distance, azimut, site) ; stéréo : sigma_r = z^2 sigma_disp / (f b) ;
%        radar : vitesse radiale (Doppler) ; LiDAR : lidar_pts points par objet ;
%     5. fausses alarmes : Poisson (far_rate), uniformes dans le champ.
rs = ctx.rs; sp = ctx.sp; Rs = ctx.Rs; vs = ctx.vs; world = ctx.world; t = ctx.t;
M = struct('r', {}, 'az', {}, 'el', {}, 'sr', {}, 'sa', {}, 'se', {}, 'vr', {}, 'truth', {}, 'class', {});
[Cc, Vo, cls, ids] = world_closest_points(world, t, sp);
dW = Cc - sp; r = sqrt(sum(dW.^2, 1));
dS = Rs.'*dW;
az = atan2(dS(2, :), dS(1, :)); el = atan2(dS(3, :), hypot(dS(1, :), dS(2, :)));
dans = abs(az) <= c.fov_h/2 & abs(el) <= c.fov_v/2 & r > 0.5;
Rmax = c.range(max(cls, 1)).*(cls > 0);
cand = find(dans & r <= 1.3*Rmax);
for j = cand
    fac = 1 - smoke_density(world, sp, Cc(:, j))*(1 - c.smoke);
    if world.night, fac = fac*c.night; end
    Reff = Rmax(j)*fac;
    if Reff <= 0 || r(j) > 1.3*Reff, continue, end
    if strcmp(c.kind, 'event')               % ne voit que le mouvement apparent
        u = dW(:, j)/r(j); vrel = Vo(:, j) - vs;
        w = norm(cross(vrel, u))/r(j);          % défilement dans l'image
        if isfield(c, 'taille')                 % caméras du tableau : les bords d'un objet qui
            w = max(w, abs(vrel.'*u)*c.taille(cls(j))/2/r(j)^2);   % s'approche grossissent
        end
        if w < c.min_ang_rate, continue, end
    end
    if masque_relief(world, sp, Cc(:, j)), continue, end
    pd = c.pd_near/(1 + (r(j)/Reff)^8);
    if rs.rand > pd, continue, end
    npts = 1; if strcmp(c.kind, 'lidar'), npts = ctx.lidar_pts; end
    for q = 1:npts
        tgt = Cc(:, j);
        if q > 1, tgt = tgt + 0.4*rs.randn(3, 1); end   % autres points de l'objet
        M(end+1) = mesure(c, sp, Rs, vs, tgt, Vo(:, j), ids(j), cls(j), rs); %#ok<AGROW>
    end
end
% Fausses alarmes
nfa = poissrnd_(c.far_rate*ctx.Tk, rs);
for q = 1:nfa
    rr = 5 + (0.8*max(c.range) - 5)*rs.rand;
    a = (rs.rand - 0.5)*c.fov_h; e = (rs.rand - 0.5)*c.fov_v;
    tgt = sp + Rs*(rr*[cos(e)*cos(a); cos(e)*sin(a); sin(e)]);
    M(end+1) = mesure(c, sp, Rs, vs, tgt, [0; 0; 0], 0, 0, rs); %#ok<AGROW>
end
end

% -----------------------------------------------------------------------------------
function m = mesure(c, sp, Rs, vs, tgt, vo, id, cls, rs)
dW = tgt - sp; r = norm(dW);
dS = Rs.'*dW;
az = atan2(dS(2), dS(1)); el = atan2(dS(3), hypot(dS(1), dS(2)));
if isnan(c.sigma_r(3))                                % stéréo : z^2 sigma_d / (f b)
    sr = c.sigma_r(1) + r^2*c.sigma_disp/(c.focal_px*c.baseline);
else
    sr = c.sigma_r(1) + c.sigma_r(2)*r + c.sigma_r(3)*r^2;
end
sa = c.sigma_ang(1); se = c.sigma_ang(2);
rm = r + sr*rs.randn; azm = az + sa*rs.randn; elm = el + se*rs.randn;
rm = max(rm, 0.3);
if isnan(c.sigma_vr)
    vr = NaN;
else
    vr = (vo - vs).'*(dW/max(r, 1e-6)) + c.sigma_vr*rs.randn;
end
m = struct('r', rm, 'az', azm, 'el', elm, 'sr', sr, 'sa', sa, 'se', se, 'vr', vr, 'truth', id, 'class', cls);
end

function m = masque_relief(world, a, b)
u = linspace(0.05, 0.95, 8);
P = a + (b - a).*u;
m = any(P(3, :) < terrain_height(P(1, :), P(2, :), world) - 0.5);
end

function k = poissrnd_(lambda, rs)
% Tirage de Poisson sans la Statistics Toolbox (méthode de Knuth, lambda petit)
L = exp(-lambda); k = 0; p = rs.rand;
while p > L, k = k + 1; p = p*rs.rand; end
end

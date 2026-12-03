function o = make_obstacle(name, classe, forme, varargin)
%MAKE_OBSTACLE  Crée un obstacle (vérité terrain) pour world.objects.
%
%   o = make_obstacle(nom, classe, forme, 'champ', valeur, ...)
%   classe : 'terrain_arbre' | 'pylone_mat' | 'ligne' | 'drone' | 'oiseau' | 'vehicule'
%            (indices des portées de sensor_catalog)
%   forme  : 'cyl'    cylindre vertical : p = centre de la base, r = rayon, h = hauteur
%            'seg'    segment (câble, ligne électrique) : p -> p2, r = rayon
%            'sphere' petit objet (drone, oiseau) : p = centre, r = rayon
%            'box'    boîte alignée : p = centre, p2 = demi-dimensions (véhicule, engin)
%   Mouvement (champ 'motion') :
%            'static' ; 'cv' vitesse constante v ;
%            'loiter' cercle : mp = [xc yc rayon omega] (z reste p(3)) ;
%            'wander' vitesse v + oscillation latérale : mp = [amplitude, période, phase, 0]
%   Les objets mobiles sont TOUS plus lents que l'essaim (consigne : |v| < 13,9 m/s).
classes = {'terrain_arbre', 'pylone_mat', 'ligne', 'drone', 'oiseau', 'vehicule'};
o.name = name;
o.class = find(strcmp(classes, classe));
if isempty(o.class), error('make_obstacle:classe', 'Classe inconnue : %s', classe); end
o.class_name = classe;
o.shape = forme;
o.p = [0; 0; 0]; o.p2 = [0; 0; 0]; o.r = 0.5; o.h = 0;
o.motion = 'static'; o.v = [0; 0; 0]; o.mp = [0 0 0 0];
for k = 1:2:numel(varargin)
    o.(varargin{k}) = varargin{k + 1};
end
o.p = o.p(:); o.p2 = o.p2(:); o.v = o.v(:);
o.dynamic = ~strcmp(o.motion, 'static');
if o.dynamic && norm(o.v(1:2)) >= 50/3.6
    warning('make_obstacle:vitesse', '%s : %.1f m/s, plus rapide que l''essaim (13,9 m/s).', ...
        name, norm(o.v(1:2)));
end
end

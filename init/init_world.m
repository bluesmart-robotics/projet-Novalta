function world = init_world(env, varargin)
%INIT_WORLD  Environnement vu par les capteurs : terrain + obstacles (HYPOTHÈSES de travail).
%
%   world = init_world()                       zone de dépose (S1) : terrain doux + boîtes
%   world = init_world('foret')                forêt (incendie) : arbres, ligne HT, mât, panache
%   world = init_world('foret_chantier')       scénario unique Novalta (16/12) : même forêt et même
%                                              ligne HT, sans panache, puis chantier dans la
%                                              clairière (x ≈ 700 m) : grues, bâtiment, engins
%   world = init_world('montagne')             relief marqué, ligne HT dans la vallée, mât au sommet
%   world = init_world('mer')                  mer plate : navire lent, éolienne en mer
%   world = init_world(env, 'smoke', 0.6, 'night', 1, 'seed', 3, 'trees', 200)
%
%   Couloir de mission commun aux environnements : l'essaim vole vers l'Est le long de y = 0,
%   de x = -300 à x = +800 m. Pas d'environnement urbain (consigne).
%
%   terrain : z = z0 + somme_k h_k exp(-((x-x_k)^2 + (y-y_k)^2) / (2 s_k^2))
%   boxes   : [xmin xmax ymin ymax zmin zmax] (vus par le LiDAR de la charge, scénario S1)
%   objects : obstacles statiques et mobiles (make_obstacle) vus par les capteurs des drones
%   smoke   : niveau de fumée global [0-1] ; smoke_zones : panaches [xc yc rayon densité z_sommet]
%   night   : 1 de nuit (portée des caméras visibles réduite, thermique inchangée)
if nargin < 1 || isempty(env), env = 'depose'; end
opt = struct('smoke', 0, 'night', 0, 'seed', 1, 'trees', 250);
for k = 1:2:numel(varargin), opt.(varargin{k}) = varargin{k + 1}; end
rng_old = rng; rng(opt.seed);

world.env = lower(env);
world.z0 = 0;
world.hills = zeros(0, 4);
world.boxes = zeros(0, 6);
world.march_step = 0.5;   % pas de recherche de l'intersection rayon / terrain [m]
world.smoke = opt.smoke;
world.smoke_zones = zeros(0, 5);
world.night = opt.night;
obj = {};

switch world.env
    case {'depose', 'drop'}
        % Zone de dépose plate autour de l'origine, collines douces au-delà de ~80 m,
        % quelques boîtes près de la zone de dépose (LiDAR et ToF de la charge).
        world.hills = [ 120,    40,   18,   35;
                        -90,  -110,   25,   45;
                         60,  -150,   12,   30;
                       -140,    90,   20,   40];
        world.boxes = [ 18,   28,  -20,  -10,   0,   8;     % bâtiment de chantier
                       -13,  -12,    7,    8,   0,  12;     % arbre / poteau
                       3.4,  3.8, -0.2,  0.2,   0,  10;     % poteau près de la charge (ToF)
                        -6,   -4,   -3,   -1,   0, 1.5];    % caisse au sol
    case {'foret', 'foret_chantier'}
        world.hills = [ 200,   250,  30,  150;
                        500,  -300,  40,  200;
                       -100,  -200,  20,  120];
        % Canopée : arbres de 15 à 30 m répartis dans le couloir (hors clairière de dépose)
        for k = 1:opt.trees
            x = -300 + 1100*rand; y = -200 + 400*rand;
            if hypot(x - 700, y) < 40, continue, end         % clairière de dépose (x = 700)
            z = terrain_height(x, y, world);
            obj{end+1} = make_obstacle(sprintf('arbre_%d', k), 'terrain_arbre', 'cyl', ...
                'p', [x; y; z], 'r', 2 + 2*rand, 'h', 15 + 15*rand); %#ok<AGROW>
        end
        obj = [obj, ligne_HT(400, [-275 25 325], world, 38)];   % pylône à 25 m du trajet, portée qui coupe le couloir
        obj{end+1} = make_obstacle('mat_telecom', 'pylone_mat', 'cyl', ...
            'p', [250; -40; terrain_height(250, -40, world)], 'r', 1.0, 'h', 70);
        obj{end+1} = make_obstacle('engin_forestier', 'vehicule', 'box', ...
            'p', [300; 60; terrain_height(300, 60, world) + 2], 'p2', [4; 1.5; 2], ...
            'motion', 'cv', 'v', [0; -3; 0]);
        world.smoke_zones = [560, 30, 70, 0.8, 150];          % panache de l'incendie
        if strcmp(world.env, 'foret_chantier')
            world.smoke_zones = zeros(0, 5);                   % fumée hors étude (Novalta 16/12)
            obj = [obj, chantier_(700, world)];
        end
    case 'montagne'
        world.hills = [ 150,   250, 160, 140;                  % crête au Nord du couloir
                        150,  -260, 140, 140;                  % crête au Sud : vallée le long de y = 0
                        650,     0, 110,  90;                  % sommet sur le trajet
                       -200,     0,  40, 120];
        obj = [obj, ligne_HT(380, [-250 30 300], world, 25)];   % ligne qui traverse la vallée
        obj{end+1} = make_obstacle('mat_sommet', 'pylone_mat', 'cyl', ...
            'p', [650; 15; terrain_height(650, 15, world)], 'r', 1.5, 'h', 40);
        for k = 1:60                                           % arbres épars en fond de vallée
            x = -300 + 1100*rand; y = -120 + 240*rand;
            obj{end+1} = make_obstacle(sprintf('arbre_%d', k), 'terrain_arbre', 'cyl', ...
                'p', [x; y; terrain_height(x, y, world)], 'r', 2 + rand, 'h', 10 + 10*rand); %#ok<AGROW>
        end
        obj{end+1} = make_obstacle('camion_chantier', 'vehicule', 'box', ...
            'p', [100; -20; terrain_height(100, -20, world) + 1.8], 'p2', [5; 1.3; 1.8], ...
            'motion', 'cv', 'v', [6; 0; 0]);
    case 'mer'
        obj{end+1} = make_obstacle('eolienne_mat', 'pylone_mat', 'cyl', ...
            'p', [450; 35; 0], 'r', 3, 'h', 110);
        obj{end+1} = make_obstacle('navire_coque', 'vehicule', 'box', ...
            'p', [200; -80; 5], 'p2', [30; 6; 5], 'motion', 'cv', 'v', [0; 4; 0]);
        obj{end+1} = make_obstacle('navire_mat', 'pylone_mat', 'cyl', ...
            'p', [200; -80; 10], 'r', 0.5, 'h', 25, 'motion', 'cv', 'v', [0; 4; 0]);
    otherwise
        rng(rng_old);
        error('init_world:env', 'Environnement inconnu : %s (depose, foret, foret_chantier, montagne, mer)', env);
end
rng(rng_old);
world.objects = [obj{:}];
if isempty(world.objects)
    world.objects = make_obstacle('vide', 'terrain_arbre', 'sphere', 'p', [0; 0; -1e4], 'r', 0);
    world.objects(1) = [];
end
world = prepare_world_arrays(world);
end

% -----------------------------------------------------------------------------------
function obj = chantier_(xc, world)
% Chantier dans la clairière centrée en (xc, 0) (hyp. de géométrie) : une grue à tour sur la route
% (mât de 60 m, flèche de 40 m orientée Nord-Sud à 52 m du sol, hors trajet après la flèche), une
% seconde grue à l'écart, un bâtiment en construction et deux engins. Pas de classe « bâtiment » au
% catalogue : le bâtiment et les engins sont de classe « véhicule » (objet conséquent).
obj = {};
z = @(x, y) terrain_height(x, y, world);
obj{end+1} = make_obstacle('grue_1_mat', 'pylone_mat', 'cyl', 'p', [xc - 5; 4; z(xc - 5, 4)], 'r', 1.0, 'h', 60);
obj{end+1} = make_obstacle('grue_1_fleche', 'pylone_mat', 'seg', 'p', [xc - 5; 4; z(xc - 5, 4) + 52], ...
    'p2', [xc - 5; 44; z(xc - 5, 4) + 52], 'r', 0.8);
obj{end+1} = make_obstacle('grue_2_mat', 'pylone_mat', 'cyl', 'p', [xc + 25; -28; z(xc + 25, -28)], 'r', 1.0, 'h', 55);
obj{end+1} = make_obstacle('batiment', 'vehicule', 'box', 'p', [xc + 15; 18; z(xc + 15, 18) + 9], 'p2', [10; 6; 9]);
obj{end+1} = make_obstacle('pelleteuse', 'vehicule', 'box', 'p', [xc - 15; -12; z(xc - 15, -12) + 1.8], 'p2', [4; 1.5; 1.8]);
obj{end+1} = make_obstacle('camion_toupie', 'vehicule', 'box', 'p', [xc + 30; 10; z(xc + 30, 10) + 1.8], ...
    'p2', [4; 1.3; 1.8], 'motion', 'cv', 'v', [0; -2; 0]);
end

function obj = ligne_HT(x, ys, world, h_cond)
% Ligne haute tension orientée Nord-Sud en x : pylônes en ys et 3 conducteurs par portée.
% h_cond : hauteur des conducteurs au-dessus du sol aux pylônes [m] (flèche négligée).
obj = {};
for k = 1:numel(ys)
    z = terrain_height(x, ys(k), world);
    obj{end+1} = make_obstacle(sprintf('pylone_%d', k), 'pylone_mat', 'cyl', ...
        'p', [x; ys(k); z], 'r', 3, 'h', h_cond + 6); %#ok<AGROW>
end
for k = 1:numel(ys) - 1
    za = terrain_height(x, ys(k), world) + h_cond; zb = terrain_height(x, ys(k + 1), world) + h_cond;
    for c = -1:1
        obj{end+1} = make_obstacle(sprintf('conducteur_%d_%d', k, c + 2), 'ligne', 'seg', ...
            'p', [x + 4*c; ys(k); za], 'p2', [x + 4*c; ys(k + 1); zb], 'r', 0.015); %#ok<AGROW>
    end
end
end

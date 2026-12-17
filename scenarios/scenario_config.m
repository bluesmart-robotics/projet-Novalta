function cfg = scenario_config(nom, varargin)
%SCENARIO_CONFIG  Configuration des scénarios de perception (à passer à run_perception_scenario).
%
%   cfg = scenario_config('SU')                         SCÉNARIO UNIQUE (Novalta 16/12) : forêt, ligne HT,
%                                                       puis arrivée sur le chantier ; jour, sans fumée
%   cfg = scenario_config('S2')                         pylône et lignes HT en croisière (forêt)
%   cfg = scenario_config('S3')                         drone intrus lent (montagne)
%   cfg = scenario_config('S3b')                        vol d'oiseaux (mer)
%   cfg = scenario_config(nom, 'arch', 'C', 'smoke', 0.7, 'night', 1, 'filter', 'imm', ...)
%   Options communes : arch ('C'), smoke (0), night (0), filter (selon scénario), lidar360 (0),
%   nav (1 : pose du plateau estimée IMU + GNSS ; 0 : pose vraie),
%   seed (7, bruit capteurs), assoc ('gnn'), mode ('central'), figures (true),
%   scene ([] : géométrie nominale ; entier : tirage de la géométrie, cap de l'intrus en S3,
%   oiseaux en S3b, pour les campagnes Monte-Carlo), lidar_model ('' : modèle du catalogue ;
%   'sensor_model_rsim' : LiDAR à grille simulés par RSim, docs\rsim.md).
%   Les constantes propres à chaque scénario sont ci-dessous.
o = struct('arch', 'C', 'smoke', 0, 'night', 0, 'filter', '', 'lidar360', 0, 'nav', 1, ...
    'seed', 7, 'assoc', 'gnn', 'mode', 'central', 'scene', [], 'figures', true, 'lidar_model', '');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
V_ESSAIM = 50/3.6;
% Altitudes : centre du PLATEAU porte-capteurs (la charge). Valeurs = ancienne altitude des drones
% - 1,2 m (h_drones, init_platform), pour garder l'enveloppe de collision au même endroit.
switch upper(nom)
    case 'SU'
        % Scénario unique : même départ, même altitude et même ligne HT que S2 (x = 400 m),
        % puis le plateau continue jusqu'au chantier de la clairière (x = 700 m) : grue dont la
        % flèche coupe la route (menace), bâtiment, engins (sous la trajectoire). Jour, sans fumée.
        % Ajout [RK] 16/12 : un grand arbre en lisière (46 m, hyp.) dépasse la canopée sur la route,
        % pour évaluer l'identification « arbre » exigée par Novalta (les autres arbres sont sous
        % la tranche de vol).
        ALTITUDE = 51.8; DEPART = [100; 0]; DUREE = 48;
        w0 = init_world('foret_chantier');
        arbre = make_obstacle('grand_arbre', 'terrain_arbre', 'cyl', 'p', [560; -6; terrain_height(560, -6, w0)], ...
            'r', 3, 'h', 46);
        cfg = struct('name', 'SU_foret_chantier', 'env', 'foret_chantier', 'objects', arbre, ...
            'center', DEPART, 'h', ALTITUDE, 'T', DUREE, 'filter', 'cv');
    case 'S2'
        % Le plateau traverse la forêt à une altitude qui coupe la ligne HT (conducteurs ~52 m,
        % une portée coupe le couloir ; un pylône passe à 25 m du trajet : quasi-collision).
        ALTITUDE = 51.8; DEPART = [100; 0]; DUREE = 28;
        cfg = struct('name', 'S2_pylone', 'env', 'foret', 'objects', [], ...
            'center', DEPART, 'h', ALTITUDE, 'T', DUREE, 'filter', 'cv');
    case 'S3'
        % Drone tiers (10 m/s) arrivant du Nord en route de collision + drone en attente à
        % l'écart (ne doit pas déclencher d'alerte). Vallée, fond ~35 m.
        ALTITUDE = 98.8; DEPART = [0; 0]; DUREE = 30; T_COLLISION = 20; V_INTRUS = 10;
        xc = DEPART(1) + V_ESSAIM*T_COLLISION;
        cap = -pi/2;                                    % arrive du Nord
        if ~isempty(o.scene), rs = RandStream('mt19937ar', 'Seed', o.scene); cap = cap + (pi/3)*(2*rs.rand - 1); end
        vi = V_INTRUS*[cos(cap); sin(cap); 0];
        intrus = make_obstacle('drone_intrus', 'drone', 'sphere', 'r', 0.6, ...
            'p', [xc; 0; ALTITUDE - 1] - vi*T_COLLISION, 'motion', 'cv', 'v', vi);
        attente = make_obstacle('drone_attente', 'drone', 'sphere', 'r', 0.6, ...
            'p', [250; 90; ALTITUDE + 5], 'motion', 'loiter', 'mp', [250 60 30 0.2]);
        cfg = struct('name', 'S3_intrus', 'env', 'montagne', 'objects', [intrus, attente], ...
            'center', DEPART, 'h', ALTITUDE, 'T', DUREE, 'filter', 'imm');
    case 'S3B'
        % Huit goélands (6 à 12 m/s, trajectoires sinueuses) croisent ou longent la route ;
        % mât d'éolienne à 35 m du trajet (quasi-collision).
        ALTITUDE = 58.8; DEPART = [0; 0]; DUREE = 35; NB_OISEAUX = 8; GRAINE = 4;
        if ~isempty(o.scene), GRAINE = o.scene; end
        rs = RandStream('mt19937ar', 'Seed', GRAINE);
        oiseaux = [];
        for k = 1:NB_OISEAUX
            tc = 8 + 22*rs.rand;
            xc = DEPART(1) + V_ESSAIM*tc + 40*(rs.rand - 0.5);
            cap = 2*pi*rs.rand; v = 6 + 6*rs.rand;
            vel = v*[cos(cap); sin(cap); 0];
            p0 = [xc; 25*(rs.rand - 0.5); ALTITUDE - 3 + 6*rs.rand] - vel*tc;
            oiseaux = [oiseaux, make_obstacle(sprintf('goeland_%d', k), 'oiseau', 'sphere', 'r', 0.4, ...
                'p', p0, 'motion', 'wander', 'v', vel, 'mp', [2 + 3*rs.rand, 6 + 4*rs.rand, 2*pi*rs.rand, 0])]; %#ok<AGROW>
        end
        cfg = struct('name', 'S3b_oiseaux', 'env', 'mer', 'objects', oiseaux, ...
            'center', DEPART, 'h', ALTITUDE, 'T', DUREE, 'filter', 'imm');
    otherwise
        error('scenario_config:nom', 'Scénario inconnu : %s (SU, S2, S3, S3b)', nom);
end
cfg.assoc = o.assoc; cfg.mode = o.mode;
cfg.arch = o.arch; cfg.lidar360 = o.lidar360; cfg.nav = o.nav; cfg.V = V_ESSAIM; cfg.seed = o.seed;
cfg.world_opt = {'smoke', o.smoke, 'night', o.night};
cfg.figures = o.figures;
cfg.lidar_model = o.lidar_model;
if ~isempty(o.filter), cfg.filter = o.filter; end
suffixe = '';
if o.smoke > 0, suffixe = [suffixe sprintf('_fumee%02.0f', 10*o.smoke)]; end
if o.night, suffixe = [suffixe '_nuit']; end
cfg.name = [cfg.name suffixe];
end
function T = compare_rsim(varargin)
%COMPARE_RSIM  Concordance des LiDAR : modèle MATLAB (sensor_model_lidar_raycast) contre RSim, sur une
%   scène de boîtes vue par les deux simulateurs.
%
%   compare_rsim('export')      écrit rsim\compare_rsim.json et affiche la commande RSim à lancer
%   T = compare_rsim()          compare (RSim lancé avec ce fichier) ; table T et affichage
%   Options : 'arch' ('LIDAR_AIRY+lidar_rs_m1p+lidar_rs_em4' : dôme, MEMS frontal, SPAD frontal),
%             'file' (<racine>\rsim\compare_rsim.json)
%
%   Scène : plateau immobile à 50 m, cap Est ; 3 boîtes aux bornes entières (mât 2 x 2 x 16 m à 30 m,
%   engin 6 x 4 x 2 m à 22 m, « drone » de 1 m à 46 m), une classe chacune. Les deux modèles tirent
%   la même grille ; ici sans fausse alarme, sans divergence (BEAM_DIV = 0) et sans sous-échantillonnage
%   (max_rays_obj = Inf) : le nombre d'impacts par boîte doit être le même (au rayon rasant près).
%   T : capteur, objet, classe, impacts MATLAB, impacts RSim, écart.
o = struct('arch', 'LIDAR_AIRY+lidar_rs_m1p+lidar_rs_em4', 'file', '', 'mode', 'compare');
args = varargin;
if ~isempty(args) && strcmpi(args{1}, 'export'), o.mode = 'export'; args = args(2:end); end
for k = 1:2:numel(args), o.(args{k}) = args{k + 1}; end
if isempty(o.file)
    o.file = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'rsim', 'compare_rsim.json');
end

% ------------------------------------------------------------------ scène commune
objs = [make_obstacle('mat', 'pylone_mat', 'box', 'p', [30; -6; 48], 'p2', [1; 1; 8]), ...
    make_obstacle('engin', 'vehicule', 'box', 'p', [22; 8; 45], 'p2', [3; 2; 1]), ...
    make_obstacle('bloc', 'drone', 'box', 'p', [45.5; 0.5; 52.5], 'p2', [0.5; 0.5; 0.5])];
world = struct('env', 'compare_rsim', 'z0', -1000, 'hills', zeros(0, 4), 'boxes', zeros(0, 6), ...
    'march_step', 0.5, 'smoke', 0, 'smoke_zones', zeros(0, 5), 'night', 0, 'objects', objs);
world = prepare_world_arrays(world);
pp = [0; 0; 50]; Rbw = eye(3);                       % plateau : cap Est, à plat

C = sensor_catalog();
A = sensor_architecture(o.arch);
for s = 1:numel(A.mounts)                             % conditions idéales pour comparer les géométries
    f = A.mounts(s).sensor;
    C.(f).far_rate = 0; C.(f).beam_div = 0; C.(f).max_rays_obj = Inf; C.(f).min_pts = 1;
end
if strcmp(o.mode, 'export')
    export_rsim(o.arch, 'file', o.file, 'objects', objs, 'catalog', C);
    T = [];
    return
end

% ------------------------------------------------------------------ impacts par boîte
lignes = {};
for s = 1:numel(A.mounts)
    m = A.mounts(s); c = C.(m.sensor);
    if ~isfield(c, 'res_az'), continue, end
    Rm = [cos(m.yaw) -sin(m.yaw) 0; sin(m.yaw) cos(m.yaw) 0; 0 0 1] * ...
        [cos(-m.pitch) 0 sin(-m.pitch); 0 1 0; -sin(-m.pitch) 0 cos(-m.pitch)];
    ctx = struct('t', 0, 'sp', pp + Rbw*m.r(:), 'Rs', Rbw*Rm, 'vs', [0; 0; 0], 'world', world, ...
        'rs', RandStream('mt19937ar', 'Seed', 1), 'Tk', 1/c.rate, 'lidar_pts', 1, ...
        'pp', pp, 'Rbw', Rbw, 'mount', m, 'mount_index', s);
    Mm = sensor_model_lidar_raycast(c, ctx);
    nom = rsim_sensor_name(m.sensor, s);
    F = rsim_lidar_frame(nom, 'Charge', pp, Rbw, 1/c.rate);
    for j = 1:numel(objs)
        k = find([Mm.truth] == j, 1);
        n_matlab = 0;
        if ~isempty(k), n_matlab = Mm(k).n_hits; end
        n_rsim = sum(F.cls == objs(j).class);
        lignes(end+1, :) = {nom, objs(j).name, objs(j).class_name, n_matlab, n_rsim, n_rsim - n_matlab}; %#ok<AGROW>
    end
end
T = cell2table(lignes, 'VariableNames', {'capteur', 'objet', 'classe', 'impacts_matlab', 'impacts_rsim', 'ecart'});
disp(T)
end

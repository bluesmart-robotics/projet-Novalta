function T = identification_benchmark(varargin)
%IDENTIFICATION_BENCHMARK  Identification des menaces par architecture et par méthode de fusion.
%
%   T = identification_benchmark()
%   T = identification_benchmark('archs', {'V8', 'V8_AXE'}, 'scenario', 'SU')
%   Pour chaque architecture : une simulation de la chaîne complète (run_perception_scenario,
%   pose estimée IMU + GNSS, suivi GNN), puis, SUR LES MÊMES DÉTECTIONS, plusieurs variantes
%   d'identification (option 'variantes') :
%     'pisteur_guidee'   classe dans le pisteur (trackerGNN, fusion de classe Bayes) ; étiquette
%                        caméra portée par l'objet mesuré en distance que croise son rayon
%                        (classification guidée par le LiDAR) : défaut depuis 16/12 ;
%     'pisteur_groupe'   classe dans le pisteur ; étiquettes du groupe 3D (caméra mono comprise) ;
%     'posteriori_groupe' identité fusionnée après le suivi (version du 09/12).
%   Métriques (identification_metrics) : menaces identifiées, à >= 40 m de la charge, avec une
%   mauvaise classe confirmée ; et (perception_metrics) fausses alertes, fausses pistes.
%   Résultats : evaluation\<nom>\<nom>.csv. Options : 'archs' ({'V8', 'V8_AXE', 'V1'}),
%   'scenario' (exigences().scenario), 'variantes', 'nom' ('identification'), 'save' (true).
o = struct('archs', {{'V8', 'V8_AXE', 'V1'}}, 'scenario', exigences().scenario, ...
    'variantes', {{'pisteur_guidee', 'pisteur_groupe', 'posteriori_groupe'}}, ...
    'nom', 'identification', 'save', true, 'verbose', true);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
P = identification_params();
lignes = {};
for a = o.archs(:).'
    cfg = scenario_config(o.scenario, 'arch', a{1});
    cfg.figures = false; cfg.verbose = false; cfg.name = [cfg.name '_' a{1}];
    R = run_perception_scenario(cfg);
    env = collision_envelope(R.PF);
    for v = o.variantes(:).'
        switch v{1}
            case 'pisteur_guidee',    cf = 'toolbox'; cm = 'guidee'; me = 'pisteur';
            case 'pisteur_groupe',    cf = 'toolbox'; cm = 'groupe'; me = 'pisteur';
            case 'posteriori_groupe', cf = 'aucune';  cm = 'groupe'; me = 'a_posteriori';
            otherwise, error('identification_benchmark:variante', 'Variante inconnue : %s', v{1});
        end
        opt = struct('z_min', env.z_bas - 3, 'r_max', 250, 'center', @(t) platform_state(R.PF, t), ...
            't1', cfg.T, 'class_fusion', cf, 'cam_mode', cm, 'filter', cfg.filter);
        TR = run_tracker(R.D, opt);
        TI = identifier_pistes(TR, P, me);
        M = perception_metrics(R.D, TR, R.PF, R.world, false);
        I = identification_metrics(M, TI, R.world, R.PF, P, false);
        dmin = min([I.menaces.d_id]);
        lignes(end+1, :) = {a{1}, v{1}, I.n, I.n_id, I.n_ok, I.n_faux, dmin, ...
            M.fausses_alertes_pistes, M.fausses_pistes, M.cpu_ms}; %#ok<AGROW>
        if o.verbose
            fprintf('%-8s %-18s identifiées %d/%d, à >= %g m : %d, mauvaise classe : %d | fausses alertes %d, fausses pistes %d, %.0f ms/pas\n', ...
                a{1}, v{1}, I.n_id, I.n, P.d_exig, I.n_ok, I.n_faux, M.fausses_alertes_pistes, M.fausses_pistes, M.cpu_ms);
            for m = I.menaces
                fprintf('    %-16s %-13s d_id = %6.1f m %s\n', m.name, m.classe, m.d_id, m.via);
            end
        end
    end
end
T = cell2table(lignes, 'VariableNames', {'arch', 'variante', 'menaces', 'identifiees', 'identifiees_40m', ...
    'mauvaise_classe', 'd_id_min', 'fausses_alertes', 'fausses_pistes', 'calcul_ms_pas'});
if o.save
    dossier = fullfile(fileparts(mfilename('fullpath')), o.nom);
    if ~isfolder(dossier), mkdir(dossier); end
    writetable(T, fullfile(dossier, [o.nom '_' o.scenario '.csv']), 'Delimiter', ';');
end
if o.verbose, disp(T); end
end

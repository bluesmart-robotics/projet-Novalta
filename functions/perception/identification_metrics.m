function I = identification_metrics(M, TI, world, PF, P, afficher)
%IDENTIFICATION_METRICS  Identification des menaces : instant, distance et classe retenue.
%
%   I = identification_metrics(M, TI, world, PF, P, afficher)
%   M : perception_metrics (liste des menaces) ; TI : identifier_pistes ; P : identification_params.
%   Par menace (objet réel qui entre dans l'enveloppe du plateau) :
%     t_id     premier instant où une piste de cet objet a p_max >= P.p_seuil ET la bonne classe
%     d_id     distance horizontale du centre du plateau à cette piste à t_id [m]
%     ok_id    identifiée à au moins P.d_exig m de la charge (exigence Novalta)
%     t_faux   premier instant où une piste de cet objet est confirmée avec une MAUVAISE classe
%     via      'pylône' pour un conducteur de ligne HT : identifié quand un de ses deux pylônes
%              l'est (câbles déduits des pylônes, Novalta) ; d_id = distance au conducteur
%   I.menaces (struct) ; I.n, I.n_id, I.n_ok, I.n_faux (nombres) ; I.taux_ok = n_ok / n.
%   Vérité d'une piste (depuis le 16/12) : objet le plus proche de sa position à moins de
%   D_ASSOC = 5 m (association GÉOMÉTRIQUE, comme perception_metrics). L'attribut « truth » du
%   pisteur (détection d'origine) n'est plus utilisé : une piste qui a changé d'objet le gardait.
if nargin < 6, afficher = true; end
O = world.objects;
mm = M.menaces;
D_ASSOC = 5;
for k = 1:numel(TI.tracks)                       % vérité géométrique de chaque piste
    for q = 1:numel(TI.tracks{k})
        [Cq, ~, ~, idq] = world_closest_points(world, TI.t(k), TI.tracks{k}(q).pos(:));
        [dmin, iq] = min(sqrt(sum((Cq - TI.tracks{k}(q).pos(:)).^2, 1)));
        j = 0; if ~isempty(dmin) && dmin <= D_ASSOC, j = idq(iq); end
        TI.tracks{k}(q).truth = j;
    end
end
I.menaces = struct('id', {}, 'name', {}, 'classe', {}, 't_id', {}, 'd_id', {}, 'classe_id', {}, ...
    'ok_id', {}, 't_faux', {}, 'via', {});
for i = 1:numel(mm)
    j = mm(i).id;
    [t_id, d_id, cl_id, t_faux] = premiere_identification(TI, j, O(j).class, P, PF);
    via = '';
    % Ligne HT : identifiée par ses pylônes (Novalta : câbles déduits des pylônes). Le conducteur
    % « conducteur_k_c » est porté par « pylone_k » et « pylone_k+1 » (init_world, ligne_HT).
    tok = regexp(O(j).name, '^conducteur_(\d+)_\d+$', 'tokens', 'once');
    if strcmp(O(j).class_name, 'ligne') && ~isempty(tok)
        k0 = str2double(tok{1}); t_id = NaN; d_id = NaN; cl_id = 0; via = 'pylône';
        for kp = [k0, k0 + 1]
            jp = find(strcmp({O.name}, sprintf('pylone_%d', kp)), 1);
            if isempty(jp), continue, end
            tp = premiere_identification(TI, jp, O(jp).class, P, PF);
            if ~isnan(tp) && (isnan(t_id) || tp < t_id), t_id = tp; cl_id = O(j).class; end
        end
        if ~isnan(t_id)                         % distance au conducteur à cet instant
            c = platform_state(PF, t_id);
            cp = obstacle_closest_point(O(j), t_id, c);
            d_id = hypot(cp(1) - c(1), cp(2) - c(2));
        end
    end
    I.menaces(end + 1) = struct('id', j, 'name', mm(i).name, 'classe', O(j).class_name, ...
        't_id', t_id, 'd_id', d_id, 'classe_id', cl_id, ...
        'ok_id', ~isnan(t_id) && d_id >= P.d_exig, 't_faux', t_faux, 'via', via); %#ok<AGROW>
end
I.n = numel(I.menaces);
I.n_id = nnz(~isnan([I.menaces.t_id]));
I.n_ok = nnz([I.menaces.ok_id]);
I.n_faux = nnz(~isnan([I.menaces.t_faux]));
I.taux_ok = I.n_ok / max(I.n, 1);
if afficher
    fprintf('Identification : %d/%d menaces identifiées, %d à >= %g m de la charge, %d avec mauvaise classe confirmée\n', ...
        I.n_id, I.n, I.n_ok, P.d_exig, I.n_faux);
    for m = I.menaces
        fprintf('  %-18s %-13s identifiée à %6.2f s, d = %6.1f m, OK40 = %d %s\n', m.name, m.classe, m.t_id, m.d_id, m.ok_id, ...
            ifelse_(isempty(m.via), '', ['(par ' m.via ')']));
    end
end
end

function [t_id, d_id, cl_id, t_faux] = premiere_identification(TI, j, cv, P, PF)
% premier instant où une piste de l'objet j a p_max >= P.p_seuil et la bonne classe cv
t_id = NaN; d_id = NaN; cl_id = 0; t_faux = NaN;
for k = 1:numel(TI.tracks)
    for q = 1:numel(TI.tracks{k})
        a = TI.tracks{k}(q);
        if a.truth ~= j || a.p_max < P.p_seuil, continue, end
        if a.classe_hat == cv
            if isnan(t_id)
                c = platform_state(PF, TI.t(k));
                t_id = TI.t(k); cl_id = a.classe_hat;
                d_id = hypot(a.pos(1) - c(1), a.pos(2) - c(2));
            end
        elseif isnan(t_faux)
            t_faux = TI.t(k);
        end
    end
    if ~isnan(t_id) && ~isnan(t_faux), break, end
end
end

function s = ifelse_(c, a, b)
if c, s = a; else, s = b; end
end

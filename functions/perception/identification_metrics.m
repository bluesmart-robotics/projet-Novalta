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
%   I.menaces (struct) ; I.n, I.n_id, I.n_ok, I.n_faux (nombres) ; I.taux_ok = n_ok / n.
if nargin < 6, afficher = true; end
O = world.objects;
mm = M.menaces;
I.menaces = struct('id', {}, 'name', {}, 'classe', {}, 't_id', {}, 'd_id', {}, 'classe_id', {}, ...
    'ok_id', {}, 't_faux', {});
for i = 1:numel(mm)
    j = mm(i).id; cv = O(j).class;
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
    I.menaces(end + 1) = struct('id', j, 'name', mm(i).name, 'classe', O(j).class_name, ...
        't_id', t_id, 'd_id', d_id, 'classe_id', cl_id, ...
        'ok_id', ~isnan(t_id) && d_id >= P.d_exig, 't_faux', t_faux); %#ok<AGROW>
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
        fprintf('  %-18s %-13s identifiée à %6.2f s, d = %6.1f m, OK40 = %d\n', m.name, m.classe, m.t_id, m.d_id, m.ok_id);
    end
end
end

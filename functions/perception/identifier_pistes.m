function TI = identifier_pistes(TR, P)
%IDENTIFIER_PISTES  Fusion d'identité par piste : somme des log-vraisemblances (naïve Bayes).
%
%   TI = identifier_pistes(TR, P)
%   TR : suivi (run_tracker) avec TR.cl_pos, TR.cl_ll, TR.cl_taille (détections étiquetées,
%   identifier_detections appelé avant run_tracker). P : identification_params.
%   À chaque pas, chaque piste confirmée est rattachée au groupe de détections le plus proche
%   (distance < P.gate). Sa log-vraisemblance cumulée par classe L reçoit celle du groupe :
%       L(c) = somme sur les pas de log P(étiquettes du groupe | c)
%   Probabilité a posteriori p = softmax(L), prior uniforme.
%   Hypothèse naïve Bayes : observations indépendantes (optimiste, car les erreurs de deux pas
%   consécutifs sont corrélées ; voir docs\identification.md).
%   TI.t (K x 1) ; TI.tracks{k} : struct array (id, pos, truth, classe_hat, p_max, p (1 x K), taille).
%   Limite : l'identité est fusionnée a posteriori ; elle n'entre pas dans l'association du pisteur.
if ~isfield(TR, 'cl_ll')
    error('identifier_pistes:absent', 'TR sans cl_ll : appeler identifier_detections avant run_tracker.');
end
K = P.K; nk = numel(TR.t);
TI.t = TR.t; TI.tracks = cell(nk, 1);
L = containers.Map('KeyType', 'double', 'ValueType', 'any');    % id -> 1 x K
Tt = containers.Map('KeyType', 'double', 'ValueType', 'any');   % id -> [somme des tailles, nombre]
for k = 1:nk
    S = TR.tracks{k};
    out = struct('id', {}, 'pos', {}, 'truth', {}, 'classe_hat', {}, 'p_max', {}, 'p', {}, 'taille', {});
    pc = TR.cl_pos{k}; ll = TR.cl_ll{k}; tc = TR.cl_taille{k};
    for q = 1:numel(S)
        id = double(S(q).id);
        if ~isKey(L, id), L(id) = zeros(1, K); Tt(id) = [0 0]; end
        if ~isempty(pc)
            [dm, i] = min(sqrt(sum((pc - S(q).pos).^2, 2)));
            if dm <= P.gate
                L(id) = L(id) + ll(i, :);
                if isfinite(tc(i))
                    v = Tt(id); Tt(id) = [v(1) + tc(i), v(2) + 1];
                end
            end
        end
        Lq = L(id);
        p = exp(Lq - max(Lq)); p = p / sum(p);
        [pm, ic] = max(p);
        tv = Tt(id); taille = NaN;
        if tv(2) > 0, taille = tv(1) / tv(2); end
        out(end + 1) = struct('id', id, 'pos', S(q).pos, 'truth', S(q).truth, 'classe_hat', ic, ...
            'p_max', pm, 'p', p, 'taille', taille); %#ok<AGROW>
    end
    TI.tracks{k} = out;
end
end

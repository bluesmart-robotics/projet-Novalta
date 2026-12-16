function TI = identifier_pistes(TR, P, methode)
%IDENTIFIER_PISTES  Identité de chaque piste confirmée.
%
%   TI = identifier_pistes(TR, P)              méthode par défaut : 'pisteur' si les pistes portent
%                                              des probabilités de classe (run_tracker, fusion de
%                                              classe de la toolbox), sinon 'a_posteriori'
%   TI = identifier_pistes(TR, P, methode)
%   'pisteur' (défaut depuis 16/12) : probabilités de classe calculées par trackerGNN
%     (ClassFusionMethod 'Bayes') ; la classe entre dans l'association, donc une piste ne
%     reprend plus un objet d'une autre classe ; taille : groupe le plus proche (< P.gate) ;
%   'a_posteriori' (version du 09/12, option) :
%   TR : suivi (run_tracker) avec TR.cl_pos, TR.cl_ll, TR.cl_taille (détections étiquetées,
%   identifier_detections appelé avant run_tracker). P : identification_params.
%   À chaque pas, chaque piste confirmée est rattachée au groupe de détections le plus proche
%   (distance < P.gate). Sa log-vraisemblance cumulée par classe L reçoit celle du groupe :
%       L(c) = somme sur les pas de log P(étiquettes du groupe | c)
%   Probabilité a posteriori p = softmax(L), prior uniforme.
%   Hypothèse naïve Bayes : observations indépendantes (optimiste, car les erreurs de deux pas
%   consécutifs sont corrélées ; voir docs\identification.md).
%   TI.t (K x 1) ; TI.tracks{k} : struct array (id, pos, truth, classe_hat, p_max, p (1 x K), taille).
%   Limite de 'a_posteriori' : l'identité n'entre pas dans l'association du pisteur (une piste
%   qui change d'objet garde l'identité accumulée : 4 mauvaises identités sur 11 le 09/12).
if ~isfield(TR, 'cl_ll')
    error('identifier_pistes:absent', 'TR sans cl_ll : appeler identifier_detections avant run_tracker.');
end
if nargin < 3 || isempty(methode)
    methode = 'a_posteriori';
    for k = 1:numel(TR.tracks)
        if ~isempty(TR.tracks{k}) && isfield(TR.tracks{k}, 'pcls') && ~isempty(TR.tracks{k}(1).pcls)
            methode = 'pisteur'; break
        end
    end
end
TI.methode = methode;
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
        if strcmp(methode, 'pisteur')
            p = S(q).pcls;
        else
            Lq = L(id);
            p = exp(Lq - max(Lq)); p = p / sum(p);
        end
        [pm, ic] = max(p);
        tv = Tt(id); taille = NaN;
        if tv(2) > 0, taille = tv(1) / tv(2); end
        out(end + 1) = struct('id', id, 'pos', S(q).pos, 'truth', S(q).truth, 'classe_hat', ic, ...
            'p_max', pm, 'p', p, 'taille', taille); %#ok<AGROW>
    end
    TI.tracks{k} = out;
end
end

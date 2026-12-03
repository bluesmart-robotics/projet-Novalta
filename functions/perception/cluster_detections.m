function Cl = cluster_detections(pos, cov, eps_m)
%CLUSTER_DETECTIONS  Regroupement euclidien de détections (multi-capteurs, multi-drones).
%
%   Cl = cluster_detections(pos, cov, eps)
%   pos : M x 3 positions monde ; cov : M x 9 covariances (3x3 en ligne) ; eps : distance de
%   liaison [m]. Deux détections sont liées (transitivement) si elles sont à moins de eps OU
%   compatibles statistiquement : d' (Ci + Cj)^-1 d <= chi2_3(99 %) = 11,34. Ce second critère
%   rattache une mesure peu précise en distance (stéréo lointaine, mono) à la mesure LiDAR / radar
%   du même objet au lieu de créer un groupe (et une fausse piste) de plus.
%   Cl.pos (K x 3) : fusion par moyenne pondérée par l'information (inverse des covariances)
%   Cl.cov (K x 9) : covariance fusionnée ; Cl.label (M x 1) : groupe de chaque détection
%   Cl.n (K x 1) : nombre de détections par groupe.
%   Union-find sur les paires proches (sans Statistics Toolbox).
M = size(pos, 1);
lab = (1:M).';
if M > 1
    % paires proches : tri selon x pour limiter les comparaisons
    [xs, o] = sort(pos(:, 1));
    sig = sqrt(max(cov(:, [1 5 9]), [], 2));          % écart-type le plus grand de chaque mesure
    fen = max(eps_m, 15);                            % fenêtre de recherche en x [m]
    CHI2 = 11.34;
    for a = 1:M
        b = a + 1;
        while b <= M && xs(b) - xs(a) <= fen
            i = o(a); j = o(b);
            dd = pos(i, :) - pos(j, :);
            lie = sum(dd.^2) <= eps_m^2;
            if ~lie && sum(dd.^2) <= 15^2                 % liaison statistique limitée à 15 m
                Cij = reshape(cov(i, :) + cov(j, :), 3, 3) + 1e-6*eye(3);
                lie = dd*(Cij\dd.') <= CHI2;
            end
            if lie
                ri = racine(lab, i); rj = racine(lab, j);
                if ri ~= rj, lab(max(ri, rj)) = min(ri, rj); end
            end
            b = b + 1;
        end
    end
    for i = 1:M, lab(i) = racine(lab, i); end
end
[~, ~, Cl.label] = unique(lab);
K = max([Cl.label; 0]);
Cl.pos = zeros(K, 3); Cl.cov = zeros(K, 9); Cl.n = zeros(K, 1);
for k = 1:K
    m = find(Cl.label == k);
    I = zeros(3); y = zeros(3, 1);
    for j = m.'
        Ci = reshape(cov(j, :), 3, 3); Ci = (Ci + Ci.')/2 + 1e-6*eye(3);
        Wi = inv(Ci); I = I + Wi; y = y + Wi*pos(j, :).';
    end
    Cf = inv(I);
    % dispersion des points autour du centre (objet étendu) ajoutée à la covariance
    p = (Cf*y).';
    Cf = Cf + 0.25*eye(3);       % plancher 0,5 m : étendue de l'objet, biais d'étalonnage entre drones
    Cl.pos(k, :) = p; Cl.cov(k, :) = Cf(:).'; Cl.n(k) = numel(m);
end
end

function r = racine(lab, i)
while lab(i) ~= i, i = lab(i); end
r = i;
end

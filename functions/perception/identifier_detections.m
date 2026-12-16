function D = identifier_detections(D, S, P, seed)
%IDENTIFIER_DETECTIONS  Étiquette de classe de chaque détection caméra (modèle d'identification).
%
%   D = identifier_detections(D, S, P, seed)
%   D : détections (platform_sensor_detections) ; S : init_sensor_params ; P : identification_params.
%   Pour une détection d'un capteur qui classe (P.kinds) issue d'un objet réel (D.class > 0) :
%     n     = taille(classe) / (distance x IFOV)          pixels sur la taille caractéristique
%     sig   = 1 - exp(-ln10 (n / N)^2)                    qualité : 0,9 à N px (P.N_ident)
%     q     = 1/K + (1 - 1/K) sig                         P(étiquette = classe vraie)
%     sinon l'étiquette est tirée uniformément parmi les K-1 autres classes (H84).
%   Le tirage utilise son propre flux (seed + 4242) : positions, covariances et tirages des
%   capteurs ne changent pas.
%   Ajoute à D (une ligne par détection) :
%     lab    étiquette observée 1..K (0 : aucune classification)
%     npx    pixels sur la taille caractéristique (mesure du capteur)
%     ll     log-vraisemblance par classe, 1 x K : log P(étiquette | classe). 0 = uniforme = aucune info
%     taille taille estimée de l'objet [m] = npx x distance x IFOV (caractérisation)
%     q      probabilité que l'étiquette soit la bonne (sert de matrice de confusion au pisteur :
%            run_tracker, fusion de classe de la Sensor Fusion and Tracking Toolbox)
K = P.K; n = numel(D.t);
D.lab = zeros(n, 1); D.npx = zeros(n, 1); D.ll = zeros(n, K); D.taille = zeros(n, 1); D.q = zeros(n, 1);
rs = RandStream('mt19937ar', 'Seed', seed + 4242);
for s = unique(D.src).'
    if s < 1 || s > numel(S.arch.mounts), continue, end      % LiDAR 360 : pas de classe
    c = S.catalog.(S.arch.mounts(s).sensor);
    if ~isfield(c, 'taille') || ~any(strcmp(c.kind, P.kinds)), continue, end
    sel = find(D.src == s & D.class > 0);
    if isempty(sel), continue, end
    tam = c.taille(:); cl = D.class(sel);
    npx = tam(cl) ./ (D.range(sel) * c.ifov);
    sig = 1 - exp(-log(10) * (npx / P.N_ident).^2);
    q = 1 / K + (1 - 1 / K) * sig;
    m = numel(sel);
    % étiquette observée : bonne classe avec probabilité q, sinon une autre classe au hasard
    ok = rs.rand(m, 1) < q;
    autre = rs.randi(K - 1, m, 1);
    autre = autre + (autre >= cl);                    % saute la classe vraie
    lab = cl; lab(~ok) = autre(~ok);
    % log-vraisemblance de chaque classe pour cette étiquette
    Lk = repmat(log((1 - q) / (K - 1)), 1, K);
    Lk(sub2ind([m K], (1:m).', lab)) = log(q);
    D.lab(sel) = lab; D.npx(sel) = npx; D.ll(sel, :) = Lk; D.q(sel) = q;
    D.taille(sel) = npx .* D.range(sel) * c.ifov;
end
end

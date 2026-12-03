function [P, C] = sl_points_proches(sc, o)
%SL_POINTS_PROCHES  Point de chaque élément de la scène le plus proche de o (boîtes, cylindres,
%   ellipsoïdes) et sa classe : base du modèle de détection au niveau objet.
P = zeros(0, 3); C = zeros(0, 1);
B = sc.boites;
if ~isempty(B)
    Q = [min(max(o(1), B(:, 1)), B(:, 2)), min(max(o(2), B(:, 3)), B(:, 4)), ...
         min(max(o(3), B(:, 5)), B(:, 6))];
    P = [P; Q]; C = [C; sc.boites_classe(:)];
end
Cy = sc.cylindres;
if ~isempty(Cy)
    a = Cy(:, 1:3); b = Cy(:, 4:6); ab = b - a;
    u = sum((o - a) .* ab, 2) ./ max(sum(ab .^ 2, 2), eps);
    u = min(max(u, 0), 1);
    P = [P; a + u .* ab]; C = [C; sc.cylindres_classe(:)];
end
E = sc.ellipsoides;
if ~isempty(E)
    ctr = E(:, 1:3); ax3 = E(:, 4:6);
    w = (o - ctr) ./ ax3;
    w = w ./ sqrt(sum(w .^ 2, 2));
    P = [P; ctr + w .* ax3]; C = [C; sc.ellipsoides_classe(:)];
end
end

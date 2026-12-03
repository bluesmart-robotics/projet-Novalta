function g = gospa_metric(X, Y, c)
%GOSPA_METRIC  Métrique GOSPA (Rahmathullah, García-Fernández, Svensson 2017), p = 2, alpha = 2.
%
%   g = gospa_metric(X, Y, c)
%   X : 3 x nx positions vraies ; Y : 3 x ny positions estimées (pistes) ; c : distance de coupure [m]
%   g = sqrt( somme des d^2 des paires affectées (d <= c) + c^2/2 x (objets manqués + fausses pistes) )
%   Un seul nombre qui pénalise à la fois l'erreur de position, les objets non suivis et les
%   fausses pistes (0 = suivi parfait). Affectation optimale par matchpairs.
nx = size(X, 2); ny = size(Y, 2);
if nx == 0 || ny == 0, g = sqrt(c^2/2*(nx + ny)); return, end
Dm = min(sqrt(sum((permute(X, [2 3 1]) - permute(Y, [3 2 1])).^2, 3)), c);   % nx x ny
pr = matchpairs(Dm.^2, c^2/2);          % laisser une paire non affectée coûte 2 x c^2/2 = c^2
cout = sum(Dm(sub2ind(size(Dm), pr(:, 1), pr(:, 2))).^2);
g = sqrt(cout + c^2/2*(nx + ny - 2*size(pr, 1)));
end
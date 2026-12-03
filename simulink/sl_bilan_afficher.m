function sl_bilan_afficher(B, partie)
%SL_BILAN_AFFICHER  Affiche le bilan d'une architecture (sl_bilan) dans la fenêtre de commande.
%   sl_bilan_afficher(B)              tout
%   sl_bilan_afficher(B, 'budget')    capteurs, calculateur, plateau
%   sl_bilan_afficher(B, 'vitesse')   portée utile par classe et vitesse max sûre
if nargin < 2, partie = 'tout'; end
noms = noms_classes(B.classes);
fprintf('\n===== Architecture : %s =====\n', B.label);
if any(strcmp(partie, {'tout', 'budget'}))
fprintf('  %-22s %9s %7s %9s %6s %8s\n', 'capteur', 'masse', 'puiss.', 'prix', 'Hz', 'compte');
for k = 1:numel(B.sensors)
    fprintf('  %-22s %6.2f kg %5.1f W %7.0f € %6g %8s\n', B.courts{k}, B.mass(k), B.power(k), ...
        B.price(k), B.rate(k), oui(B.compte(k)));
end
fprintf('  %-22s %6.2f kg %5.1f W %7.0f €\n', ['calc. ' B.calculateur_ref], B.cpu(1), B.cpu(2), B.cpu(3));
fprintf('  PLATEAU (+%.0f %% fixations, câbles) : %.2f kg, %.0f W, %.1f k€\n', 100 * B.opt.frais, ...
    B.masse, B.puissance, B.prix / 1e3);
end
if ~any(strcmp(partie, {'tout', 'vitesse'})), return, end
if isfield(B.opt, 'couverture') && strcmpi(B.opt.couverture, 'axe')
    quoi = sprintf('Portée dans l''axe (capteurs à %g Hz ou plus)', B.opt.f_min);
else
    quoi = sprintf('Portée utile (section de l''enveloppe vue à %g Hz ou plus)', B.opt.f_min);
end
fprintf(['  %s et vitesse max sûre (arrêt avant ' ...
    'l''enveloppe de %g m, réaction %g s, %g m/s²) :\n'], quoi, B.opt.marge, B.opt.t_reaction, ...
    B.opt.decel);
for c = 1:numel(B.classes)
    marque = '';
    if strcmp(B.classes{c}, B.classe_limitante), marque = '  <- limite'; end
    if ~ismember(B.classes{c}, B.opt.classes), marque = '  (pour info)'; end
    fprintf('    %-16s %5.0f m  ->  %5.1f km/h%s\n', noms{c}, B.portee(c), 3.6 * B.vmax(c), marque);
end
fprintf('  VITESSE MAX SÛRE : %.1f km/h (limitée par : %s)\n', 3.6 * B.vmax_globale, ...
    noms{strcmp(B.classes, B.classe_limitante)});
fprintf('  Horizon vu : %.0f %% ; dessous de la charge vu : %s\n', 100 * B.horizon, oui(B.dessous));
end

function n = noms_classes(c)
dico = containers.Map({'terrain_arbre', 'pylone_mat', 'ligne', 'drone', 'oiseau', 'vehicule'}, ...
    {'terrain / arbre', 'pylône / mât', 'ligne', 'drone', 'oiseau', 'véhicule'});
n = c;
for k = 1:numel(c)
    if isKey(dico, c{k}), n{k} = dico(c{k}); end
end
end

function s = oui(b)
if b, s = 'oui'; else, s = 'non'; end
end

function P = identification_params()
%IDENTIFICATION_PARAMS  Paramètres du modèle d'identification (classer chaque obstacle).
%
%   P = identification_params()
%   Exigence Novalta : identifier et caractériser les obstacles (bâtiments, arbres, objets
%   conséquents ; câbles déduits des pylônes). Les valeurs ci-dessous sont des HYPOTHÈSES (hyp.)
%   à valider, sauf P.d_exig (exigence Novalta, réponse du 08/12, Q25 à confirmer).
%   Explication : docs\identification.md. Hypothèses : docs\hypotheses.md (H80 à H84).
%
%   Ordre des classes = celui de make_obstacle (indice dans world.objects.class).
P.classes = {'terrain_arbre', 'pylone_mat', 'ligne', 'drone', 'oiseau', 'vehicule'};
P.K = numel(P.classes);
P.kinds = {'mono', 'stereo'};   % capteurs qui classent : caméras de jour (H83). LiDAR, radar : non
P.N_ident = 20;                 % pixels sur la taille caractéristique pour une qualité de 0,9 (H80)
P.p_seuil = 0.9;                % probabilité a posteriori pour déclarer l'identité (H81)
P.gate = 5;                     % rattachement d'un groupe de détections à une piste [m] (H82)
P.d_exig = 40;                  % identification à 40 m de la charge (Novalta, Q25)
end

function P = sl_directions()
%SL_DIRECTIONS  Directions prédéfinies de la liste « Direction » des blocs capteurs.
%
%   P(k).libelle   texte de la liste
%   P(k).lacet     lacet de l'axe principal [°] (+ vers la gauche)
%   P(k).site      site de l'axe principal [°] (+ vers le haut)
%   P(k).type      'defaut' (montage du catalogue), 'fixe' (lacet et site imposés) ou 'libre'
%
%   Axe principal : visée d'un capteur frontal (caméra, radar, LiDAR frontal, télémètre), axe du
%   dôme (Airy, Bpearl) ou axe de rotation d'un LiDAR 360° (« Haut » = monté à plat).
%   Choisir une direction règle les curseurs lacet et site ; toucher à un curseur passe la liste
%   sur « Réglage libre ».

P = struct('libelle', {}, 'lacet', {}, 'site', {}, 'type', {});
P(end+1) = struct('libelle', 'Montage par défaut du catalogue', 'lacet', NaN, 'site', NaN, 'type', 'defaut');
P(end+1) = struct('libelle', 'Avant', 'lacet', 0, 'site', 0, 'type', 'fixe');
P(end+1) = struct('libelle', 'Avant, plongeant de 30°', 'lacet', 0, 'site', -30, 'type', 'fixe');
P(end+1) = struct('libelle', 'Avant gauche (45°)', 'lacet', 45, 'site', 0, 'type', 'fixe');
P(end+1) = struct('libelle', 'Avant droit (45°)', 'lacet', -45, 'site', 0, 'type', 'fixe');
P(end+1) = struct('libelle', 'Gauche', 'lacet', 90, 'site', 0, 'type', 'fixe');
P(end+1) = struct('libelle', 'Droite', 'lacet', -90, 'site', 0, 'type', 'fixe');
P(end+1) = struct('libelle', 'Arrière', 'lacet', 180, 'site', 0, 'type', 'fixe');
P(end+1) = struct('libelle', 'Bas', 'lacet', 0, 'site', -90, 'type', 'fixe');
P(end+1) = struct('libelle', 'Haut', 'lacet', 0, 'site', 90, 'type', 'fixe');
P(end+1) = struct('libelle', 'Réglage libre (curseurs ci-dessous)', 'lacet', NaN, 'site', NaN, 'type', 'libre');
end

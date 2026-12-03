function z = world_height(x, y, world)
%WORLD_HEIGHT  Hauteur de la surface vue de dessus (terrain + dessus des obstacles) [m]. Vectorisé.
%   Sert de vérité terrain pour la carte d'élévation.
z = terrain_height(x, y, world);
for k = 1:size(world.boxes, 1)
    b = world.boxes(k, :);
    dedans = x >= b(1) & x <= b(2) & y >= b(3) & y <= b(4);
    z(dedans) = max(z(dedans), b(6));
end
end

function z = terrain_height(x, y, world) %#codegen
%TERRAIN_HEIGHT  Altitude du terrain (sans obstacles) aux points (x, y) [m]. Vectorisé.
z = world.z0 + zeros(size(x));
for k = 1:size(world.hills, 1)
    h = world.hills(k, :);
    z = z + h(3)*exp(-((x - h(1)).^2 + (y - h(2)).^2)/(2*h(4)^2));
end
end

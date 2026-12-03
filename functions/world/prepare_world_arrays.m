function world = prepare_world_arrays(world)
%PREPARE_WORLD_ARRAYS  Range les obstacles statiques par forme dans des tableaux (calcul vectorisé).
%   À rappeler après tout ajout d'obstacle dans world.objects.
O = world.objects;
A = struct('cyl_id', [], 'cyl_p', zeros(3, 0), 'cyl_r', [], 'cyl_h', [], 'cyl_cls', [], ...
    'seg_id', [], 'seg_a', zeros(3, 0), 'seg_b', zeros(3, 0), 'seg_r', [], 'seg_cls', [], ...
    'box_id', [], 'box_p', zeros(3, 0), 'box_h', zeros(3, 0), 'box_cls', [], ...
    'sph_id', [], 'sph_p', zeros(3, 0), 'sph_r', [], 'sph_cls', [], 'dyn_id', []);
for j = 1:numel(O)
    o = O(j);
    if o.dynamic, A.dyn_id(end+1) = j; continue, end
    switch o.shape
        case 'cyl'
            A.cyl_id(end+1) = j; A.cyl_p(:, end+1) = o.p; A.cyl_r(end+1) = o.r;
            A.cyl_h(end+1) = o.h; A.cyl_cls(end+1) = o.class;
        case 'seg'
            A.seg_id(end+1) = j; A.seg_a(:, end+1) = o.p; A.seg_b(:, end+1) = o.p2;
            A.seg_r(end+1) = o.r; A.seg_cls(end+1) = o.class;
        case 'box'
            A.box_id(end+1) = j; A.box_p(:, end+1) = o.p; A.box_h(:, end+1) = o.p2; A.box_cls(end+1) = o.class;
        case 'sphere'
            A.sph_id(end+1) = j; A.sph_p(:, end+1) = o.p; A.sph_r(end+1) = o.r; A.sph_cls(end+1) = o.class;
    end
end
world.arr = A;
end

function T = tester_blocs(avec_3d)
%TESTER_BLOCS  Vérifie que chaque bloc capteur de perception_charge_lib fonctionne.
%
%   T = tester_blocs()        tous les blocs : initialisation du masque dans un modèle Simulink,
%                             bilan, vitesse max, puis vue 3D du capteur seul (sans affichage)
%   T = tester_blocs(false)   sans la vue 3D (quelques secondes)
%
%   T : une ligne par capteur (statut 'OK' ou message d'erreur, masse, puissance, vitesse max,
%   durée de la vue 3D). À relancer après construire_bibliotheque.

if nargin < 1, avec_3d = true; end
K = sl_catalogue();
lib = 'perception_charge_lib';
load_system(lib);
mdl = 'test_tous_capteurs';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
set_param(mdl, 'StopTime', '0', 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', 'FixedStep', '1');
n = numel(K.cles);
for k = 1:n
    add_block([lib '/' K.courts{k}], sprintf('%s/c%02d', mdl, k), 'Position', [40 20 + 70 * k 200 80 + 70 * k]);
end
add_block('simulink/Math Operations/Matrix Concatenate', [mdl '/Plateau'], 'NumInputs', num2str(n), ...
    'ConcatenateDimension', '1', 'Position', [300 80 340 80 + 70 * n]);
for k = 1:n
    add_line(mdl, sprintf('c%02d/1', k), sprintf('Plateau/%d', k));
end
add_block('simulink/Sinks/To Workspace', [mdl '/D'], 'VariableName', 'D_test', 'SaveFormat', 'Array', ...
    'Position', [420 200 500 230]);
add_line(mdl, 'Plateau/1', 'D/1');
out = sim(mdl);
D = out.D_test;
D = D(:, :, 1);
close_system(mdl, 0);

T = table('Size', [n 8], 'VariableTypes', {'string', 'string', 'string', 'double', 'double', 'double', ...
    'double', 'string'}, 'VariableNames', {'bloc', 'cle', 'genre', 'masse_kg', 'puissance_W', ...
    'vmax_kmh', 'duree_3d_s', 'statut'});
for k = 1:n
    T.bloc(k) = K.courts{k};
    T.cle(k) = K.cles{k};
    T.genre(k) = K.genres{k};
    try
        if round(D(k, 1)) ~= k
            error('code %d au lieu de %d', round(D(k, 1)), k);
        end
        A = sl_architecture(D(k, :));
        B = sl_bilan(A);
        T.masse_kg(k) = B.masse;
        T.puissance_W(k) = B.puissance;
        T.vmax_kmh(k) = 3.6 * B.vmax_globale;
        if avec_3d
            t0 = tic;
            sl_trace3d(A, [1 NaN], struct('visible', 'off', 'enregistrer', false));
            close all
            T.duree_3d_s(k) = toc(t0);
        end
        T.statut(k) = "OK";
    catch err
        T.statut(k) = string(err.message);
        close all
    end
end
% plateau avec les 32 capteurs à la fois
try
    B = sl_bilan(sl_architecture(D));
    fprintf('Plateau avec les %d capteurs : %.1f kg, %.0f W\n', size(D, 1), B.masse, B.puissance);
catch err
    fprintf('Plateau complet : ERREUR %s\n', err.message);
end
disp(T);
fprintf('%d blocs sur %d OK\n', nnz(T.statut == "OK"), n);
end

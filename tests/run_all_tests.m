%% Lance tous les tests du simulateur et affiche le bilan
if ~exist('init_platform', 'file')
    run(fullfile(fileparts(mfilename('fullpath')), '..', 'startup_sim.m'));
end
resultats_tests = runtests(fileparts(mfilename('fullpath')));
disp(table(resultats_tests));
fprintf('Tests : %d passés, %d échoués, %d incomplets\n', ...
    nnz([resultats_tests.Passed]), nnz([resultats_tests.Failed]), nnz([resultats_tests.Incomplete]));

function mdl = build_swarm_payload_model()
%BUILD_SWARM_PAYLOAD_MODEL  Construit models\swarm_payload.slx par script (new_system/add_block/add_line).
%
%   Structure (même découpage et même schéma numérique que simulate_swarm) :
%     Scenario      : horloge discrète t_k + vent W(:, k) (From Workspace 'wind_data', tenu sur le pas)
%     Guidage       : MATLAB Function -> swarm_guidance(X_k, t_k, P), à la cadence dt (ZOH sur X)
%     Dynamique     : MATLAB Function -> swarm_deriv(X, U, wind, P) + Integrator (X0) ; sortie X, tensions
%     Journalisation: signaux X, U, tension, wind enregistrés dans logsout
%   Solveur : pas fixe ode4 (RK4), pas P.sim.dt, durée P.sim.T.
%   Variables attendues (base ou Simulink.SimulationInput) : P, X0, wind_data.
mdl = 'swarm_payload';
dossier = fileparts(mfilename('fullpath'));
fichier = fullfile(dossier, [mdl '.slx']);
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist(fichier, 'file'), delete(fichier); end

new_system(mdl);
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'P.sim.dt', ...
    'StartTime', '0', 'StopTime', 'P.sim.T', ...
    'SignalLogging', 'on', 'SignalLoggingName', 'logsout', ...
    'SaveTime', 'off', 'SaveOutput', 'off', 'SaveState', 'off', 'ReturnWorkspaceOutputs', 'on');

% ------------------------------------------------------------------ Scénario
sc = [mdl '/Scenario'];
add_block('simulink/Ports & Subsystems/Subsystem', sc, 'Position', [40 100 160 180]);
vider_sous_systeme(sc);
add_block('simulink/Sources/Digital Clock', [sc '/Horloge'], 'SampleTime', 'P.sim.dt', ...
    'Position', [40 40 80 70]);
add_block('simulink/Sources/From Workspace', [sc '/Vent'], 'VariableName', 'wind_data', ...
    'SampleTime', 'P.sim.dt', 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
    'Position', [30 110 110 140]);
add_block('simulink/Sinks/Out1', [sc '/t'], 'Position', [180 48 210 62]);
add_block('simulink/Sinks/Out1', [sc '/wind'], 'Position', [180 118 210 132]);
add_line(sc, 'Horloge/1', 't/1');
add_line(sc, 'Vent/1', 'wind/1');

% ------------------------------------------------------------------ Guidage
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/ZOH_X'], 'SampleTime', 'P.sim.dt', ...
    'Position', [230 30 270 60]);
gd = [mdl '/Guidage'];
add_block('simulink/User-Defined Functions/MATLAB Function', gd, 'Position', [320 40 440 120]);
configurer_matlab_function(gd, sprintf([ ...
    'function U = guidage(X, t, P)\n' ...
    '%%#codegen\n' ...
    '%% Guidage de l''orbite de chaque drone (tenu constant pendant le pas)\n' ...
    'U = swarm_guidance(X, t, P);\n' ...
    'end\n']));

% ------------------------------------------------------------------ Dynamique
dy = [mdl '/Dynamique'];
add_block('simulink/Ports & Subsystems/Subsystem', dy, 'Position', [500 60 640 160]);
vider_sous_systeme(dy);
add_block('simulink/Sources/In1', [dy '/U'], 'Position', [20 50 50 64]);
add_block('simulink/Sources/In1', [dy '/wind'], 'Position', [20 110 50 124]);
fd = [dy '/swarm_deriv'];
add_block('simulink/User-Defined Functions/MATLAB Function', fd, 'Position', [140 30 280 140]);
configurer_matlab_function(fd, sprintf([ ...
    'function [dX, tension] = derivee(X, U, wind, P)\n' ...
    '%%#codegen\n' ...
    '%% Dérivée de l''état : N drones + N câbles + charge\n' ...
    '[dX, tension] = swarm_deriv(X, U, wind, P);\n' ...
    'end\n']));
add_block('simulink/Continuous/Integrator', [dy '/Integrateur'], 'InitialCondition', 'X0', ...
    'Position', [340 40 380 80]);
add_block('simulink/Sinks/Out1', [dy '/X'], 'Position', [440 53 470 67]);
add_block('simulink/Sinks/Out1', [dy '/tension'], 'Position', [440 113 470 127]);
add_line(dy, 'Integrateur/1', 'swarm_deriv/1', 'autorouting', 'on');
add_line(dy, 'U/1', 'swarm_deriv/2', 'autorouting', 'on');
add_line(dy, 'wind/1', 'swarm_deriv/3', 'autorouting', 'on');
add_line(dy, 'swarm_deriv/1', 'Integrateur/1', 'autorouting', 'on');
add_line(dy, 'Integrateur/1', 'X/1', 'autorouting', 'on');
add_line(dy, 'swarm_deriv/2', 'tension/1', 'autorouting', 'on');

% ------------------------------------------------------------------ Journalisation
jr = [mdl '/Journalisation'];
add_block('simulink/Ports & Subsystems/Subsystem', jr, 'Position', [720 60 840 200]);
vider_sous_systeme(jr);
noms = {'X', 'U', 'tension', 'wind'};
for k = 1:numel(noms)
    add_block('simulink/Sources/In1', [jr '/' noms{k}], 'Position', [30 30+50*k 60 44+50*k]);
    add_block('simulink/Sinks/Terminator', [jr '/T_' noms{k}], 'Position', [120 30+50*k 140 44+50*k]);
    add_line(jr, [noms{k} '/1'], ['T_' noms{k} '/1']);
end

% ------------------------------------------------------------------ Liaisons
add_line(mdl, 'Dynamique/1', 'ZOH_X/1', 'autorouting', 'on');
add_line(mdl, 'ZOH_X/1', 'Guidage/1', 'autorouting', 'on');
add_line(mdl, 'Scenario/1', 'Guidage/2', 'autorouting', 'on');
add_line(mdl, 'Guidage/1', 'Dynamique/1', 'autorouting', 'on');
add_line(mdl, 'Scenario/2', 'Dynamique/2', 'autorouting', 'on');
add_line(mdl, 'Dynamique/1', 'Journalisation/1', 'autorouting', 'on');
add_line(mdl, 'Guidage/1', 'Journalisation/2', 'autorouting', 'on');
add_line(mdl, 'Dynamique/2', 'Journalisation/3', 'autorouting', 'on');
add_line(mdl, 'Scenario/2', 'Journalisation/4', 'autorouting', 'on');

% Signaux enregistrés dans logsout
journaliser([mdl '/Dynamique'], 1, 'X');
journaliser([mdl '/Dynamique'], 2, 'tension');
journaliser([mdl '/Guidage'], 1, 'U');
journaliser([mdl '/Scenario'], 2, 'wind');

save_system(mdl, fichier);
fprintf('Modèle enregistré : %s\n', fichier);
end

% ---------------------------------------------------------------------------------
function vider_sous_systeme(ss)
% Supprime le contenu par défaut (In1 -> Out1) d'un sous-système neuf.
lignes = find_system(ss, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'line');
delete_line(lignes);
delete_block([ss '/In1']);
delete_block([ss '/Out1']);
end

function configurer_matlab_function(blk, code)
% Écrit le code du bloc MATLAB Function et passe P en paramètre non réglable
% (ses dimensions fixent la taille des signaux à la compilation).
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = code;
dP = find(ch, '-isa', 'Stateflow.Data', 'Name', 'P');
dP.Scope = 'Parameter';
dP.Tunable = false;
end

function journaliser(blk, port, nom)
ph = get_param(blk, 'PortHandles');
set_param(ph.Outport(port), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', ...
    'DataLoggingName', nom);
end

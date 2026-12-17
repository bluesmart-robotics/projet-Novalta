function out = rsim_call(methode, varargin)
%RSIM_CALL  Appel RPC à RSim (API AirSim 1.8.1, msgpack-rpc) depuis MATLAB.
%
%   out = rsim_call('ping')
%   out = rsim_call('getLidarData', 'lidar_rs_airy_1', 'Charge')
%   rsim_call('reset')                     ferme la connexion
%   Passe par le module Python msgpackrpc du dépôt rsim (tools\python) : Python configuré dans MATLAB
%   (pyenv) avec le paquet msgpack (pip install msgpack).
%   Variables d'environnement : RSIM_HOST (127.0.0.1), RSIM_PORT (41451), RSIM_PYTHONPATH (dossier
%   tools\python du dépôt rsim ; inutile après pip install -e tools\python).
%   Arguments : texte, scalaires, logiques ; vecteurs numériques et tableaux de cellules -> listes
%   (une Pose AirSim s'écrit {[x y z], [w x y z]}).
persistent cli cle
if strcmp(methode, 'reset'), cli = []; cle = ''; out = []; return, end
hote = getenv('RSIM_HOST'); if isempty(hote), hote = '127.0.0.1'; end
port = str2double(getenv('RSIM_PORT')); if isnan(port), port = 41451; end
k = sprintf('%s:%d', hote, port);
if isempty(cli) || ~strcmp(cle, k)
    chemin = getenv('RSIM_PYTHONPATH');
    if ~isempty(chemin)
        deja = cellfun(@char, cell(py.sys.path), 'UniformOutput', false);
        if ~any(strcmp(deja, chemin)), py.sys.path.insert(int32(0), chemin); end
    end
    try
        mp = py.importlib.import_module('msgpackrpc');
        cli = mp.Client(mp.Address(hote, int32(port)), pyargs('timeout', int32(300)));
        cle = k;
    catch err
        cli = []; cle = '';
        error('rsim_call:connexion', ['RSim injoignable sur %s (%s).\nLancer RSim avec le settings.json ' ...
            'écrit par export_rsim, par ex. :  rsim --settings rsim\\V8.json --fast\nPython (pyenv) doit ' ...
            'trouver le module msgpackrpc : RSIM_PYTHONPATH = dossier tools\\python du dépôt rsim.'], ...
            k, err.message);
    end
end
args = cellfun(@vers_python_, varargin, 'UniformOutput', false);
out = cli.call(methode, args{:});
end

function v = vers_python_(x)
% MATLAB -> Python pour msgpack (listes plutôt que tableaux)
if iscell(x)
    v = py.list(cellfun(@vers_python_, x, 'UniformOutput', false));
elseif isnumeric(x) && ~isscalar(x)
    v = py.list(num2cell(double(x(:).')));
elseif isnumeric(x)
    v = double(x);
else
    v = x;
end
end

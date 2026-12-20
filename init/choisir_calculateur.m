function [cle, info] = choisir_calculateur(A, regle)
%CHOISIR_CALCULATEUR  Calculateur embarqué d'une architecture (règle unique, hypothèse).
%
%   cle = choisir_calculateur(A)            A : sensor_architecture ou sl_architecture
%   [cle, info] = choisir_calculateur(A, regle)
%   regle :
%     'nano' (défaut depuis 16/12) : Orin NX écarté (Safran, 02/12). Orin Nano si le débit
%        LiDAR total <= 1,5 Mpts/s et au plus 4 caméras (classification des seules zones
%        désignées par le LiDAR, docs\identification.md § 7) ; au-delà AGX Orin, signalé
%        (info.hors_nano = true : AGX écarté ou non, Q20) ;
%     'pi5' (17/12 -> 20/12) : Raspberry Pi 5 + AI HAT+ 26 TOPS (Hailo-8) dans les mêmes limites
%        que 'nano' (<= 1,5 Mpts/s, <= 4 caméras ; YOLO sur le NPU, LiDAR et pisteur sur le CPU,
%        hyp. à mesurer) ; au-delà AGX Orin, signalé ;
%     'historique' : ancienne règle de sl_bilan (Nano <= 1,5 Mpts/s et 1 caméra, NX <= 6 Mpts/s,
%        AGX au-delà) ;
%   info.pps (points / s LiDAR), info.cameras (nombre de caméras), info.hors_nano.
%   C'est une HYPOTHÈSE (P4 : charge de calcul ramenée à la carte, à mesurer) : docs\hypotheses.md.
if nargin < 2 || isempty(regle), regle = 'nano'; end
C = sensor_catalog();
pps = 0; ncam = 0;
for m = A.mounts(:).'
    s = C.(m.sensor);
    if strcmp(s.kind, 'lidar'), pps = pps + debit_lidar(s); end
    ncam = ncam + any(strcmp(s.kind, {'stereo', 'mono', 'thermal', 'event', 'tof'}));
end
info = struct('pps', pps, 'cameras', ncam, 'hors_nano', false, 'regle', regle);
switch lower(regle)
    case 'nano'
        if pps <= 1.5e6 && ncam <= 4
            cle = 'cpu_orin_nano';
        else
            cle = 'cpu_agx_orin';
            info.hors_nano = true;
        end
    case 'pi5'
        if pps <= 1.5e6 && ncam <= 4
            cle = 'cpu_pi5_hailo8';
        else
            cle = 'cpu_agx_orin';
            info.hors_nano = true;
        end
    case 'historique'
        if pps <= 1.5e6 && ncam <= 1
            cle = 'cpu_orin_nano';
        elseif pps <= 6e6
            cle = 'cpu_orin_nx';
        else
            cle = 'cpu_agx_orin';
        end
    otherwise
        error('choisir_calculateur:regle', 'Règle inconnue : %s (nano, pi5, historique)', regle);
end
end

function p = debit_lidar(s)
% points par seconde d'un LiDAR ; s'il manque au catalogue, estimé à partir de la grille de balayage
p = NaN;
if isfield(s, 'points_per_s'), p = s.points_per_s; end
if isfinite(p), return, end
if isfield(s, 'az_lim_deg') && isfield(s, 'res_az_deg')
    nAz = diff(s.az_lim_deg) / s.res_az_deg;
    if isfield(s, 'n_lines') && isfinite(s.n_lines)
        nEl = s.n_lines;
    else
        nEl = diff(s.el_lim_deg) / s.res_el_deg;
    end
    p = nAz * nEl * s.rate;
else
    p = 0;
end
end

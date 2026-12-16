function E = exigences()
%EXIGENCES  Exigences client Novalta (mail retours 02/12 + réponses 08/12 + scénario 16/12).
%
%   E = exigences()
%   Source unique des exigences pour le simulateur : enveloppe (collision_envelope), métriques
%   (perception_metrics, lidar_benchmark), bilan (sensor_budget, sl_bilan), schéma des champs
%   (sl_schema_champs), identification (identification_params). À modifier ICI seulement.
%   Les valeurs marquées (hyp.) ne viennent pas de Novalta : docs\hypotheses.md.
%   Points ouverts : suivi\03_QUESTIONS_CLIENT.md (Q25 à Q30).

% --- Essaim et arrêt (Novalta 08/12)
E.V = 50/3.6;                    % vitesse de l'essaim [m/s]
E.t_arret = 4;                   % arrêt en 4 s depuis 50 km/h
E.decel = E.V/E.t_arret;         % ≈ 3,5 m/s²
E.d_arret = E.V^2/(2*E.decel);   % ≈ 27,8 m (Novalta : 27,5 m)
E.latence = 0.2;                 % traitement : 1re mesure -> identification (hyp. : 2 trames à 10 Hz)
E.t_reaction = 0;                % identification -> début du freinage (Q28 : 0 s ou 1 s ; hyp. 0 s)

% --- Volume protégé (Novalta 08/12) : cylindre centré sur la charge
E.R_vol = 10;                    % rayon [m] (Q27 : 10 m ou 13 m avec l'envergure)
E.H_vol = 15;                    % hauteur [m], charge au centre

% --- Identification (Novalta 08/12)
E.d_bord = 30;                   % distance au bord du volume [m]
E.d_id = E.R_vol + E.d_bord;     % 40 m de la charge (Q25 : 35 ou 40 m)
E.d_axe = 50;                    % au-delà : seulement dans l'axe de vol, facultatif
% préavis exigé : identification -> entrée dans le volume, à vitesse constante [s]
E.t_preavis = (E.d_arret + E.V*(E.latence + E.t_reaction))/E.V;   % ≈ 2,2 s

% --- Champ exigé (Novalta 08/12), repère plateau : azimut + à gauche, site + vers le haut
E.champ_az = [-60 60];           % [°]
E.champ_el = [-30 10];           % [°] (Q26 : sens à confirmer ; hyp. 30° vers le bas)

% --- Fréquence de la fonction complète, par obstacle suivi (Novalta 08/12)
E.f_min = 5;                     % [Hz]
E.f_cible = 10;                  % [Hz]

% --- Masse du système complet : capteurs, IMU, batteries, calculateurs (Novalta 08/12)
E.masse_max = 5;                 % [kg]
E.masse_imu = 0.05;              % centrale inertielle + GNSS (hyp.)
E.puissance_imu = 1;             % [W] (hyp.)
E.autonomie_h = 1;               % durée de vol de la batterie perception (hyp., Q4)
E.batterie_Wh_kg = 200;          % Li-ion (hyp.)

% --- Scénario de référence (Novalta 16/12)
E.scenario = 'SU';               % forêt + ligne HT, puis chantier (scenario_config('SU'))
end

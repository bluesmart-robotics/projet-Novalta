function PF = init_platform(varargin)
%INIT_PLATFORM  Plateau porte-capteurs (« charge » fixe) : trajectoire imposée, sans dynamique.
%
%   PF = init_platform()                                 plateau à 60 m, vers l'Est à 50 km/h
%   PF = init_platform('p0', [100; 0; 52], 'V', 50/3.6, 'cap', 0)
%
%   Décision projet (26/11/2026) : les capteurs sont montés sur la charge, un plateau fixe qui
%   porte l'équipement. La dynamique des drones (orbite, câbles, balancement) n'est plus
%   simulée dans la chaîne de perception : le plateau suit une trajectoire cinématique
%   imposée (ligne droite à vitesse constante, palier), attitude fixe (roulis = tangage = 0,
%   lacet = route sol). La charge utile transportée est hors périmètre.
%
%   Champs :
%     p0 (3x1) position du centre du plateau à t = 0 [m, ENU] ; V vitesse sol [m/s] ;
%     cap route sol [rad] (0 = Est) ; vel (3x1) = V [cos cap ; sin cap ; 0] ;
%     dims [m] dimensions du plateau (hyp.) ;
%     env : géométrie de l'ENVELOPPE DE COLLISION autour du plateau (collision_envelope) :
%           volume ('novalta', défaut depuis 16/12) : volume protégé Novalta (08/12), cylindre
%             de rayon E.R_vol (10 m) et de hauteur E.H_vol (15 m), charge au centre (exigences) ;
%           volume 'essaim' (ancienne hypothèse, gardée en option) : drones et câbles au-dessus
%             du plateau, rayon = rayon d'orbite + demi-envergure (13 m) + marge (5 m) = 18 m,
%             de -5,4 m à +6,2 m autour du centre du plateau (ancien équilibre N4, 250 kg) : hyp.
%
%   !!! VALEURS PLAUSIBLES (HYPOTHÈSES) en attendant Safran (cf. 03_QUESTIONS_CLIENT). !!!
o = struct('p0', [0; 0; 60], 'V', 50/3.6, 'cap', 0, 'dims', [1.0 1.0 0.8], ...
    'rayon_essaim', 13, 'h_drones', 1.2, 'marge', 5, 'volume', 'novalta');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
PF.p0 = o.p0(:);
PF.V = o.V;
PF.cap = o.cap;
PF.vel = o.V*[cos(o.cap); sin(o.cap); 0];
PF.dims = o.dims;                    % plateau 1 x 1 x 0,8 m (hyp., ancienne boîte de charge)
PF.env.rayon_essaim = o.rayon_essaim;% orbite 10 m + demi-envergure 3 m (hyp., essaim non simulé)
PF.env.h_drones = o.h_drones;        % drones ~1,2 m au-dessus du centre du plateau (hyp.)
PF.env.marge = o.marge;              % marge de sécurité [m] (hyp.)
PF.env.volume = o.volume;            % 'novalta' (cylindre R 10 m x H 15 m) | 'essaim' (ancien, 18 m)
end

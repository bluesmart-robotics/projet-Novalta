function env = collision_envelope(PF, marge)
%COLLISION_ENVELOPE  Volume à protéger autour du plateau porte-capteurs (charge).
%
%   env = collision_envelope(PF)          PF : init_platform
%   env = collision_envelope(PF, marge)   marge : volume 'essaim' seulement (défaut PF.env.marge)
%   Cylindre vertical centré sur le plateau (qui suit sa trajectoire imposée). Hauteurs RELATIVES
%   au centre du plateau (dz_bas, dz_haut, dz_mid) ; z_bas, z_haut, z_mid : valeurs absolues à
%   t = 0 (palier).
%   PF.env.volume = 'novalta' (défaut depuis 16/12) : volume protégé Novalta (08/12), rayon
%     E.R_vol = 10 m, hauteur E.H_vol = 15 m, charge au centre (exigences) ;
%   PF.env.volume = 'essaim' (ancienne hypothèse, option) : rayon d'orbite + demi-envergure +
%     marge (18 m), du dessous du plateau - marge aux drones + marge.
%   Seuils d'alerte en temps avant le volume (TTC, vitesse constante) :
%     danger  = préavis exigé E.t_preavis : arrêt (4 s, 27,8 m) + latence (≈ 2,2 s) ;
%     alerte  = 4 s ; information = 100 m à 50 km/h (7,2 s) ; horizon de prédiction 10 s.
E = exigences();
vol = 'essaim';
if isfield(PF.env, 'volume'), vol = PF.env.volume; end
switch lower(vol)
    case 'novalta'
        env.R = E.R_vol;
        env.dz_haut = E.H_vol/2;
        env.dz_bas = -E.H_vol/2;
        env.marge = 0;
    case 'essaim'
        if nargin < 2, marge = PF.env.marge; end
        env.R = PF.env.rayon_essaim + marge;
        env.dz_haut = PF.env.h_drones + marge;
        env.dz_bas = -PF.dims(3)/2 - marge;
        env.marge = marge;
    otherwise
        error('collision_envelope:volume', 'Volume inconnu : %s (novalta, essaim)', vol);
end
env.volume = lower(vol);
env.dz_mid = (env.dz_haut + env.dz_bas)/2;
env.z_haut = PF.p0(3) + env.dz_haut;
env.z_bas = PF.p0(3) + env.dz_bas;
env.z_mid = PF.p0(3) + env.dz_mid;
env.t_danger = E.t_preavis;
env.t_alerte = 4;
env.t_info = 100/E.V;
env.horizon = 10;
env.v_static = 1.5;          % en dessous : objet considéré immobile [m/s]
end

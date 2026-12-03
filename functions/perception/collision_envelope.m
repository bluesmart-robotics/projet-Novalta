function env = collision_envelope(PF, marge)
%COLLISION_ENVELOPE  Enveloppe de collision autour du plateau porte-capteurs (charge).
%
%   env = collision_envelope(PF)          PF : init_platform ; marge PF.env.marge (5 m)
%   env = collision_envelope(PF, marge)
%   Cylindre vertical centré sur le plateau (qui suit sa trajectoire imposée) : rayon
%   PF.env.rayon_essaim + marge (les drones et câbles, non simulés, sont dedans) ; de
%   (dessous du plateau - marge) à (drones + marge). Hauteurs RELATIVES au centre du plateau
%   (dz_bas, dz_haut, dz_mid) ; z_bas, z_haut, z_mid : valeurs absolues à t = 0 (palier).
%   Seuils d'alerte en TTC : danger 2,2 s (30 m à 13,9 m/s), alerte 4 s, information 7 s
%   (100 m à 13,9 m/s) ; horizon de prédiction 10 s.
if nargin < 2, marge = PF.env.marge; end
env.R = PF.env.rayon_essaim + marge;
env.dz_haut = PF.env.h_drones + marge;
env.dz_bas = -PF.dims(3)/2 - marge;
env.dz_mid = (env.dz_haut + env.dz_bas)/2;
env.z_haut = PF.p0(3) + env.dz_haut;
env.z_bas = PF.p0(3) + env.dz_bas;
env.z_mid = PF.p0(3) + env.dz_mid;
env.marge = marge;
env.t_danger = 30/(50/3.6);
env.t_alerte = 4;
env.t_info = 100/(50/3.6);
env.horizon = 10;
env.v_static = 1.5;          % en dessous : objet considéré immobile [m/s]
end

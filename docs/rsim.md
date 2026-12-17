# LiDAR simulés par RSim

RSim (dépôt `bluesmart-robotics/rsim`) est un simulateur léger en Rust, compatible avec l'API RPC d'AirSim 1.8.1, qui lit des mondes en blocs (sauvegardes Minecraft / Horizon, ou boîtes). Il tire les rayons des LiDAR du tableau **avec les mêmes règles que `sensor_model_lidar_raycast`**, mais sur toute la grille, en parallèle, contre chaque bloc et le sol. Le simulateur MATLAB garde la main : RSim n'est qu'un **modèle de capteur** de plus (`sensor_model_rsim`), branché comme les autres (`docs/brancher_modele_capteur.md`).

Rien d'AirSim (binaires, maps) n'entre dans ce dépôt : seuls l'export (JSON) et le client MATLAB y sont.

## Ce que ça apporte, ce que ça n'apporte pas

- **Apporte** : nuage complet (sol, occlusions par tout le décor), toutes les colonnes de la grille sans sous-échantillonnage, des LiDAR denses (EM4 : 2,6 millions de rayons par trame) en un temps raisonnable, la vérité de classe par point, et un monde que l'on peut construire ou modifier dans le jeu. Base pour tester des SLAM / LIO sur nuages (Q24).
- **N'apporte pas** : un LiDAR plus réaliste. La physique est celle du modèle MATLAB (grille, portée selon la réflectivité, bruit, fausses alarmes). Monde en cubes de 1 m : à réserver aux gros objets ; les fils fins restent l'affaire du modèle MATLAB tant que les obstacles Novalta ne sont pas dans RSim (étape suivante).

## Utilisation

```matlab
startup_sim
export_rsim('V8')                                    % écrit rsim\V8.json (LiDAR de V8 : Airy)
% lancer RSim (commande affichée), par ex. avec une copie de sauvegarde Minecraft :
%   rsim --settings rsim\V8.json --fast --world C:\...\copie_du_monde --origin X,Y,Z
setenv('RSIM_PYTHONPATH', 'C:\...\rsim\tools\python')   % client msgpack-rpc du dépôt rsim
R = run_perception_scenario(scenario_config('SU', 'arch', 'V8', 'lidar_model', 'sensor_model_rsim'))
```

- Python configuré dans MATLAB (`pyenv`) avec `pip install msgpack`.
- `--fast` : RSim n'attend pas le temps réel entre deux trames.
- Le capteur n° s de l'architecture s'appelle `<capteur>_<s>` dans RSim (`rsim_sensor_name`) : exporter et simuler **la même architecture**. Un avertissement le signale sinon (orientation rendue par RSim différente du montage).
- `rsim_origin_enu` (champ du catalogue, défaut `[0; 0; 0]`) : point ENU placé à l'origine NED de RSim, pour faire passer la trajectoire du plateau dans la zone chargée du monde.
- Seuls les LiDAR à grille de tir (`lidar_rs_*`) passent par RSim (`use_lidar_model`) ; caméras, radars, télémètres, Mid-360 et Avia gardent leur modèle MATLAB.

## Correspondance des paramètres (`export_rsim`)

| Novalta (`lidar_catalog_entry`) | RSim (`settings.json`) | Remarque |
|---|---|---|
| `az_lim`, `res_az` | `HorizontalFOVStart` / `End`, `HorizontalResolution` | azimut retourné (FLU → FRD), mêmes colonnes que `grid_` |
| `el_lim`, `n_lines` (ou `res_el`) | `VerticalFOVLower` / `Upper`, `NumberOfChannels` | mêmes lignes que `grid_` |
| `rate`, montage `front` | `RotationsPerSecond`, `ScanPattern` `Raster` (sinon `Rotating`) | ordre de tir dans la trame |
| `range_max`, `range10`, `rho`, `range_min` | `Range`, `Range10`, `Reflectivity`, `MinRange` | ρ de la classe 0 (décor) : hyp. H96 |
| `sigma_r`, `sigma_ang`, `far_rate` | `SigmaRange`, `SigmaAzimuth` / `Elevation`, `FalseAlarmRate` | |
| montage `r`, `yaw`, `pitch` (FLU) | `X = r1`, `Y = −r2`, `Z = −r3`, `Pitch = pitch`, `Yaw = −yaw` | `rsim_mount` |
| classes Novalta | `RSim.Classes` (blocs → classe) | hyp. H97 |
| `beam_div`, `smoke` | — | non repris (avertissement) |

Repères : monde ENU → NED par `M = [0 1 0; 1 0 0; 0 0 −1]`, corps FLU → FRD par `D = diag(1, −1, −1)` (`rsim_frames`). Une seule rotation, pas de signe changé à la main.

## Détections rendues (`sensor_model_rsim`)

Points regroupés par classe et par case de 2 m (`rsim_cell`) ; un groupe d'au moins `min_pts` impacts donne `lidar_pts` points (comme le modèle MATLAB), avec `n_hits`. Le décor (classe 0, sol) est écarté sauf `rsim_keep_ground`. Une fausse alarme RSim donne une détection de vérité 0.

**Limite actuelle : `truth = 0`** pour toutes les détections. Un monde en blocs ne porte pas l'identité des obstacles Novalta : le suivi et le risque tournent, mais les métriques par menace (`perception_metrics`, identification) ne sont pas encore valables avec ce modèle. Étape suivante : les obstacles Novalta (cylindres, segments, sphères, boîtes, mobiles) dans RSim, avec leur indice, et le relief.

## Concordance

```matlab
compare_rsim('export')       % rsim\compare_rsim.json : Airy, M1 Plus, EM4 + 3 boîtes
% rsim --settings rsim\compare_rsim.json --fast
T = compare_rsim()           % impacts par boîte, MATLAB contre RSim
```

Sans fausse alarme, sans divergence et sans sous-échantillonnage, les deux modèles doivent compter les mêmes impacts par boîte. Contrôle fait le 17/12 avec une réplique Python de ce script (grille et boîtes à la Novalta contre RSim) : 9 / 9 couples capteur × boîte identiques (Airy 801 / 591 / 0, M1 Plus 2 827 / 2 542 / 49, EM4 96 926 / 81 324 / 1 429), la boîte « drone » hors de portée de l'Airy dans les deux. Les scripts MATLAB eux-mêmes restent à lancer (`runtests('tests/test_rsim.m')`).

## Coût

Mesuré sur 2 cœurs, trame de 100 ms : Airy (86 400 rayons) 24 ms ; EM4 (2,6 millions de rayons) 0,9 s, soit 9 fois le temps réel, et environ 1,1 s par l'API. Les rayons sont répartis sur tous les cœurs : le coût baisse à peu près en proportion sur une machine plus large.

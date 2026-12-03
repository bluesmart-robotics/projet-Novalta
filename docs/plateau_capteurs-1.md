# Capteurs sur la charge (plateau fixe) : montage actuel du simulateur

Décision du 26/11/2026 : dans un premier temps, on instrumente **uniquement la charge**. Un plateau fixe porte l'équipement (capteurs de position et de perception, calculateur). La charge utile transportée est hors périmètre. Si cette solution s'avère non pertinente, on ajoutera des capteurs sur les drones.

## Ce qui change dans le simulateur

| Avant (capteurs sur les drones) | Maintenant (capteurs sur le plateau) |
|---|---|
| Dynamique complète : 4 drones en orbite, câbles, charge 6 DDL (`simulate_swarm`) | Plateau à **trajectoire imposée** : ligne droite, 50 km/h, palier, attitude fixe (`init_platform`, `platform_state`). Aucune dynamique simulée. |
| 3 capteurs par drone, secteurs qui tournent avec l'essaim | 3 capteurs sur le plateau (architecture C : radar 77 GHz, caméra télé, thermique), secteurs **fixes** vers l'avant (`sensor_architecture`) |
| Pose des capteurs = état vrai des drones | Pose du plateau **estimée** par ses capteurs de position (IMU + magnétomètre + GNSS, EKF `insfilterMARG`) ; l'erreur de localisation se propage aux détections (`estimate_platform_pose`, `platform_sensor_detections`, option `nav`) |
| Enveloppe = essaim | Enveloppe centrée sur le plateau, qui englobe toujours drones et câbles (rayon 18 m, de 5,4 m sous à 6,2 m au-dessus du plateau ; hyp.) |
| Budget par drone × N | Budget du plateau seul (`sensor_budget('C')`) |
| Décentralisé = 1 pisteur par drone | Décentralisé = 1 pisteur par capteur (centralisé reste le choix retenu) |

Inchangés : catalogue capteurs, modèle de détection au niveau objet, regroupement, suivi GNN + IMM centralisé (JPDA en option), risque CPA/TTC, métriques, scénarios S2, S3, S3b (altitudes ramenées au plateau pour garder l'enveloppe au même endroit).

L'ancienne étude (dynamique de l'essaim S0, S0b, S6, S1, faisabilité, modèle Simulink, capteurs sur les drones) est rangée dans `_archive\`, hors du chemin MATLAB. On la réactivera si l'on doit ajouter des capteurs sur les drones.

## Résultats, architecture C sur le plateau (26/11/2026, graine 7, pose estimée)

Budget : **1,36 kg, 52 W** pour tout le plateau (contre 5,4 kg / 208 W pour 4 drones équipés). Couverture : 28 % de l'horizon à 20 Hz ou plus (secteurs avant fixes).

Localisation du plateau (IMU type ICM-42688-P, magnétomètre, GNSS type NEO-M9N sans RTK) : **0,7 à 0,9 m RMS en position, 3 à 4° RMS en cap**. Le plateau ne manœuvre pas, donc les biais de l'IMU et le cap sont mal observés.

| Scénario | 1re détection | Temps d'alerte (pire menace) | Fréquence par objet | Fausses alertes | Suivi des mobiles |
|---|---|---|---|---|---|
| S2 ligne HT, clair | 102–104 m | 4,1 s | 3–15 Hz | 5 pistes (2 avec pose vraie) | – |
| S2 fumée 0,7 | 96–99 m | 3,7 s | 8–13 Hz | 1 | – |
| S2 nuit | 92–104 m | 2,2 s | 11–14 Hz | 1 | – |
| S3 drone intrus | 153 m | 5,9 s | 15 Hz | 0 | 7,0 m RMS (1,3 m avec pose vraie) |
| S3b oiseaux | 69–104 m | 1,8 s (1 goéland sur 8 sous 2,2 s) | 5–16 Hz | 0 | 3,7 m RMS |

À retenir :
- L'exigence de 30 m est tenue partout. 100 m est tenu sauf en fumée et pour les petits oiseaux.
- Aucun cas n'atteint 7 s d'alerte, comme avec les capteurs sur les drones.
- La fréquence par objet reste sous 20 Hz : le radar est à 20 Hz et ne détecte pas à chaque balayage.
- L'erreur de cap de la localisation dégrade surtout le suivi des objets mobiles (×5 sur S3) et ajoute des fausses alertes près de la ligne HT. Un GNSS bi-antenne ou une meilleure centrale réduirait ce poste (à arbitrer, voir 03_QUESTIONS_CLIENT).
- Les secteurs fixes ne voient ni les côtés ni l'arrière. Les obstacles plus lents que l'essaim arrivent par l'avant, mais un obstacle qui croise de côté n'est vu que tard. Les variantes C4_EXT et C4_2R, ou le LiDAR 360° en option (`lidar360`), couvrent les côtés.

Pour comparer avec la pose vraie : `scenario_config('S3', 'nav', 0)`.

## Reproduire

```matlab
startup_sim
run_perception_campaign('reset')
run_perception_campaign('S2', 'clair', 'C')   % puis 'fumee', 'nuit' ; S3 et S3b en 'clair'
campaign_summary
sensor_budget('C')
run_all_tests                                 % 23 tests, dont 7 sur les LiDAR RoboSense (lidar_robosense.md, architectures_lidar.md)
```

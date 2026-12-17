# Simulateur de perception : charge instrumentée (MATLAB)

Simulateur de référence du projet ESTACA × Safran (Novalta) « perception de l'environnement pour un essaim de drones transportant une charge suspendue ».

> **Depuis le 26/11/2026 : capteurs sur la charge.** Les capteurs de position et de perception sont montés sur un plateau fixe qui porte l'équipement. La trajectoire du plateau est imposée (ligne droite, 50 km/h, palier). Les drones ne sont pas simulés : ils ne comptent que dans le volume à protéger. La charge utile est hors périmètre. Si la charge seule ne suffit pas, on ajoutera des capteurs sur les drones.

La chaîne simulée :

1. monde et scénario (relief, arbres, lignes HT, drones tiers, oiseaux, fumée, nuit) ;
2. mouvement imposé du plateau ;
3. localisation du plateau (IMU + magnétomètre + GNSS, filtre de Kalman étendu) ;
4. détections des capteurs de perception (modèles interchangeables) ;
5. regroupement, suivi multi-obstacles ;
6. identification des obstacles (classe par caméra, guidée par le LiDAR, fusionnée dans le pisteur) ;
7. risque de collision (temps avant le volume protégé) et métriques par rapport aux exigences Novalta (08/12, `init/exigences.m`) : identification à 40 m de la charge (30 m du bord du volume R 10 m × H 15 m), 5 Hz minimum (cible 10 Hz), préavis ≥ 2,2 s, système < 5 kg.

**Scénario de référence depuis le 16/12** : scénario unique Novalta, `scenario_config('SU')` (forêt traversée par une ligne HT, puis arrivée sur le chantier). S2, S3, S3b restent disponibles en option.

Configuration requise : MATLAB R2026b et Sensor Fusion and Tracking Toolbox.

**Travail à deux** : lire `CLAUDE.md` (règles de travail, branches + PR) et le suivi `suivi/` (01 contexte figé, 02 état actuel, 03 questions client) avant toute modification.

> **Avant-projet.** Toutes les valeurs physiques et capteurs sont des **hypothèses plausibles**. Elles sont regroupées dans `init\` et marquées « hyp. », en attendant les valeurs Safran.

## Démarrage rapide

```matlab
startup_sim
run_SU                      % SCÉNARIO UNIQUE (16/12) : forêt + ligne HT, puis chantier (docs\scenario_unique.md)
R = run_perception_scenario(scenario_config('SU', 'arch', 'V8'))   % scénario unique Novalta, base V8 (Airy + 3 caméras)
identification_benchmark    % identification des menaces sur SU (V8, V8_AXE, V1 ; 3 méthodes de fusion)
sensor_budget({'V1', 'V8', 'V8_AXE', 'C_ARS548'})   % masse système (< 5 kg), champ exigé, préavis par classe
exigences                   % toutes les exigences Novalta (une seule source)
run_S2_pylone               % ligne HT et pylône en croisière (forêt)
run_S3_intrus               % drone tiers lent en route de collision (montagne)
run_S3b_oiseaux             % vol de goélands (mer)
sensor_budget('C')          % masse / puissance / coût / couverture du plateau ; sensor_budget('all') : A–D, L1–L4, C_ARS548, R1–R4
plot_architecture_fov({'C', 'L1', 'L2', 'L3', 'L4'})   % champs de vue des architectures (dessus + profil)
lidar_benchmark             % compare les 17 LiDAR RoboSense du tableau sur SU (option 'scenarios', {'S2', 'S3', 'S3b'}) (sans toolbox)
radar_benchmark             % idem pour les 6 radars du tableau (ARS 548, DRVEGRD 152 / 169, MR72, IWR6843, EchoFlight)
run_mc_campaign('capteurs')  % Monte-Carlo variantes de C (relancer jusqu'à « RESTANT 0 »), puis mc_summary('capteurs')
run_mc_campaign('radars')    % C avec chaque radar réel, puis mc_summary('radars') ; 'mixtes' : R1–R4
run_mc_campaign('algos')     % GNN/JPDA, CV/IMM, centralisé/décentralisé, puis mc_summary('algos')
export_synthese_client      % chiffres de la présentation client (evaluation\synthese_client.json)
export_rsim('V8')           % LiDAR de V8 vers RSim (simulateur Rust léger, API AirSim) : docs\rsim.md
compare_rsim('export')      % concordance des impacts LiDAR MATLAB / RSim (puis compare_rsim() avec RSim lancé)
run_all_tests               % tests unitaires et de bout en bout
```

En PowerShell, les guillemets sont nécessaires à cause des espaces dans le chemin :

```powershell
cd "<dossier du clone projet-novalta>"
matlab -batch "startup_sim; run_S2_pylone"
```

## Modularité : tout changer sans toucher au code

| Pour changer… | Faire |
|---|---|
| L'architecture capteurs | Un seul paramètre : `ARCH = 'C'` en tête de `run_S2_pylone`, ou `scenario_config('S2', 'arch', 'D')`. |
| Les vraies valeurs capteurs | `init\sensor_catalog.m` uniquement (une structure par capteur, prix `price_eur` compris). |
| Les LiDAR RoboSense (specs, prix) | Le classeur `docs\specs_capteurs_lidar_camera.xlsx`, puis `make_lidar_rs_catalog` (régénère `init\sensor_catalog_lidar_rs.m`). Voir `docs\lidar_robosense.md`. |
| Tester un LiDAR RoboSense | `scenario_config('S2', 'arch', 'LIDAR_RS_EM4')` (LiDAR seul) ou `'C+lidar_rs_m1p'` (ajout à une architecture). |
| Jouer une architecture LiDAR proposée | `scenario_config('S2', 'arch', 'L2')` : L1 (2 M1 Plus empilés), L2 (radar + 2 EMX empilés), L3 (EM4 + 2 E1R latéraux), L4 (M2 + Fairy 360°). Voir `docs\architectures_lidar.md`. |
| Les radars réels (specs, prix) | Feuille « Radar » du même classeur (SER par classe dans « Paramètres »), puis `make_radar_catalog` (régénère `init\sensor_catalog_radar.m`). Voir `docs\radars_reels.md`. |
| Tester un radar réel | `'RADAR_ARS548'` (radar seul), `'C_ARS548'` (C avec ce radar à la place du radar générique), `'C_ARS548+radar_mr72@90+radar_mr72@-90'` (composition : `capteur@lacet@site` en degrés, radars et LiDAR mélangés possibles). |
| Jouer une architecture radar / mixte | `scenario_config('S2', 'arch', 'R1')` : R1 (ARS 548 + 2 MR72 sur les flancs), R2 (2 ARS 548 empilés), R3 (ARS 548 + 2 EMX), R4 (ARS 548 + EchoFlight). Campagne : `run_mc_campaign('mixtes')` ; liste modifiable dans `init\radar_variants.m`. |
| Brancher un modèle réaliste de LiDAR ou de caméra | Champ `model` du capteur dans `sensor_catalog` (voir `docs\brancher_modele_capteur.md`). |
| Simuler les LiDAR à grille dans RSim (monde en blocs) | `export_rsim(ARCH)`, lancer RSim, puis `scenario_config(..., 'lidar_model', 'sensor_model_rsim')` (voir `docs\rsim.md`). |
| Une nouvelle architecture, l'orientation des capteurs | Ajouter un cas dans `init\sensor_architecture.m` (montage dans le repère du plateau). |
| Ajouter un LiDAR 360° sous le plateau | `scenario_config('S2', 'lidar360', 1)` (option). |
| La trajectoire, la vitesse du plateau | `init_platform('p0', [x; y; z], 'V', 13.9, 'cap', 0)` ; dans un scénario : `cfg.center`, `cfg.h`, `cfg.V`, `cfg.cap`. |
| L'enveloppe à protéger (drones, câbles) | `init_platform('rayon_essaim', 13, 'h_drones', 1.2, 'marge', 5)` (hyp.). |
| La localisation | `scenario_config('S3', 'nav', 0)` : pose vraie au lieu de la pose estimée. |
| L'environnement, la fumée, la nuit | `scenario_config('S2', 'smoke', 0.7, 'night', 1)` ; `init_world('foret' \| 'montagne' \| 'mer' \| 'depose')`. |
| Le filtre de suivi | `scenario_config('S3', 'filter', 'cv')` (`'cv'` : `initcvekf`, `'imm'` : `initekfimm`). |
| L'association, la fusion | `scenario_config('S3', 'assoc', 'jpda', 'mode', 'decentral')`. |
| Un obstacle | `make_obstacle(nom, classe, forme, ...)`, que l'on ajoute à `cfg.objects`. |

## Structure

```
projet-novalta\
├── startup_sim.m
├── init\            sensor_catalog (capteurs candidats, prix), sensor_architecture (A/B/C/D + variantes
│                    de C + architectures LiDAR L1–L4 + radar / mixtes R1–R4 + LIDAR_<ID> / RADAR_<ID> / C_<ID>
│                    + composition « + » avec capteur@lacet@site), sensor_catalog_lidar_rs et
│                    sensor_catalog_radar (générés), make_lidar_rs_catalog, make_radar_catalog,
│                    lidar_catalog_entry, radar_catalog_entry, radar_variants, init_sensor_params,
│                    init_platform, init_world
├── functions\
│   ├── platform\    platform_state (mouvement imposé du plateau)
│   ├── world\       terrain, obstacles, fumée
│   ├── sensors\     platform_nav_data (IMU, GNSS), platform_sensor_detections, models\ (modèles capteurs :
│   │                sensor_model_objet par défaut, sensor_model_lidar_raycast pour les LiDAR du tableau)
│   ├── perception\  estimate_platform_pose, cluster_detections, run_tracker, collision_envelope,
│   │                assess_collision_risk
│   └── utils\       quaternions
├── scenarios\       run_S2_pylone, run_S3_intrus, run_S3b_oiseaux, scenario_config,
│                    run_perception_scenario, run_perception_campaign, run_mc_campaign,
│                    run_radar_detection_study (radars seuls, sans toolbox)
├── evaluation\      perception_metrics, gospa_metric, sensor_budget, campaign_summary, mc_summary,
│                    export_synthese_client, lidar_benchmark (+ lidar_benchmark\ : CSV, figure),
│                    radar_benchmark (+ radar_benchmark\), plot_architecture_fov ;
│                    figures\ (seulement l'architecture C) ;
│                    mc\ (Monte-Carlo, *_synthese.csv ; radars\, radars_detection\, mixtes\)
├── tests\           test_perception, test_rsim, run_all_tests
├── docs\            plateau_capteurs.md (montage, résultats), brancher_modele_capteur.md, rsim.md (LiDAR simulés par RSim),
│                    lidar_robosense.md, architectures_lidar.md (L1–L4), radars_reels.md (radars, R1–R4),
│                    specs_capteurs_lidar_camera.xlsx (tableau LiDAR, caméras, radars, prix),
│                    algorithmes.md (recensement des algorithmes), demo_reunion_algorithmes.md (démo),
│                    principe_capteurs.md (radar, LiDAR, caméra), archi_camera_radar.md,
│                    charge_calcul.md (P4), choix_architecture_40m.md, identification.md, hypotheses.md
├── lidar_study\     étude LiDAR autonome (MATLAB pur) : lecture du tableau, scènes 3D forêt / BTP
└── _archive\        ancienne étude (dynamique de l'essaim, capteurs sur les drones, Simulink).
                     Hors du chemin MATLAB, gardée pour revenir à des capteurs sur les drones.
```

## Conventions

- Unités SI ; les degrés ne servent qu'aux affichages.
- Repère monde **ENU** (x Est, y Nord, z vers le haut). Repère du plateau **FLU**, x = route sol.
- Quaternion `q = [w; x; y; z]`, corps → monde.
- Fichiers en anglais, commentaires en français, constantes de scénario en MAJUSCULES en tête de script.

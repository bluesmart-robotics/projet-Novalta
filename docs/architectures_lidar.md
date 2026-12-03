# Architectures LiDAR pour la charge : proposition (26/11/2026)

But : voir les obstacles devant la charge assez tôt pour que l'essaim de drones qui la porte puisse les éviter. Ce document :
- rappelle les architectures déjà étudiées ;
- en déduit ce qu'il faut voir ;
- propose **4 architectures LiDAR** (L1 à L4), bâties avec les LiDAR RoboSense du tableau `docs\specs_capteurs_lidar_camera.xlsx`.

Elles sont prêtes à être jouées dans le simulateur (`sensor_architecture('L1')`… `'L4'`).

Repères : (M) mesuré dans le simulateur ; (R) raisonné, non simulé ; (hyp.) hypothèse.

## 1. Ce qui a déjà été étudié

Architectures montées sur le plateau (secteurs fixes vers l'avant, calculateur Jetson Orin NX). Coût : capteurs + calculateur, à l'unité, hors intégration (prix relevés le 26/11/2026).

| Arch. | Capteurs | kg / W | Coût | Résultats (M) | Avis |
|---|---|---|---|---|---|
| A | stéréo + thermique + radar 60 GHz | 0,7 / 34 | 5,2 k€ | ligne HT vue à 29–32 m | écartée |
| B | LiDAR Livox Avia + stéréo + radar 60 GHz | 1,3 / 43 | 3,3 k€ | ligne 77 m, 32–36 m dans la fumée ; drone 59 m | écartée pour l'incendie |
| **C** | **radar 77 GHz + caméra télé + thermique** | **1,4 / 52** | **6,9 k€** | **ligne 100–104 m (96 m fumée), drone 153 m, oiseaux 69 m ; préavis 2 à 6 s** | **recommandée jusqu'ici** |
| D | LiDAR Avia + radar 77 GHz + caméra événementielle | 1,9 / 61 | 10,0 k€ | proche de C, meilleure de nuit ; pistes fantômes | écartée |
| C_LARGE | radar 77 GHz « coin » 150° + télé + thermique | 0,9 / 38 | 5,8 k€ | 41 % de l'horizon ; portée −40 % dans la fumée | variante |
| C4_EXT | C + radar grand angle vers la droite | 1,8 / 62 | 8,0 k€ | voit les côtés ; menaces vues au même moment | variante |
| C4_2R | C + 2e radar 77 GHz décalé de 60° | 2,2 / 76 | 9,2 k€ | idem | variante |
| option | + LiDAR Mid-360 sous le plateau | +0,4 / +8 | +0,9 k€ | 360° à 10 Hz, ~40 m | option |

Limites de C relevées :
- l'objectif de 7 s de préavis n'est jamais atteint ;
- la fréquence par obstacle reste sous 20 Hz (radar 20 Hz, Pd < 1) ;
- **le site couvert devant ne va que de −30° à +10°** : un câble 10 m au-dessus de la trajectoire n'est plus vu à moins de 57 m.

Étude des 17 LiDAR RoboSense (`docs\lidar_robosense.md`) : par temps clair, les LiDAR frontaux longue portée (M1 Plus, M2, EMX, EM4) voient la ligne HT, le drone et les oiseaux bien plus tôt que C. Mais :
- ils tournent tous à 10 Hz ;
- chacun n'a que 20 à 27° de champ vertical.

## 2. Ce qu'il faut voir pour éviter

**En azimut, 120° devant suffisent pour les menaces (R).** Un obstacle plus lent que l'essaim (13,9 m/s) qui est en route de collision arrive sous un relèvement constant, au plus asin(v_obstacle / 13,9) de l'axe. Cela fait :
- 46° pour un drone à 10 m/s ;
- 60° pour un oiseau à 12 m/s.

Un LiDAR automobile de 120° (±60°) voit donc toutes les menaces des scénarios. Les côtés ne servent qu'à **vérifier la trajectoire d'évitement** (on vire vers un côté qu'on doit savoir libre) et à la dépose.

**En site, il faut environ ±20° (R).** L'enveloppe va de 5,4 m sous le plateau à 6,2 m au-dessus. Pour voir toute la tranche de vol, il faut :
- −3,1° à +3,5° à 100 m ;
- −10° à +12° à 30 m.

S'y ajoutent :
- une montée ou une descente d'évitement d'une douzaine de mètres, qui doit être libre ;
- la canopée et le relief en dessous.

Un seul LiDAR de 25° ne couvre pas les deux. D'où l'idée d'**en empiler deux**, l'un relevé, l'autre abaissé.

**En distance, environ 80 à 100 m (R, hyp. : accélérations de l'essaim avec charge suspendue).**
- Écart latéral de 18 m (rayon de l'enveloppe) à 1,5 m/s² : ≈ 4,9 s.
- Avec ≈ 1 s de décision, il faut ≈ 6 s, soit ≈ 85 m.
- Arrêt à 1,5 m/s² : 64 m, plus 14 m de réaction.
- C'est cohérent avec la cible du client : 100 m, 7 s.
- Pour les conducteurs, il faut de la marge : leur portée dépend de la divergence du faisceau, qui n'est pas publiée.

**En fréquence, 20 Hz par obstacle (exigence).** Deux LiDAR à 10 Hz qui se recouvrent sur la tranche de vol, synchronisés en opposition de phase par gPTP, la rafraîchissent à 20 Hz.

## 3. Les quatre architectures proposées

| | L1 – LiDAR empilés | L2 – Tout temps | L3 – Haute résolution + flancs | L4 – Frontal + 360° |
|---|---|---|---|---|
| Capteurs | 2 × M1 Plus (120° × 25°) | radar 77 GHz + 2 × EMX (120° × 20°) | EM4 (120° × 27°) + 2 × E1R (120° × 90°) | M2 (120° × 25°) + Fairy 96 lignes (360° × 32°) |
| Montage | face avant, l'un sur l'autre : +8,5° et −8,5° | radar −5° ; EMX +6° et −6° | EM4 devant −5° ; E1R à ±90° (flancs) | M2 devant −5° ; Fairy à plat sur un mât 0,5 m sous le plateau |
| Calculateur | Orin NX (1,6 Mpts/s) | Orin NX (5,8 Mpts/s, hyp.) | AGX Orin (EM4 : 6 à 26 Mpts/s) | Orin NX (2,9 Mpts/s) |
| Site couvert dans l'axe | **−21° à +21°** | −20° à +16° | −18° à +8° | −18° à +16° |
| Horizon vu (toutes cadences) | 33 % | 33 % | 83 % | **100 %** |
| Tranche de vol à 100 m | **20 Hz** (recouvrement ±4°) | 40 Hz (radar + 2 EMX) | 10 Hz | 20 Hz (M2 + Fairy, objets épais) |
| Masse / puissance (+20 % intégration) | 1,96 kg / 60 W | 2,58 kg / 84 W | 2,69 kg / 96 W | **1,55 kg / 54 W** |
| Coût (à l'unité, hors intégration) | **5,5 k€** | 8,4 k€ | 8,8 k€ | 5,7 k€ |
| Rôle | le LiDAR seul, au plus simple : ton idée des 2 LiDAR empilés | garde le radar (fumée, vitesse Doppler) | portée maxi sur les fils, flancs pour l'évitement | tour d'horizon complet au moindre poids |

Pour comparaison, C : site −30° à +10°, horizon 28 %, tranche 50 Hz nominaux, 1,36 kg / 52 W, 6,9 k€.

Figure des champs (vue de dessus et profil, portée sur un conducteur) : `evaluation\figures\architectures_lidar_champs.png` (`plot_architecture_fov`).

## 4. Résultats simulés (M)

Banc `lidar_benchmark` : graine 7, pose vraie, **sans suivi ni alerte**. La distance est celle de la première détection de la menace vue le plus tard. Entre parenthèses : le préavis maximal possible et la fréquence de mise à jour effective sur cette menace. `*` : vue dès la première trame, donc la distance est limitée par le scénario.

| Arch. | S2 ligne HT, clair | S2 fumée 0,7 | S2, faisceau 1 mrad | S3 drone intrus | S3b oiseaux (pire) |
|---|---|---|---|---|---|
| C | 100 m (6,0 s ; 38 Hz) | 96 m (5,6 s ; 21 Hz) | 100 m | 153 m (7,9 s ; 15 Hz) | 69 m (2,9 s) |
| B | 77 m (4,2 s ; 15 Hz) | 32 m (1,0 s) | 77 m | 59 m (2,4 s) | 1 goéland jamais vu |
| **L1** | **180 m (11,7 s ; 20 Hz)** | 92 m (5,3 s ; 20 Hz) | 99 m (5,8 s) | **200 m (10,7 s ; 20 Hz)** | 128 m* (6,4 s) |
| **L2** | 200 m (13,1 s ; 27 Hz) | **102 m (6,1 s ; 33 Hz)** | **106 m (6,4 s)** | **282 m (15,5 s ; 28 Hz)** | 128 m* (9,0 s) |
| L3 | ≥ 296 m* (20,0 s ; 10 Hz) | **153 m (9,7 s ; 10 Hz)** | **139 m (8,7 s)** | 289 m (15,8 s ; 11 Hz) | 128 m* (9,0 s) |
| L4 | 200 m (13,1 s ; 13 Hz) | 101 m (6,0 s ; 13 Hz) | 106 m (6,3 s) | 249 m (13,5 s ; 14 Hz) | 128 m* (9,0 s) |

Détails : `evaluation\lidar_benchmark\lidar_benchmark_*_C_B_L1_L2_L3_L4*.csv` et `.png`.

Ce qu'on en tire :
- **L1 (2 M1 Plus empilés) fait au moins aussi bien que C pour moins cher.**
  - Ligne HT : 99 m avec un faisceau réaliste de 1 mrad (C : 100 m), 180 m avec des rayons idéaux.
  - Drone : 200 m (C : 153 m). Oiseaux : 128 m et plus (C : 69 m).
  - **20 Hz** sur toutes ces menaces grâce au recouvrement.
  - Site de ±21° au lieu de −30° / +10°.
  - Il coûte 5,5 k€ contre 6,9 k€, mais pèse 0,6 kg et consomme 8 W de plus.
  - Son point faible est la fumée : 92 m, à peine sous C dans le modèle. Le modèle de fumée du LiDAR est simple (facteur 0,3) ; une fumée très dense peut l'aveugler.
- **L2 est le meilleur compromis pour la lutte contre l'incendie.**
  - Le radar garde la fumée et mesure la vitesse.
  - Les EMX tiennent ≥ 100 m sur la ligne même avec 1 mrad, et voient le drone à 282 m.
  - Fréquence de 27 à 34 Hz.
  - Prix : 2,6 kg, 84 W, 8,4 k€.
- **L3 donne la plus grande portée sur les fils** (139 à 296 m selon la divergence, 153 m dans la fumée) et voit les flancs. Mais devant, il n'y a qu'un LiDAR à 10 Hz, sous l'exigence. C'est aussi le plus gourmand : 96 W, AGX Orin. Le prix est celui de l'EM4 520 canaux, alors que la simulation utilise la fiche 1080 lignes.
- **L4 est le plus léger et le seul à voir tout l'horizon.** Devant, le M2 porte loin. Mais la tranche de vol n'est rafraîchie qu'à 13–15 Hz : le Fairy (80 m sur un fil) ne double le M2 que de près.

**Proposition.**
- **L2 comme candidate principale** pour la mission incendie.
- **L1 comme variante légère et économique** si la fumée dense n'est pas dimensionnante (montagne, chantier BTP), ou en complément du radar de C : `'C+lidar_rs_m1p'`.
- L3 et L4 restent à rejouer si Safran demande de voir les flancs pendant l'évitement ou un tour d'horizon complet.

## 5. Les essayer dans le simulateur

```matlab
startup_sim
sensor_budget('all')                                      % A–D et L1–L4 : masse, W, coût, champs, Hz sur la tranche
plot_architecture_fov({'C', 'L1', 'L2', 'L3', 'L4'})     % champs de vue (dessus + profil)
lidar_benchmark('lidars', 'aucun', 'ref', {'C', 'L1', 'L2', 'L3', 'L4'})        % banc sans toolbox (~3 min)
lidar_benchmark('lidars', 'aucun', 'ref', {'C', 'L1', 'L2'}, 'scenarios', {'S2'}, 'smoke', 0.7)
run_perception_scenario(scenario_config('S2', 'arch', 'L2'))                 % chaîne complète (SFTT)
run_perception_scenario(scenario_config('S3', 'arch', 'L1', 'filter', 'imm'))
```

Créer sa propre architecture :
- copier un cas `L1`… `L4` de `init\sensor_architecture.m` et changer les LiDAR (`lidar_rs_<modèle>`), le site (`pitch`), le lacet (`yaw`) ou la position (`r`) ;
- ou composer à la volée : `sensor_architecture('C+lidar_rs_m1p')`.

## 6. Limites et points à confirmer

- **Chaîne complète non jouée.** Le suivi, l'alerte, les fausses alertes et la précision demandent la Sensor Fusion and Tracking Toolbox. Les 6 architectures sont prêtes : il suffit de lancer `run_perception_scenario` sur un poste équipé.
- **Évitement non simulé.** La trajectoire du plateau reste imposée. Les besoins en distance et en champ du § 2 sont raisonnés à partir d'accélérations supposées de l'essaim.
- **Opposition de phase.** Dans le simulateur, la phase de chaque capteur est tirée au hasard. Sur le plateau réel, il faudra synchroniser les deux LiDAR (gPTP) pour obtenir 20 Hz réguliers.
- **Montage.**
  - Pas de masquage par le plateau, les câbles ou les drones.
  - Le Fairy de L4 doit être sous le plateau sur un mât d'environ 0,5 m, sinon le plateau masque la moitié haute de son champ. Si la charge utile pend sous le plateau, il faut le placer sur un coin.
  - Les E1R de L3 sont aux flancs du plateau.
- **Hypothèses de modèle** (`init\lidar_catalog_entry.m`) :
  - réflectivités par classe, divergence (le facteur le plus sensible pour les fils), 2 impacts pour détecter, fumée ×0,3 ;
  - masses et puissances supposées pour EMX, EM4 et M2 ;
  - un Orin NX supposé suffire pour 2 EMX.

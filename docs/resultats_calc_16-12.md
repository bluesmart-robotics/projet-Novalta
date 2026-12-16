# Résultats des calculs MATLAB – 16/12/2026

Repo `bluesmart-robotics/projet-novalta`, branche `main` au commit `fd3a152`, cloné dans `B:\Vibe coding\drone novalta\projet-novalta-calc` (clone jetable : rien n'a été commité ni poussé). MATLAB R2026b, `matlab -batch`.

Architectures :
- **CR1** = `RADAR_ARS548+cam_rpi_gs6@0@-10+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10`
- **CR2** = `CAM_RPI_GS6+radar_ars548@20@0+radar_ars548@-20@0+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10`
- **REF** = `LIDAR_AIRY+cam_rpi_gs6@0@-10+cam_rpi_gs6@45@-10+cam_rpi_gs6@-45@-10`

Remarque technique : sous `-batch`, `startup_sim` n'est pas trouvé tant qu'on ne fait pas `cd` dans le clone. Le chemin MATLAB de ce PC référence aussi l'ancien dossier `Simulateur` ; je l'ai retiré du chemin dans chaque script pour être sûr d'utiliser le code du repo.

> **Décision client (16/12, 09h51)** : l'architecture de base reste le LiDAR avec des caméras (REF). Les variantes avec radar (CR1, CR2) sont jugées trop coûteuses. Elles ne servent plus que de comparaison.
> Ce que ça implique d'après les chiffres ci-dessous : sur S2 avec la chaîne complète, REF tient le préavis de 2,2 s pour 1 conducteur HT sur 3 seulement (alerte à 39 et 26 m pour les deux autres). Elle a 10,7 fausses alertes par minute et n'identifie aucun conducteur. Ce sont les points à travailler sur la base LiDAR.

## Bloc A – Bilans (`sensor_budget`), lancement de MATLAB compris : 14 s

| | CR1 | CR2 | REF |
|---|---|---|---|
| Masse du plateau (+20 % intégration) | 1,27 kg | 1,83 kg | 0,91 kg |
| Masse capteurs + calculateur (sans les 20 %) | 1,06 kg | 1,52 kg | 0,76 kg |
| Puissance (+20 %) | 49 W | 61 W | 37 W |
| Énergie 1 h / batterie | 49 Wh / 0,25 kg | 61 Wh / 0,31 kg | 37 Wh / 0,19 kg |
| Coût indicatif (€ HT) | 3 327 | 5 054 | 1 950 |
| Calculateur choisi | Jetson Orin NX 16 Go | Jetson Orin **Nano** 8 Go | Jetson Orin NX 16 Go |
| Portée « ligne » (clair / fumée / nuit) | 95 / 90 / 95 m | 95 / 90 / 95 m | 40 / 6 / 8 m |
| Portée pylône | 239 m | 239 m | 100 m |
| Couverture azimutale | 37 % | 39 % | 37 % (50 % toutes cadences) |
| Tranche de vol à 100 m rafraîchie à | 50 Hz | 70 Hz | 30 Hz |

Le choix du calculateur (Nano pour CR2, NX pour les deux autres) est surprenant : CR2 a plus de capteurs. C'est à vérifier dans la règle de choix de `sensor_budget`.

## Bloc B – Banc de détection S2, sans pisteur (`camera_benchmark`, `'figures', false, 'save', false`) : 29 s de calcul (36 s au total)

Il y a 3 menaces dans S2, les conducteurs de la ligne HT. Le banc utilise la pose vraie.

| Archi | Menace | Entrée enveloppe (s) | 1re détection (s) | Distance 1re détection | Préavis | Fréq. détection |
|---|---|---|---|---|---|---|
| CR1 | conducteur_1_1 | 20,05 | 12,45 | 123 m | 7,6 s | 20 Hz |
| CR1 | conducteur_1_2 | 20,35 | 13,15 | 117 m | 7,2 s | 22 Hz |
| CR1 | conducteur_1_3 | 20,60 | 13,50 | 116 m | 7,1 s | 23 Hz |
| CR2 | conducteur_1_1 | 20,05 | 12,57 | 121 m | 7,5 s | 35 Hz |
| CR2 | conducteur_1_2 | 20,35 | 13,33 | 115 m | 7,0 s | 38 Hz |
| CR2 | conducteur_1_3 | 20,60 | 13,12 | 122 m | 7,5 s | 34 Hz |
| REF | conducteur_1_1 | 20,05 | 17,69 | 50 m | 2,4 s | 24 Hz |
| REF | conducteur_1_2 | 20,35 | 18,09 | 49 m | 2,3 s | 26 Hz |
| REF | conducteur_1_3 | 20,60 | 18,33 | 49 m | 2,3 s | 22 Hz |

Synthèse (menace vue le plus tard) : CR1 116 m / 7,1 s ; CR2 115 m / 7,0 s ; REF 49 m / 2,3 s. Les trois architectures voient les 3 menaces sur 3 et respectent le préavis de 2,2 s.

## Bloc C – Chaîne complète S2 (suivi CV/GNN + identification, figures désactivées via `cfg.figures = false`) : 46 s au total

`scenario_config` ne transmet pas l'option `'figures'` (elle est ignorée). J'ai donc mis `cfg.figures = false` après l'appel.

| | CR1 | REF |
|---|---|---|
| Temps de calcul | 26,4 s | 11,9 s |
| Localisation plateau (IMU + GNSS) | 0,73 m RMS, cap 2,95° | idem |
| Détections (dont fausses) | 18 793 (46) | 8 673 (30) |
| Pistes confirmées simultanées max | 25 | 14 |
| Distance de 1re piste c1 / c2 / c3 | 112 / 112 / 112 m | 93 / 39 / 27 m |
| Distance d'alerte c1 / c2 / c3 | 102 / 101 / 94 m | 93 / 39 / 26 m |
| Temps d'alerte c1 / c2 / c3 | 6,0 / 6,1 / 5,5 s | 5,5 / 1,6 / 0,6 s |
| Préavis 2,2 s respecté | 3/3 | 1/3 |
| Fausses alertes | 1 piste (2,1/min, 0,3 s cumulées) | 5 pistes (10,7/min, 3,5 s) dont 2 sur objets réels proches (conducteur_2_1, pylone_2) |
| Fausses pistes / ruptures | 9 / 0 | 1 / 0 |
| GOSPA (mobiles < 100 m) | 3,8 m | 4,1 m |
| Calcul / pas | 26,5 ms | 12,9 ms |
| **Identification (`R.I`)** | **0/3 identifiées**, 0 à ≥ 40 m, 1 mauvaise classe confirmée | **0/3 identifiées**, 0 à ≥ 40 m, 3 mauvaises classes confirmées |

Sur S2, aucun conducteur de la ligne HT n'est identifié, quelle que soit l'architecture. C'est différent du « 8 menaces sur 11 identifiées à 40 m en forêt » annoncé pour le commit 8828b07, qui porte sans doute sur un autre jeu de menaces. Je n'ai pas pu extraire la classe erronée attribuée (`I.menaces.classe_id`) : à la fin, MATLAB a refusé de redémarrer (erreur de licence MathWorks 5201, « Unable to communicate with required MathWorks services »). Les données sont sauvegardées dans le scratchpad et je peux relancer l'extraction.

## Bloc D – Vérification du guide de démo (`docs/demo_reunion_algorithmes.md`) : 248 s au total

| Commande | Résultat | Temps |
|---|---|---|
| `run_perception_scenario(scenario_config('S2','arch','C_ARS548'))` | OK (2 figures PNG enregistrées) | 52 s (suivi 15,5 s) |
| … avec `'filter','imm'` | OK | 81 s (suivi 59 s, 104 ms/pas) |
| … avec `'assoc','jpda'` | OK | 37 s (suivi 15,5 s) |
| `tester_blocs(false)` | OK : 56 blocs sur 56 | 22 s |

Chiffres C_ARS548 (pour mémoire), temps d'alerte c1 / c2 / c3 :
- CV/GNN : 6,0 / 4,6 / **−0,6 s** (c3 alerté à 10 m)
- IMM : 4,5 / 4,8 / 3,6 s
- JPDA : 5,9 / 6,3 / **−0,6 s**

Identification 0/3 dans les trois cas. Pendant la démo, l'IMM prend environ 1 min 20 : à prévoir, ou bien lancer le calcul avant la réunion.

## Essais d'amélioration de la base LiDAR (REF) – S2, chaîne complète

Lancés le 16/12 depuis le clone `Simulateur`, branche `claude/essais-base-lidar-16-12`. Variantes testées :
- REF seule, puis REF + caméra télé dans l'axe (`+cam_rpi_gs16@0@0`, notée G16) ;
- filtre de suivi CV ou IMM ;
- confirmation des pistes [3 5] (défaut) ou [2 3], via la nouvelle option `cfg.confirm` ;
- graines de bruit 7, 11 et 23.

Préavis = entrée du conducteur dans l'enveloppe (20,05 / 20,35 / 20,6 s) − instant d'alerte. Exigence : préavis ≥ 2,2 s.

Bilan REF + GS16 (`sensor_budget`) : 1,12 kg avec les +20 % d'intégration (0,94 kg sans), 38 W, 2 037 € HT, Orin NX. Par rapport à REF, c'est 0,2 kg, 1 W et 87 € de plus.

### Synthèse sur 3 graines (9 couples conducteur × graine par variante)

| Variante | Préavis ≥ 2,2 s | Préavis le plus court | Fausses alertes / min (moy.) | Fausses pistes (moy.) | Calcul |
|---|---|---|---|---|---|
| REF CV [3 5] (défaut) | 2/9 | −0,2 s | 10,7 | 1,0 | 16 s |
| REF IMM [3 5] | 2/9 | 0,1 s | 12,9 | 1,0 | 38 s |
| REF CV [2 3] | 2/9 | 0,2 s | 12,2 | 2,0 | 10 s |
| REF IMM [2 3] | 2/9 | 0,1 s | 14,3 | 2,3 | 34 s |
| **G16 CV [3 5]** | **9/9** | 2,2 s | 12,2 | 1,7 | 12 s |
| G16 IMM [3 5] | 9/9 | 2,6 s | 17,9 | 2,3 | 40 s |
| G16 CV [2 3] | 9/9 | 2,5 s | 13,6 | 3,7 | 12 s |
| G16 IMM [2 3] | 8/9 | 2,2 s | 17,9 | 5,0 | 40 s |

Identification : 0/3 conducteurs identifiés dans 23 essais sur 24. Seul G16 IMM [3 5], graine 23, en identifie 2/3.

Conclusions :
- **C'est la caméra GS16 dans l'axe qui fait tenir le préavis.** Avec elle, les alertes partent à 50–125 m au lieu de 15–93 m.
- L'IMM et la confirmation [2 3] ne règlent pas le problème de REF. Ils ajoutent des fausses alertes, et l'IMM triple le temps de calcul.
- Le meilleur compromis est G16 en CV avec la confirmation par défaut [3 5].
- Les fausses alertes restent élevées (≈ 9 à 15 / min selon la graine). C'est le prochain point à traiter.

### Détail par graine (distances d'alerte c1 / c2 / c3 ; préavis c1 / c2 / c3)

| Variante | Graine | Distance d'alerte (m) | Préavis (s) | ≥ 2,2 s | FA / min | Fausses pistes | Identification | Calcul |
|---|---|---|---|---|---|---|---|---|
| REF CV [3 5] | 7 | 93 / 39 / 26 | 5,5 / 1,6 / 0,6 | 1/3 | 10,7 | 1 | 0/3 (3 faux) | 17 s |
| REF CV [3 5] | 11 | 46 / 30 / 28 | 2,1 / 0,9 / 0,7 | 0/3 | 12,9 | 1 | 0/3 (2 faux) | 16 s |
| REF CV [3 5] | 23 | 66 / 44 / 15 | 3,4 / 1,9 / −0,2 | 1/3 | 8,6 | 1 | 0/3 (2 faux) | 15 s |
| REF IMM [3 5] | 7 | 93 / 39 / 27 | 5,5 / 1,6 / 0,6 | 1/3 | 12,9 | 1 | 0/3 (3 faux) | 38 s |
| REF IMM [3 5] | 11 | 46 / 37 / 28 | 2,1 / 1,4 / 0,7 | 0/3 | 15,0 | 1 | 0/3 (3 faux) | 42 s |
| REF IMM [3 5] | 23 | 65 / 42 / 19 | 3,4 / 1,8 / 0,1 | 1/3 | 10,7 | 1 | 0/3 (2 faux) | 34 s |
| REF CV [2 3] | 7 | 93 / 32 / 28 | 5,5 / 1,1 / 0,7 | 1/3 | 15,0 | 5 | 0/3 (3 faux) | 11 s |
| REF CV [2 3] | 11 | 40 / 45 / 41 | 1,6 / 2,0 / 1,7 | 0/3 | 12,9 | 1 | 0/3 (2 faux) | 10 s |
| REF CV [2 3] | 23 | 70 / 44 / 21 | 3,8 / 1,9 / 0,2 | 1/3 | 8,6 | 0 | 0/3 (3 faux) | 10 s |
| REF IMM [2 3] | 7 | 93 / 37 / 28 | 5,5 / 1,4 / 0,7 | 1/3 | 19,3 | 5 | 0/3 (3 faux) | 35 s |
| REF IMM [2 3] | 11 | 32 / 37 / 41 | 1,1 / 1,4 / 1,7 | 0/3 | 17,2 | 1 | 0/3 (3 faux) | 33 s |
| REF IMM [2 3] | 23 | 68 / 42 / 19 | 3,6 / 1,8 / 0,1 | 1/3 | 6,4 | 1 | 0/3 (2 faux) | 35 s |
| G16 CV [3 5] | 7 | 118 / 117 / 121 | 7,2 / 7,2 / 7,4 | 3/3 | 12,9 | 1 | 0/3 (2 faux) | 13 s |
| G16 CV [3 5] | 11 | 124 / 49 / 95 | 7,7 / 2,2 / 5,5 | 3/3 | 15,0 | 1 | 0/3 (3 faux) | 12 s |
| G16 CV [3 5] | 23 | 117 / 106 / 96 | 7,2 / 6,4 / 5,6 | 3/3 | 8,6 | 3 | 0/3 (3 faux) | 12 s |
| G16 IMM [3 5] | 7 | 118 / 117 / 121 | 7,2 / 7,2 / 7,4 | 3/3 | 17,2 | 4 | 0/3 (2 faux) | 41 s |
| G16 IMM [3 5] | 11 | 124 / 53 / 85 | 7,7 / 2,6 / 4,8 | 3/3 | 15,0 | 0 | 0/3 (3 faux) | 37 s |
| G16 IMM [3 5] | 23 | 117 / 106 / 78 | 7,2 / 6,4 / 4,3 | 3/3 | 21,5 | 3 | 2/3 (3 faux) | 42 s |
| G16 CV [2 3] | 7 | 120 / 117 / 126 | 7,4 / 7,2 / 7,7 | 3/3 | 15,0 | 5 | 0/3 (2 faux) | 13 s |
| G16 CV [2 3] | 11 | 79 / 52 / 73 | 4,5 / 2,5 / 4,0 | 3/3 | 19,3 | 2 | 0/3 (2 faux) | 12 s |
| G16 CV [2 3] | 23 | 116 / 122 / 106 | 7,1 / 7,6 / 6,3 | 3/3 | 6,4 | 4 | 0/3 (3 faux) | 12 s |
| G16 IMM [2 3] | 7 | 120 / 117 / 121 | 7,4 / 7,2 / 7,4 | 3/3 | 19,3 | 8 | 0/3 (2 faux) | 41 s |
| G16 IMM [2 3] | 11 | 93 / 51 / 85 | 5,5 / 2,4 / 4,8 | 3/3 | 23,6 | 3 | 0/3 (2 faux) | 37 s |
| G16 IMM [2 3] | 23 | 118 / 48 / 106 | 7,2 / 2,2 / 6,3 | 2/3 | 10,7 | 4 | 0/3 (3 faux) | 41 s |

Tests : `runtests('tests/test_perception.m')` : 27 passés, 0 échec (95 s, lancement de MATLAB compris).

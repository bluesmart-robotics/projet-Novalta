# LiDAR RoboSense : tableau, prix, modèle à lancer de rayons, comparaison

Ajouté le 26/11/2026. Les 17 LiDAR RoboSense étudiés dans le dossier `lidar` sont maintenant des capteurs du simulateur. Ils ont leurs vraies specs, leur prix et un modèle qui tire les vrais rayons de leur grille de balayage. On peut donc les comparer entre eux et avec l'architecture C, sur les mêmes scénarios.

## Ce qui a été ajouté

| Fichier | Rôle |
|---|---|
| `docs\specs_capteurs_lidar_camera.xlsx` | Tableau des LiDAR (specs, paramètres de simulation, **prix**), feuille « Prix catalogue projet » (prix des autres capteurs du catalogue et coût des architectures), gabarit caméras |
| `init\sensor_catalog_lidar_rs.m` | Les 17 LiDAR (`lidar_rs_m1`, `lidar_rs_m1p`… `lidar_rs_e2`), **généré** depuis le classeur |
| `init\make_lidar_rs_catalog.m` | Régénère le fichier ci-dessus après une modification du classeur |
| `init\lidar_catalog_entry.m` | Hypothèses communes aux LiDAR : réflectivité par classe, divergence, seuil de détection, montage |
| `functions\sensors\models\sensor_model_lidar_raycast.m` | Modèle de détection à lancer de rayons (branché par le champ `model`) |
| `init\sensor_catalog.m` | + champ `price_eur` (€ HT) pour chaque capteur ; ajoute les LiDAR du tableau |
| `init\sensor_architecture.m` | + `'LIDAR_<ID>'` (un LiDAR seul) et `'<ARCH>+<capteur>'` (ajout à une architecture) |
| `evaluation\sensor_budget.m` | + coût d'achat (capteurs + calculateur, hors intégration) |
| `evaluation\lidar_benchmark.m` | Banc de comparaison des LiDAR sur S2, S3, S3b (sans toolbox) ; résultats dans `evaluation\lidar_benchmark\` |
| `lidar_study\` | L'étude 3D d'origine (lecture du classeur, scènes forêt / BTP, figures) |
| `tests\test_perception.m` | + 6 tests (catalogue, architectures, coût, lancer de rayons : biais, fil fin, masquage) |

## Utiliser

```matlab
startup_sim
sensor_budget('C+lidar_rs_m1p')                       % masse, puissance, coût de C + M1 Plus
lidar_benchmark                                       % 17 LiDAR + C et B sur S2, S3, S3b (~4 min)
lidar_benchmark('scenarios', {'S2'}, 'smoke', 0.7)    % dans la fumée
lidar_benchmark('scenarios', {'S2'}, 'beam_div', 1e-3)   % faisceau de 1 mrad au lieu de rayons idéaux
run_perception_scenario(scenario_config('S2', 'arch', 'C+lidar_rs_m1p'))   % chaîne complète (SFTT)
```

Changer un prix ou une spec : modifier le classeur (feuille « LiDAR »), puis `make_lidar_rs_catalog`. Le taux de change (1 € = 1,14 $, indicatif) et la TVA sont dans la feuille « Paramètres ».

## Le modèle à lancer de rayons

Le modèle par défaut (`sensor_model_objet`) rend un point par objet si l'objet est dans la portée de sa classe. Il ne dépend pas de la résolution. Or c'est elle qui décide si un conducteur de 15 mm est vu à 150 m.

`sensor_model_lidar_raycast` tire, à chaque trame, les rayons de la **grille réelle** du LiDAR. La grille est donnée par le champ, la résolution en azimut et le nombre de lignes du classeur. Les rayons qui touchent chaque obstacle sont comptés :

- **Fenêtré.** On ne tire que les rayons qui pointent vers un obstacle à portée.
  - Pour les fils fins, le calcul se fait colonne par colonne et il est exact.
  - Pour les gros objets, on garde au plus 1 000 rayons, en sautant des lignes et des colonnes.
  - Sans saut de lignes, le résultat est identique à un lancer de rayons sur toute la grille (vérifié rayon par rayon sur un mât, un drone, une boîte et des fils).
- **Masquage.** Un obstacle plus proche ou le relief peut masquer l'objet. Seul le premier impact compte.
- **Portée.** min(portée max, portée à 10 % × √(ρ/0,1)) × facteur fumée. ρ est la réflectivité de la classe (hyp.) : conducteur 0,10, drone 0,20, arbre, pylône et oiseau 0,30, véhicule 0,40. Si une divergence de faisceau est donnée, le taux de remplissage du faisceau réduit ρ pour les objets fins.
- **Détection.** Il faut au moins 2 impacts sur l'objet dans la trame (hyp.). Ensuite, comme pour les autres LiDAR, 4 points de l'objet entrent dans la chaîne (regroupement, suivi, alerte).
- **Montage.** Les LiDAR frontaux sont tournés vers l'avant, 5° sous l'horizon. Les 360° sont à plat sous le plateau. Les dômes (Bpearl, Airy) pointent vers l'avant, 30° sous l'horizon.

Calcul : de 0,03 à 0,15 s par trame selon le LiDAR (EM4 en forêt : le plus lourd).

## Résultats du banc (26/11/2026, graine 7, pose vraie, sans suivi)

Chaque case donne la distance de première détection de la menace vue **le plus tard** dans le scénario. Entre parenthèses : le préavis maximal possible avant l'entrée dans l'enveloppe ; le suivi et l'alerte ne peuvent que le réduire.

- `*` : vue dès la première trame. La distance est alors limitée par le scénario, pas par le capteur (S2 commence à 300 m de la ligne ; en S3b, un goéland apparaît à 128 m).
- C et B : modèle de détection par défaut, au niveau objet, avec tous leurs capteurs.
- Masse et puissance : capteur seul (C et B : capteurs + calculateur), sans les 20 % d'intégration.

| Capteur | Prix € HT | kg / W | S2 ligne HT | S3 drone intrus | S3b oiseaux | S2 fumée 0,7 | S2, faisceau 1 mrad |
|---|---|---|---|---|---|---|---|
| **C** (radar 77 GHz + télé + thermique) | 6 949 | 1,13 / 44 | 100 m (6,0 s) | 153 m (7,9 s) | 69 m (2,9 s) | 96 m | – |
| **B** (LiDAR Avia + stéréo + radar 60 GHz) | 3 338 | 1,08 / 36 | 77 m (4,2 s) | 59 m (2,4 s) | 1 goéland jamais vu | 32 m | – |
| M1 | 5 000 | 0,75 / 15 | 150 m (9,5 s) | 200 m (10,6 s) | 128 m* | 76 m | 87 m |
| **M1 Plus** | **2 325** | 0,69 / 15 | 179 m (11,6 s) | 200 m (10,6 s) | 128 m* | 91 m | 98 m |
| M2 | 2 895 | 0,69 h / 15 h | 200 m (13,1 s) | 249 m (13,5 s) | 128 m* | 101 m | 106 m |
| MX | 3 509 (échantillon) | 0,50 h / 10 | 200 m (13,1 s) | 200 m (10,6 s) | 128 m* | 101 m | 106 m |
| **EM4** | 4 385 | 0,93 / 20 h | ≥ 296 m* (20,0 s) | 289 m (15,8 s) | 128 m* | **152 m** | **139 m** |
| **EMX** | 2 631 | 0,60 h / 15 h | 200 m (13,1 s) | 282 m (15,4 s) | 128 m* | 101 m | 106 m |
| Ruby Plus (128) | 11 833 | 1,92 / 27 | 237 m (15,8 s) | 222 m (11,9 s) | 127 m (6,3 s) | 121 m | 119 m |
| Helios 16 | 1 579 | 1,00 / 11 | 102 m (6,1 s) | 61 m (2,5 s) | 22 m (0,5 s) | 54 m | 69 m |
| Helios 32 F70 | 2 281 (est.) | 1,00 / 12 | 94 m (5,5 s) | 75 m (3,3 s) | 27 m (1,0 s) | 55 m | 71 m |
| Helios 32 F26 | 2 281 (est.) | 1,00 / 12 | 108 m (6,5 s) | 148 m (7,6 s) | 70 m (2,4 s) | 55 m | 71 m |
| Fairy 96 | 1 912 | 0,35 / 10 | 79 m (4,4 s) | 112 m (5,5 s) | 125 m (4,8 s) | 40 m | 57 m |
| Fairy 48 | 1 490 | 0,35 / 10 | 79 m (4,4 s) | 112 m (5,5 s) | 64 m (2,6 s) | 40 m | 57 m |
| Bpearl | 2 895 | 0,89 / 12 | 29 m (0,8 s) | 28 m (0,6 s) | 1 goéland jamais vu | jamais | 29 m |
| Airy | 876 | 0,23 / 8 | 29 m (0,8 s) | 42 m (1,4 s) | 50 m (1,3 s) | jamais | 29 m |
| E1 | 1 289 | 0,33 / 10 | 29 m (0,8 s) | 42 m (1,4 s) | 48 m (1,3 s) | jamais | 29 m |
| E1R | 876 | 0,33 / 10 | 29 m (0,8 s) | 42 m (1,4 s) | 48 m (1,3 s) | jamais | 29 m |
| E2 | non publié | 0,20 h / 5 | 34 m (1,2 s) | 35 m (1,0 s) | 34 m (0,7 s) | 18 m | 33 m |

h : hypothèse (valeur absente de la fiche, voir `make_lidar_rs_catalog`). Détails par menace : `evaluation\lidar_benchmark\lidar_benchmark_details*.csv`. Figure : `evaluation\lidar_benchmark\lidar_benchmark.png`.

### À retenir

1. **Les LiDAR frontaux longue portée voient plus loin que C par temps clair.** Ce sont les M1 Plus, M2, MX, EMX et EM4.
   - Ligne HT : 180 à 300 m, contre 100 m pour C.
   - Drone intrus : 200 à 290 m, contre 153 m.
   - Oiseaux : tous dès leur apparition.
   - Par temps clair, leur préavis maximal dépasse l'objectif de 7 s, que C n'atteint pas (le suivi et l'alerte en retireront une partie).
2. **Dans la fumée, l'avantage disparaît, sauf pour l'EM4.** À fumée 0,7, la portée des LiDAR est divisée par deux environ (hyp. : facteur fumée 0,3).
   - M2, MX et EMX : ≈ 100 m, comme le radar de C.
   - M1 Plus : 91 m.
   - EM4 : 152 m.
   - Pour la lutte contre l'incendie, le radar 77 GHz reste nécessaire. Un LiDAR viendrait **en complément** (option `'C+lidar_rs_...'`), pas en remplacement.
3. **Les fils fins dépendent d'une donnée non publiée : la divergence du faisceau.**
   - Avec des rayons idéaux, le conducteur est vu à la portée à 10 % du capteur.
   - Avec un faisceau de 1 mrad, une partie seulement de l'énergie revient du fil. La portée tombe alors à ≈ 100 m (M1 Plus 98 m, EM4 139 m).
   - C'est le premier point à faire confirmer par RoboSense, ou à mesurer.
4. **Tous ces LiDAR tournent à 10 Hz.** Seuls, ils ne tiennent pas les 20 Hz par obstacle de l'exigence. Les Helios, le Bpearl et l'E1 peuvent passer à 20 Hz, mais en divisant leur résolution horizontale par deux.
5. **Les 360° à nappes espacées voient mal les petits objets.** Le Helios 16 (lignes à 2°) et le Helios 32 F70 voient les oiseaux à 22–27 m seulement. Le Ruby Plus fait bien, mais coûte ≈ 12 k€ pour 1,9 kg et 27 W.
6. **Les courte portée ne conviennent qu'à la proximité.** Ce sont l'Airy, les E1 et E1R, le Bpearl et l'E2 (30 à 50 m). Ils tiennent juste les 30 m, avec moins de 1,5 s de préavis. Ils ne voient rien dans la fumée dense. Leur usage serait la dépose et les câbles proches, comme dans l'étude 3D.
7. **Meilleur rapport performance / prix : M1 Plus (2,3 k€) et EMX (2,6 k€).**
   - L'EMX a une grille plus fine (0,08° × 0,1°), qui voit le drone plus tôt (282 m).
   - L'EM4 (4,4 k€) est le meilleur partout. Attention : le prix est celui de la version vendue à l'unité (520 canaux), alors que la simulation utilise la fiche 1080 lignes. Le résultat est donc optimiste pour cette version.

Coût et budget du plateau, avec 20 % pour l'intégration (`sensor_budget`) :

| Plateau | Masse | Puissance | Coût |
|---|---|---|---|
| C | 1,36 kg | 52 W | 6 949 € HT |
| C + M1 Plus | 2,18 kg | 70 W | 9 274 € HT |
| C + EMX | 2,08 kg | 70 W | 9 580 € HT |
| C + EM4 | 2,47 kg | 76 W | 11 334 € HT |

## Suite : architectures LiDAR

Quatre architectures bâties avec ces LiDAR (L1 : 2 M1 Plus empilés ; L2 : radar + 2 EMX empilés ; L3 : EM4 + 2 E1R latéraux ; L4 : M2 + Fairy 360°) sont proposées et comparées à C dans `docs\architectures_lidar.md`.

## Limites et hypothèses à confirmer

- **Pas encore de chaîne complète avec un LiDAR RoboSense.** La Sensor Fusion and Tracking Toolbox manque sur le poste où ce travail a été fait. Le banc s'arrête donc à la première détection (pose vraie), sans suivi ni alerte. À lancer sur un poste équipé : `run_perception_scenario(scenario_config('S2', 'arch', 'C+lidar_rs_m1p'))`.
- **Réflectivités par classe, divergence, seuil de 2 impacts, facteur fumée 0,3 :** ce sont des hypothèses, regroupées dans `lidar_catalog_entry.m`.
- **Grille uniforme.** La répartition réelle des lignes (Ruby Plus, Helios 32 : plus denses près de l'horizon) et les zones d'intérêt « Gaze » (M1 Plus, M2, MX, EMX) ne sont pas modélisées. La simulation prend la résolution moyenne, ce qui est plutôt pessimiste près de l'horizon.
- **Simplifications.** Pas d'échos multiples, pas de distorsion due au mouvement pendant la trame, pas d'impacts au sol (comme le modèle par défaut). La fumée est un simple facteur de portée.
- **Prix indicatifs**, relevés le 26/11/2026, à l'unité et hors intégration.
  - Sources et type de prix (boutique officielle, revendeur, place de marché, estimation) : dans le classeur.
  - Ruby Plus : 13,5 k$ (Alibaba) à 23 k$ (revendeurs occidentaux).
  - Helios 32 : estimé.
  - E2 : pas de prix publié.
  - Prix série constructeur auto (M1 ≈ 680 $, M1 Plus et M2 ≈ 500 $, MX < 200 $) : réservés aux très gros volumes.

## Étude 3D d'origine

`lidar_study\demo_drone_3d` refait les figures 3D de chaque LiDAR (charge à 22 m en forêt, 18 m sur un chantier avec ligne électrique et grue). Les figures sont dans `lidar_study\figures_drone\`. Sur le chantier, l'EM4 met 13 221 points sur les câbles, l'EMX 1 910, le M2 891, les M1, M1 Plus et MX 447. Les courte portée n'en mettent aucun : les câbles sont au-delà de leur portée de 30 à 35 m à 10 %.

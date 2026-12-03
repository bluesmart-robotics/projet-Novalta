# Radars réels dans le simulateur

Ajout du 30/11/2026, sur le modèle des LiDAR RoboSense (`docs\lidar_robosense.md`). Les radars sont décrits dans la feuille **« Radar »** du classeur `docs\specs_capteurs_lidar_camera.xlsx` (specs, colonnes de simulation, prix). `make_radar_catalog` en tire `init\sensor_catalog_radar.m`, que `sensor_catalog` ajoute au catalogue. Le radar générique de l'architecture C (`radar_77g`, « classe ARS548 / smartmicro ») reste la référence : les résultats existants sont inchangés.

## 1. Radars du tableau

| Catalogue | Référence | Bande | Cadence | Champ (az. × site) | Portée publiée | Masse / puissance | Prix indicatif |
|---|---|---|---|---|---|---|---|
| `radar_77g` | générique (référence de C) | 77 GHz | 20 Hz | 100° × 30° | – | 0,70 kg / 20 W | 2 254 € HT |
| `radar_ars548` | Continental ARS 548 RDI | 76–77 GHz | 20 Hz | 100° × 28° (±14° sous 100 m) | 300 m (voiture) | 0,53 kg / 18 W | 2 254 € HT (revendeur) |
| `radar_drv152` | smartmicro DRVEGRD 152 | 76–77 GHz | 18 Hz (hyp.) | 100° × 20° | 180 m instrumentée | 0,20 kg / 7 W | sur devis |
| `radar_drv169` | smartmicro DRVEGRD 169 (coin) | 77–81 GHz | 20 Hz | 130° × 15° | 95 m (voiture, mode long) | 0,19 kg / 5 W | sur devis |
| `radar_mr72` | Nanoradar MR72 | 76–77 GHz | 17 Hz | 112° × 14° | 40 m à 1 m² | 0,09 kg / 2,5 W | 143 € HT (revendeur UK) |
| `radar_iwr6843` | TI IWR6843AOP (module) | 60–64 GHz | 20 Hz (hyp.) | 120° × 120° | ~15 m sur une personne (hyp.) | 0,08 kg / 3 W (hyp.) | 157 € HT (carte d'éval.) |
| `radar_echoflight` | Echodyne EchoFlight | 24 GHz | 10 Hz | 120° × 80° | > 1 km sur Matrice 600 | 0,82 kg / 45 W | ~8 800 € HT (estimation) |

Le détail est dans la feuille « Radar » : une colonne par grandeur, la fiche source, les hypothèses (cellules jaunes, avec un commentaire), le prix et sa source. Le prix de l'EchoFlight est une estimation tirée d'un prix public de 2017 ; les DRVEGRD sont vendus sur devis.

### Portée par classe de cible

Une fiche ne donne qu'une portée, pour une cible donnée (une voiture le plus souvent). La portée par classe s'en déduit par l'équation radar (même probabilité de détection, bruit thermique) :

R = R_fiche × (SER_classe ÷ SER_cible)^(1/4)

La SER par classe est une hypothèse **commune à tous les radars**, dans la feuille « Paramètres » (`SER_arbre` … `SER_vehicule`). Elle est calée pour retrouver les portées du radar générique :

| Classe | terrain / arbre | pylône / mât | ligne | drone | oiseau | véhicule |
|---|---|---|---|---|---|---|
| SER (hyp.) | 4 m² | 4 m² | 0,1 m² | 0,5 m² | 0,03 m² | 10 m² |

| Radar | ligne | drone | oiseau | pylône | préavis max sur une ligne à 50 km/h |
|---|---|---|---|---|---|
| générique | 80 m | 120 m | 60 m | 200 m | 5,8 s |
| ARS 548 | 95 m | 142 m | 70 m | 239 m | 6,8 s |
| DRVEGRD 152 | 41 m | 61 m | 30 m | 103 m | 3,0 s |
| DRVEGRD 169 | 30 m | 45 m | 22 m | 76 m | 2,2 s |
| MR72 | 22 m | 34 m | 17 m | 57 m | 1,6 s |
| IWR6843AOP | 8 m | 13 m | 6 m | 21 m | 0,6 s |
| EchoFlight | 669 m | 1 000 m | 495 m | 1 682 m | 48 s |

La SER de la classe drone (0,5 m², taille d'un Matrice 600) est cohérente avec les trois portées publiées par Echodyne (Phantom 4 > 750 m, Matrice 600 > 1 km, Cessna > 2 km) par la même loi.

## 2. Modifier ou ajouter un radar

1. Ouvrir `docs\specs_capteurs_lidar_camera.xlsx`, feuille « Radar ».
2. Modifier une valeur, ou remplir une nouvelle ligne sous les autres : identifiant sans espace (colonne A), puis au minimum les colonnes « Simulation MATLAB » (`rate`, `range_ref`, `ser_ref`, champs, précisions, `latency`, `pd_near`, `far_rate`, `mass_kg`, `power_W`). Les colonnes « Portée par classe » et le prix en € HT se calculent seuls.
3. Enregistrer le classeur (Excel ou LibreOffice : les valeurs des formules sont lues).
4. Dans MATLAB :

```matlab
startup_sim
make_radar_catalog                          % régénère init\sensor_catalog_radar.m
sensor_budget('RADAR_MONRADAR')             % le nouveau radar seul
```

Le capteur s'appelle `radar_<identifiant en minuscules>` ; les architectures `RADAR_<ID>` et `C_<ID>` existent aussitôt. Pour qu'il entre dans les campagnes, ajouter son nom dans `init\radar_variants.m`.

Les SER par classe, le taux EUR_GBP et la vitesse de l'essaim (`V_essaim`, pour le préavis) sont dans la feuille « Paramètres » : `make_radar_catalog` relit les SER.

## 3. Architectures radar et mixtes

| Nom | Composition | Rôle |
|---|---|---|
| `RADAR_<ID>` | le radar seul (+ calculateur) | banc de comparaison des radars |
| `C_<ID>` | C avec ce radar à la place du radar générique (télé + thermique inchangées) | `C_ARS548`, `C_DRV152`, `C_DRV169`, `C_MR72`, `C_IWR6843`, `C_ECHOFLIGHT` |
| `R1` | ARS 548 + télé + thermique + 2 × MR72 sur les flancs (±90°) | voir les côtés pour l'évitement, à bas coût |
| `R2` | 2 × ARS 548 empilés (+8° / -8°) + télé + thermique | site étendu à +22°, tranche de vol à 70 Hz |
| `R3` | ARS 548 + 2 × LiDAR EMX empilés (+6° / -6°) | L2 avec un radar réel (tout temps + fils lointains) |
| `R4` | ARS 548 + EchoFlight + télé + thermique | avant + détection d'aéronefs (DAA) |

Compositions libres : `'<ARCH>+<capteur>[@lacet[@site]]'`, en degrés (lacet + vers la gauche, site < 0 vers le bas). Un capteur tourné de côté est placé au bord du plateau. On peut mélanger radars, LiDAR et caméras :

```matlab
scenario_config('S2', 'arch', 'C_ARS548+radar_mr72@90+radar_mr72@-90')     % = R1
scenario_config('S2', 'arch', 'RADAR_ARS548+lidar_rs_m1p@0@8+lidar_rs_m1p@0@-8')
```

Bilan du plateau (`sensor_budget`, capteurs + calculateur + 20 % d'intégration ; coût des capteurs et du calculateur, comme la feuille « Prix catalogue projet ») :

| Architecture | Masse | Puissance | Coût | Horizon vu | Site couvert devant | Tranche de vol à 100 m | Portée utile ligne (fumée) |
|---|---|---|---|---|---|---|---|
| C | 1,36 kg | 52 W | 6,9 k€ | 28 % | -30° / +10° | 50 Hz | 80 m (76 m) |
| C_ARS548 | 1,15 kg | 50 W | 6,9 k€ | 28 % | -30° / +10° | 50 Hz | 95 m (90 m) |
| R1 | 1,37 kg | 56 W | 7,2 k€ | 81 % | -30° / +10° | 50 Hz | 95 m (90 m) |
| R2 | 1,79 kg | 71 W | 9,2 k€ | 28 % | -30° / +22° | 70 Hz | 95 m (90 m) |
| R3 | 2,38 kg | 82 W | 8,4 k€ | 33 % | -19° / +16° | 40 Hz | 200 m (90 m) |
| R4 | 2,14 kg | 104 W | 15,7 k€ | 33 % | -40° / +40° | 60 Hz | 669 m (636 m) |

Figure des champs : `evaluation\figures\architectures_radar_champs.png` (`plot_architecture_fov({'C', 'C_ARS548', 'R1', 'R2', 'R3', 'R4'})`).

## 4. Lancer les simulations

```matlab
startup_sim
radar_benchmark                              % banc sans pisteur : chaque radar seul + C et C_ARS548
radar_benchmark('ref', {'C', 'R1', 'R3'})    % avec d'autres architectures de référence
radar_benchmark('smoke', 0.7)                % le même banc en fumée
run_perception_scenario(scenario_config('S2', 'arch', 'R1'))   % chaîne complète, un scénario

% Sans Sensor Fusion and Tracking Toolbox : radar avant seul, niveau détection, Monte-Carlo
run_radar_detection_study                    % tranches de 4 min, relancer jusqu'à « RESTANT 0 »
mc_summary('radars_detection')

% Chaîne complète (localisation, suivi, alerte) : demande la toolbox
run_mc_campaign('radars')                    % C avec chaque radar ; relancer jusqu'à « RESTANT 0 »
mc_summary('radars')
run_mc_campaign('mixtes')                    % C_ARS548 et R1 à R4
mc_summary('mixtes')
```

Les campagnes reprennent là où elles se sont arrêtées (un fichier `.mat` par tirage dans `evaluation\mc\<campagne>\`). Pour aller plus vite : `run_mc_campaign('mixtes', 3600, w, 3)` dans trois sessions MATLAB, avec w = 1, 2, 3.

## 5. Résultats au niveau détection (30/11/2026)

Étude `run_radar_detection_study`, 4 tirages par cas, mêmes cas que la campagne capteurs. On simule le **radar avant seul**, avec la pose vraie du plateau, sans suivi.

- **1re détection** : médiane sur les menaces.
- **Avance** : temps entre la 1re détection et l'entrée dans l'enveloppe, pour la pire menace. C'est une borne haute du temps d'alerte : la chaîne complète y ajoute la confirmation de piste et le seuil de TTC.
- Exigences : 2,2 s (30 m) et 7,2 s (100 m) à 50 km/h.

| Variante | S2 ligne HT | S2 fumée 0,7 | S3 drone intrus | S3b oiseaux | Fréq. / objet | Plateau |
|---|---|---|---|---|---|---|
| C (générique) | 99 m, 5,7 s | 95 m, 5,2 s | 153 m, 10,1 s | 72 m, 1,0 s (94 % vus) | 15 Hz | 1,36 kg / 52 W |
| **C_ARS548** | **122 m, 7,3 s** | **116 m, 6,9 s** | **169 m, 11,0 s** | **86 m, 1,4 s (94 %)** | 14–15 Hz | 1,15 kg / 50 W |
| C_DRV152 | 48 m, 2,1 s | 46 m, 1,8 s | 77 m, 4,4 s | 35 m, 0 s (84 %) | 10–13 Hz | 0,76 kg / 37 W |
| C_DRV169 | 38 m, 0,4 s (75 % vus) | 37 m, 0,3 s (58 %) | 53 m, 2,7 s | 26 m, 0 s (66 %) | 0,4–15 Hz | 0,74 kg / 34 W |
| C_MR72 | non vue | non vue | 38 m, 1,5 s | 20 m, 0 s (44 %) | 0–13 Hz | 0,62 kg / 31 W |
| C_IWR6843 | non vue | non vue | non vu | non vus | – | 0,61 kg / 32 W |
| C_ECHOFLIGHT | 299 m, 20 s* | 299 m, 20 s* | 271 m, 17 s* | 292 m, 6,0 s (97 %) | 9,4 Hz | 1,50 kg / 82 W |

(*) Menace détectée dès le premier balayage : la valeur est bornée par la durée du scénario.

Détail : `evaluation\mc\radars_detection_synthese.csv`. Figure : `evaluation\figures\mc_radars_detection.png`.

### À retenir

1. **L'ARS 548 est le seul radar réel qui fait mieux que l'hypothèse générique.** Les lignes sont vues à environ 120 m (116 m dans la fumée), soit environ 7 s d'avance ; la cible de 7,2 s est atteinte pour 83 % des menaces en air clair. Le plateau passe à 1,15 kg / 50 W, contre 1,36 kg / 52 W.
2. **Les smartmicro sont légers, mais trop courts ou trop étroits pour le radar avant.** DRVEGRD 152 : lignes à 48 m, avance d'environ 2 s, sous les 2,2 s (ce chiffre dépend de l'hypothèse de 130 m sur voiture ; si 180 m est la portée sur voiture, les lignes passent à environ 57 m). DRVEGRD 169 : son site de ±7,5° ne voit pas les conducteurs au-dessus du plateau ; 25 % (air clair) à 42 % (fumée) des menaces S2 ne sont jamais vues.
3. **Le MR72 et l'IWR6843AOP ne conviennent pas à l'anticollision avant à 50 km/h.** Le MR72 voit l'intrus à 38 m, soit 1,5 s avant l'entrée. L'IWR6843AOP porte à 13 m sur un drone : les menaces entrent dans l'enveloppe (rayon 18 m) avant d'être vues. Ils restent candidats pour une ceinture courte portée (côtés, arrière, dépose) : c'est l'objet de R1.
4. **L'EchoFlight voit tout dès le début, mais il ne remplace pas le radar avant** : 10 Hz (sous l'exigence de 20 Hz), +30 W, et Echodyne ne documente pas la détection des obstacles fixes (pylônes, lignes). C'est un candidat DAA en complément : c'est l'objet de R4.
5. **Comparer les fausses détections avec prudence.** Le modèle les tire uniformément jusqu'à 0,8 × la portée maximale : les radars à très longue portée en ont donc peu à moins de 250 m, par construction.

## 6. Résultats de la chaîne complète (30/11/2026)

Campagne `run_mc_campaign('radars')`, 4 tirages par cas, soit 112 tirages. Architecture complète (radar + caméra télé + thermique), pose du plateau estimée (IMU + GNSS), suivi GNN + IMM centralisé, alerte au TTC. Les colonnes S2, S3 et S3b donnent la 1re détection (médiane des menaces, tous capteurs), puis le temps d'alerte de la pire menace, puis la part des menaces alertées au moins 2,2 s avant l'entrée. Un temps d'alerte négatif signifie que l'alerte arrive après l'entrée dans l'enveloppe.

| Variante | S2 ligne HT | S2 fumée 0,7 | S3 drone intrus | S3b oiseaux | Fantômes / fausses pistes (S2) | Plateau |
|---|---|---|---|---|---|---|
| C (générique) | 103 m, 3,1 s (92 %) | 95 m, 3,1 s (83 %) | 153 m, 5,6 s (100 %) | 82 m, 1,0 s (78 %) | 1,0 / 5,8 | 1,36 kg / 52 W |
| **C_ARS548** | **122 m, 4,2 s (92 %)** | **116 m, 4,1 s (92 %)** | **169 m, 6,7 s (100 %)** | **91 m, 1,3 s (94 %)** | 2,8 / 9,3 | 1,15 kg / 50 W |
| C_DRV152 | 102 m, 2,6 s (92 %) | 46 m, 0,6 s (0 %) | 77 m, 2,9 s (75 %) | 74 m, 0 s (34 %) | 1,5 / 2,5 | 0,76 kg / 37 W |
| C_DRV169 | 101 m, 3,6 s (92 %) | 40 m, 0,0 s (0 %) | 53 m, 1,8 s (25 %) | 71 m, négatif (44 %) | 3,0 / 2,8 | 0,74 kg / 34 W |
| C_MR72 | 102 m, 2,4 s (83 %) | 40 m, négatif (0 %) | 38 m, 1,0 s (0 %) | 74 m, négatif (34 %) | 3,5 / 2,0 | 0,62 kg / 31 W |
| C_IWR6843 | 101 m, 3,6 s (100 %) | 40 m, négatif (17 %) | 15 m, négatif (0 %) | 79 m, négatif (44 %) | 3,0 / 1,8 | 0,61 kg / 32 W |
| C_ECHOFLIGHT | 299 m, 5,9 s (100 %) | 299 m, 6,0 s (100 %) | 271 m, 7,2 s (100 %) | 292 m, 2,2 s (97 %) | 2,3 / 7,5 | 1,50 kg / 82 W |

Détail : `evaluation\mc\radars_synthese.csv`. Figure : `evaluation\figures\mc_radars.png`. Les principaux chiffres sont aussi dans la feuille « Synthèse » du classeur (bloc radar).

### À retenir

1. **En air clair, la caméra télé porte la détection des lignes.** Toutes les variantes voient la ligne HT à environ 100 m. Le choix du radar ne se voit que dans la fumée, sur les objets mobiles et sur les oiseaux.
2. **Dans la fumée, seuls l'ARS 548 et l'EchoFlight tiennent l'exigence.** ARS 548 : ligne vue à 116 m, 4,1 s d'alerte au pire, 92 % des menaces alertées à 2,2 s ou plus (radar générique : 3,1 s et 83 %). Les petits radars (DRVEGRD, MR72, IWR6843) tombent à 40-46 m et alertent trop tard.
3. **Drone intrus : l'ARS 548 gagne plus d'une seconde d'alerte** (6,7 s contre 5,6 s). Le DRVEGRD 152 tient 2,2 s dans 75 % des tirages ; le DRVEGRD 169, le MR72 et l'IWR6843 sont en dessous.
4. **Oiseaux : aucune variante ne tient 2,2 s sur la pire menace en moyenne ; l'EchoFlight s'en approche** (2,2 s, 97 % des menaces alertées à 2,2 s ou plus). Avec l'ARS 548, 94 % des oiseaux sont alertés à 2,2 s ou plus, contre 78 % avec le radar générique.
5. **Le prix de l'ARS 548 en forêt : plus de fausses alertes** (2,8 alertes fantômes et 9,3 fausses pistes en moyenne, contre 1,0 et 5,8). Il porte plus loin et voit plus d'arbres : un réglage du filtrage (sol, canopée, seuils) est à prévoir.
6. **L'EchoFlight a les meilleurs temps d'alerte partout, mais il coûte cher en énergie** (+30 W) ; sa cadence de 10 Hz dégrade le suivi de l'intrus (8,5 m RMS, contre 7,2 m pour l'ARS 548) ; sa détection des obstacles fixes reste une hypothèse.
7. **Le temps d'alerte plafonne à environ 7,2 s par construction** (premier niveau d'alerte à TTC ≤ 7,2 s).
8. **Le suivi coûte 1 à 3 s** par rapport à l'avance de la 1re détection (§ 5).

**Bilan.** Parmi les radars réels, l'**ARS 548** est le meilleur radar avant pour l'architecture C : il fait mieux que l'hypothèse générique dans la fumée, sur l'intrus et sur les oiseaux, pour un plateau plus léger et au même prix. Il reste à confirmer la SER des lignes, la portée hors axe et le site au-delà de 100 m, et à régler les fausses alertes en forêt. L'EchoFlight se justifie seulement en complément, pour la détection d'aéronefs, si le budget de 100 W est acceptable.

## 7. Architectures mixtes R1 à R4

Deux évaluations, le 30/11/2026 :

- **banc sans pisteur** `radar_benchmark('ref', {'C', 'C_ARS548', 'R1', 'R2', 'R3', 'R4'})` : toutes les détections de l'architecture, pose vraie, menace vue le plus tard (`evaluation\radar_benchmark\`) ;
- **chaîne complète** `run_mc_campaign('mixtes')` : 4 tirages par cas, 80 simulations, mêmes cas et graines que la campagne radars (`evaluation\mc\mixtes_synthese.csv`, figure `evaluation\figures\mc_mixtes.png`). C_ARS548 y redonne exactement les chiffres du § 6.

### Banc sans pisteur (1re détection de la menace vue le plus tard, préavis maximal)

| Architecture | S2 ligne HT | S3 drone intrus | S3b oiseaux | Plateau | Coût |
|---|---|---|---|---|---|
| C | 100 m, 6,0 s | 153 m, 7,9 s | 69 m, 2,9 s | 1,36 kg / 52 W | 6,9 k€ |
| C_ARS548 | 116 m, 7,1 s | 184 m, 9,7 s | 81 m, 3,5 s | 1,15 kg / 50 W | 6,9 k€ |
| R1 | 116 m, 7,1 s | 184 m, 9,7 s | 81 m, 3,5 s | 1,37 kg / 56 W | 7,2 k€ |
| R2 | 121 m, 7,5 s | 181 m, 9,6 s | 87 m, 3,5 s | 1,79 kg / 71 W | 9,2 k€ |
| R3 | 200 m, 13,1 s | 283 m, 15,5 s | 128 m, 9,0 s | 2,38 kg / 82 W | 8,4 k€ |
| R4 | 295 m, 20,0 s | 287 m, 15,7 s | 128 m, 9,0 s | 2,14 kg / 104 W | 15,7 k€ |

Le même banc donne les radars seuls : l'ARS 548 seul voit autant que C_ARS548 (les caméras n'ajoutent rien à la distance), le DRVEGRD 152 tombe à 46 m sur la ligne, le MR72 et l'IWR6843 ne la voient pas (détail dans `radar_benchmark_synthese.csv`).

### Chaîne complète

Format : 1re détection (médiane), temps d'alerte de la pire menace, part des menaces alertées au moins 2,2 s avant l'entrée.

| Architecture | S2 ligne HT | S2 fumée 0,7 | S3 drone intrus | S3b oiseaux | Fausses pistes (S2) | Plateau |
|---|---|---|---|---|---|---|
| C (référence, § 6) | 103 m, 3,1 s (92 %) | 95 m, 3,1 s (83 %) | 153 m, 5,6 s (100 %) | 82 m, 1,0 s (78 %) | 5,8 | 1,36 kg / 52 W |
| C_ARS548 | 122 m, 4,2 s (92 %) | 116 m, 4,1 s (92 %) | 169 m, 6,7 s (100 %) | 91 m, 1,3 s (94 %) | 9,3 | 1,15 kg / 50 W |
| R1 | 122 m, 4,2 s (92 %) | 116 m, 4,1 s (92 %) | 169 m, 6,7 s (100 %) | 91 m, 1,3 s (94 %) | 9,3 | 1,37 kg / 56 W |
| R2 | 122 m, 4,1 s (92 %) | 117 m, 3,9 s (100 %) | 176 m, 6,9 s (100 %) | 92 m, 1,4 s (94 %) | 9,5 | 1,79 kg / 71 W |
| **R3** | **200 m, 6,5 s (100 %)** | 115 m, 4,7 s (100 %) | 245 m, 7,1 s (100 %) | **264 m, 3,6 s (97 %)** | **21** | 2,38 kg / 82 W |
| R4 | 299 m, 5,1 s (100 %) | **299 m, 6,5 s (100 %)** | 271 m, 7,1 s (100 %) | 292 m, 2,9 s (97 %) | 9,5 | 2,14 kg / 104 W |

### À retenir

1. **R1 ne change rien sur ces scénarios** : toutes les menaces arrivent de face, et les MR72 regardent les flancs. Leur apport (horizon vu à 81 % au lieu de 28 %) ne se mesurera qu'avec une menace latérale (drone qui croise, dérive en virage), à ajouter aux scénarios. Le coût est faible : +0,2 kg, +6 W, +290 €.
2. **R2 (deux ARS 548 empilés) gagne peu** : toutes les menaces de la ligne HT alertées à 2,2 s ou plus dans la fumée (au lieu de 92 %), +0,2 s sur l'intrus, pour +0,6 kg, +22 W et +2,3 k€.
3. **R3 (ARS 548 + 2 LiDAR EMX) est le meilleur compromis en air clair** : ligne vue à 200 m, 6,5 s d'alerte au pire (la moitié des menaces au-delà de 7,2 s), et avec R4 c'est la seule qui tient 2,2 s sur la pire menace des oiseaux (3,6 s, contre 2,9 s pour R4 ; écart-type de 2,5 s et 4,6 s sur 4 tirages). Dans la fumée, les LiDAR s'éteignent et R3 retombe au niveau du radar (115 m, 4,7 s), ce qui reste conforme. Son défaut : 21 fausses pistes par tirage en forêt (les LiDAR voient la canopée), contre 9 : le filtrage du sol et de la végétation est indispensable.
4. **R4 (ARS 548 + EchoFlight) est le meilleur dans la fumée** (6,5 s d'alerte au pire sur la ligne HT) et sur l'intrus, mais c'est le plus cher (15,7 k€) et le plus gourmand (104 W). Il dépend aussi d'une hypothèse non documentée : la détection des lignes par l'EchoFlight.
5. **Pour la suite** : C_ARS548 reste la base légère ; R3 si la masse (2,4 kg) et le filtrage de la végétation sont acceptables ; R1 à réévaluer avec un scénario de menace latérale.


## 8. Limites

- 4 tirages par cas : les écarts inférieurs à environ un écart-type ne sont pas significatifs (voir les CSV).
- La chaîne complète (§ 6) demande la Sensor Fusion and Tracking Toolbox ; le niveau détection (§ 5) et `radar_benchmark` s'en passent.
- La SER par classe est la même de 24 à 77 GHz, et la SER des lignes est la plus incertaine. Tout le classement sur S2 en dépend.
- La portée est constante dans tout le champ : en réalité, elle baisse hors de l'axe (courbes de l'ARS 548). Le site de l'ARS 548 n'est de ±14° qu'en dessous de 100 m (±4° à 300 m).
- Pd et taux de fausses alarmes sont ceux du radar générique, faute de données constructeur (cellules jaunes).
- Modèle au niveau objet (`sensor_model_objet`) : pas de multi-trajets, de lobes secondaires ni de fouillis de sol. Le MR72 et les DRVEGRD sur les flancs (R1) sont donc favorisés près du sol.
- Bandes de fréquence : l'usage aéroporté des radars automobiles 76–77 GHz et 77–81 GHz est à vérifier avec la réglementation (ANFR, ECC).

## 9. Hypothèses à confirmer auprès des constructeurs

1. DRVEGRD 152 : portée sur voiture, cadence, puissance, prix.
2. Pour chaque radar : détection des câbles électriques (SER des lignes).
3. EchoFlight : détection des obstacles fixes, précision en distance, prix actuel.
4. IWR6843AOP : portée réelle avec l'antenne intégrée et cadence retenue.
5. MR72 : précision angulaire, mesure du site.

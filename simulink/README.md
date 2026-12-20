# Blocs Simulink : explorer les architectures capteurs de la charge

Chaque capteur du catalogue (`sensor_catalog`) est un bloc Simulink. On compose une architecture en reliant des blocs, on lance le modèle, et on obtient :

- le **schéma des champs de vue**, avant même de lancer : angles de vue de chaque capteur, angles morts, montage sur le plateau ; il suit les réglages en direct ;
- la **vue 3D** : cônes de vue et ce que voit chaque capteur dans une scène ;
- la **vue de côté** : sites couverts par chaque capteur ;
- le **vol 3D animé** : la charge traverse la scène, les points vus s'affichent image par image, et une vidéo MP4 est enregistrée ;
- le **bilan du plateau** : masse, puissance, prix ;
- la **vitesse maximale sûre** de l'essaim avec cette architecture.

## Démarrer

```matlab
>> startup_sim                          % ajoute aussi le dossier simulink au chemin
>> open_system('exemple_airy_camera_tele')   % puis Run (temps final 0)
```

Modèles prêts à lancer :

| Modèle | Architecture |
|---|---|
| `banc_architectures` | **banc à 10 emplacements déjà câblés** (3 LiDAR, 2 radars, 2 caméras, 1 thermique, 1 événementielle, 1 télémètre) : on choisit le modèle de chaque emplacement dans sa liste, ou « (aucun capteur) » pour le vider, puis Run. Par défaut : Airy + caméra RPi GS 16 mm (V1) |
| `exemple_airy_seul` | Airy (dôme sous la charge) |
| `exemple_airy_camera_tele` | Airy + caméra télé frontale |
| `exemple_airy_mx` | Airy + LiDAR MX frontal |
| `exemple_R3` | R3 : ARS 548 + 2 EMX empilés (+6° / -6°), pour comparaison |
| `exemple_V1` | V1 : Airy + caméra télé global shutter Raspberry Pi 16 mm |
| `exemple_V3` | V3 : Airy + stéréo longue base maison (2 caméras GS 16 mm, base 50 cm) |
| `exemple_V4` | V4 : Airy + caméra RPi GS 16 mm + télémètre TF03 dans l'axe |
| `exemple_V8` | **V8 (base 16/12)** : Airy + 3 caméras RPi GS 6 mm (0°, +45°, −45°), avec le bloc **Fusion et suivi** |

Les figures sont enregistrées dans `simulink\figures\` (`<modèle>_champs.png`, `_3d.png`, `_cote.png`, `_vitesse.png`, et la vidéo `_vol.mp4`). Le détail du bilan s'affiche dans la fenêtre de commande. Le Run complet d'un exemple prend 1 à 2 minutes, surtout pour la vue 3D et le vol animé ; pour aller plus vite, commenter ces blocs (clic droit, Comment Out).

## Orienter un capteur

Double-clic sur un bloc capteur :

| Réglage | Ce qu'il fait |
|---|---|
| **Modèle** | change de capteur sans changer de bloc ; « (aucun capteur) » vide l'emplacement |
| **Direction** | montage par défaut du catalogue, Avant, Avant plongeant de 30°, Avant gauche / droit (45°), Gauche, Droite, Arrière, Bas, Haut, ou Réglage libre. Choisir une direction règle les curseurs |
| **Lacet** (curseur, -180 à 180°) | + vers la gauche |
| **Site** (curseur, -90 à 90°) | + vers le haut |
| **Roulis** (curseur, -180 à 180°) | rotation autour de l'axe ; 90° = caméra en portrait ; sans effet pour un champ de 360° |
| **x, y, z** (m) | position sur le plateau |
| **Voir le schéma des champs de vue** | ouvre le schéma du modèle |

- Toucher un curseur ou une position fait passer la liste sur « Réglage libre » ; rien n'est écrasé.
- L'axe réglé est l'**axe principal** du capteur : la visée pour un capteur frontal ; l'axe du dôme pour l'Airy ou le Bpearl ; l'axe de rotation pour un LiDAR 360° (« Haut » = monté à plat).
- L'icône du bloc montre le champ vu de dessus, l'avant en haut. Elle affiche « bas » ou « haut » si le capteur ne voit pas l'horizon.

## Schéma des champs de vue (avant de lancer)

Le bloc **Schéma des champs** est déjà dans le banc et les exemples ; sinon, le glisser depuis la bibliothèque, sans rien câbler. Double-clic : le schéma s'ouvre sans lancer la simulation. On peut aussi utiliser le bouton du masque d'un capteur, ou taper `sl_schema_champs('banc_architectures')`.

- Tant qu'il est ouvert, il **se met à jour tout seul** quand on clique sur Appliquer ou OK dans un capteur, ou quand on change un modèle ou une direction.
- Il s'affiche aussi au lancement de la simulation, et il est alors enregistré en PNG.
- Il contient :
  - la vue de dessus (avant en haut) et la vue de côté (avant à droite) : secteurs vus par chaque capteur, avec les angles des bords ; le rayon est la portée sur une ligne électrique (échelle en racine) ; cercles de 40 m (exigence Novalta 08/12 : identification à 30 m du bord du volume) et de 100 m (information) ;
  - la carte de toutes les directions (azimut × site) : champ de chaque capteur ; angles morts en gris ; champ exigé (H ±60°, V −30° / +10°) ; section du volume protégé (±10 m × −7,5 à +7,5 m) vue à 40 m et à 100 m ;
  - le montage sur le plateau en 3D : positions et cônes de 40 cm ;
  - la liste des réglages ; la part de la sphère et de l'horizon vue ; le dessous ; la part du champ exigé vue ; la part du volume protégé vue à 40 m et à 100 m par des capteurs qui portent jusque-là.

## Changer de capteur, en mettre plusieurs

Chaque bloc capteur a une liste « Modèle » qui contient tous les capteurs de sa famille et « (aucun capteur) ». Six familles : 19 LiDAR, 9 radars, 14 caméras (visible, stéréo, ToF), 5 caméras thermiques, 5 caméras événementielles, 4 télémètres laser (les caméras, thermiques, événementielles et télémètres réels viennent de la feuille « Caméras » du classeur, voir `docs\cameras_reelles.md`).

- **Changer de capteur** : double-clic sur le bloc, autre modèle dans la liste, Run. Avec la direction « Montage par défaut du catalogue », le nouveau capteur prend sa pose habituelle (frontal à -5°, dôme vers l'avant et le bas, 360° à plat) sans rien régler.
- **Vider un emplacement** : choisir « (aucun capteur) ». Le bloc reste câblé mais ne compte plus. Cela permet de comparer avec ou sans un capteur sans retoucher le schéma.
- **Plusieurs LiDAR ou radars** : utiliser plusieurs blocs, ou le banc `banc_architectures`. Pour deux capteurs identiques empilés, leur donner des sites différents, par exemple +6 et -6 (curseur Site).
- **Blocs « au choix »** (en haut de la bibliothèque) : LiDAR, radar, caméra, thermique, événementielle ou télémètre à choisir dans la liste. Les blocs nommés (Airy, MX, ARS 548, RPi GS 16 mm, Boson 640 18°, TF03…) sont les mêmes, avec un modèle déjà choisi.

## Composer une architecture

Le plus simple est de partir du banc ou d'un exemple et de l'enregistrer sous un autre nom.

1. Ouvrir la bibliothèque : `open_system('perception_charge_lib')`, ou dans le Library Browser, rubrique « Perception de la charge ».
2. Glisser les capteurs voulus (LiDAR en bleu, radars en orange, caméras en vert, thermiques en rose, événementielles en mauve, télémètres en gris).
3. Double-cliquer sur chaque capteur pour régler son modèle, sa direction et sa position (voir « Orienter un capteur »).
4. Relier les capteurs au bloc **Plateau capteurs**. Son nombre d'entrées doit être égal au nombre de capteurs (double-clic).
5. Relier le Plateau aux analyses :
   - **Vue 3D** et **Vol 3D animé**, entrée 1 ; la **Scène** va sur l'entrée 2 ;
   - **Bilan du plateau**, relié à un bloc Display ;
   - **Vitesse max sûre**, reliée à un bloc Display.
6. Régler la simulation sur temps final 0, solveur à pas fixe discret (déjà fait dans les exemples), puis Run.

### Conventions de montage

- **Repère du plateau** : x vers l'avant (sens de vol), y à gauche, z vers le haut. Lacet positif vers la gauche. Rotation du capteur : Rz(lacet) · Ry(-site) · roulis autour de l'axe principal (`sl_rotation`).
- **Site**, selon le type de capteur :
  - capteur frontal (LiDAR avant, radar, caméra, télémètre) : site de la visée, positif vers le haut. Par défaut, les caméras étroites (champ vertical < 30°) et les télémètres visent l'horizon (0°), les autres -5° ;
  - dôme (Airy, Bpearl) : site de l'axe du dôme. -30 = dôme vers l'avant et le bas, -90 = vers le bas ;
  - LiDAR 360° (Fairy, Helios, Ruby, Mid-360) : site de l'axe de rotation. 90 = monté à plat.

## Ce que calculent les blocs

**Vue 3D** (`sl_trace3d`)
- LiDAR : une trame est simulée par lancer de rayons dans la scène (`lidar_study\simuler_lidar`), avec une portée qui dépend de la réflectivité de l'objet touché.
- Radar, caméras et télémètres : modèle au niveau objet, comme `sensor_model_objet`. Chaque élément de la scène dans le champ et à portée pour sa classe donne une détection (losange radar, carré caméra, triangle thermique, rond événementielle, étoile télémètre). Ce modèle ne tient pas compte des masquages ; la scène est immobile, la caméra événementielle y est donc tracée comme une caméra.
- Les cônes sont tracés jusqu'à 55 m, ou jusqu'à la portée du capteur sur une ligne si elle est plus courte.
- Le bas de la figure donne le nombre de points touchés, dont ceux sur les câbles : c'est là qu'on voit si un LiDAR attrape réellement les fils fins.

**Vol 3D animé** (`SL_Vol3D`, `sl_vol_anime`)
- La charge vole en ligne droite et en palier le long de x : par défaut de x = -40 à x = 25 m, à 50 km/h, à l'altitude de la scène. La ligne électrique de la scène BTP croise l'axe vers x = 31 m.
- À chaque image (10 par seconde) :
  - les cônes suivent la charge ;
  - chaque LiDAR simule une trame (lancer de rayons, grille allégée à 60 000 rayons pour la vitesse) ; les autres capteurs donnent leurs détections au niveau objet ; les câbles vus sont en rouge ;
  - les points de la dernière seconde restent affichés en plus pâle (réglage « Traînée »).
- Un bandeau donne le temps, la position, la distance à la ligne et, pour chaque capteur, la distance à laquelle il voit les câbles pour la première fois. Le même résumé s'écrit dans la fenêtre de commande.
- Caméra au choix : vue d'ensemble fixe, ou caméra qui suit la charge.
- La vidéo `<nom>_vol.mp4` est enregistrée en temps réel (10 images par seconde). La figure joue au rythme du calcul (environ 1 s par image), ou en temps réel si le calcul va plus vite.
- Hors Simulink : `sl_vol_anime(A, [1 NaN], struct('camera', 'suit'))`.

**Bilan du plateau** (`sl_bilan`)
- Total : capteurs + calculateur + 20 % pour les fixations, câbles et conversion d'énergie (même règle que `sensor_budget`).
- Choix automatique du calculateur (hypothèse) :
  - depuis le 16/12 (`init/choisir_calculateur.m`, Orin NX écarté) : Orin Nano jusqu'à 1,5 million de points LiDAR par seconde et 4 caméras (thermique, événementielle et ToF comptent comme des caméras ; un télémètre non) ; AGX Orin au-delà, signalé (Q20) ;
  - ancienne règle (`'auto_historique'`) : Orin Nano jusqu'à 1,5 Mpts/s et 1 caméra, Orin NX jusqu'à 6 Mpts/s, AGX Orin au-delà.

**Vitesse max sûre** (`sl_bilan`)
- C'est la plus grande vitesse v telle que `portée >= marge + v × réaction + v² / (2 × décélération)`.
- Paramètres par défaut depuis le 16/12 (`init/exigences.m`, Novalta 08/12) : volume de 10 m de rayon (±7,5 m en hauteur), latence de 0,2 s (hyp., Q28), décélération de 3,47 m/s² (arrêt en 4 s depuis 50 km/h), 5 Hz. Anciennes valeurs : marge 18 m, réaction 1 s, 1,5 m/s², 10 Hz.
- **Blocs déjà posés** dans `perception_charge_lib.slx` et les exemples : ils peuvent garder les anciennes valeurs enregistrées (18 m, 1 s, 1,5 m/s², 10 Hz). Les régler à la main ou reconstruire la bibliothèque (`construire_bibliotheque`), après avoir prévenu l'autre membre (fichier binaire).
- **Portée utile** d'une classe (depuis le 03/12/2026) : la plus grande distance d à laquelle toute la section du volume protégé (±10 m en largeur, de −7,5 à +7,5 m en hauteur ; avant le 16/12 : ±18 m, −5,4 à +6,2 m) est vue par des capteurs qui portent à d et dont les cadences cumulées atteignent la fréquence exigée (5 Hz depuis le 16/12). Pour la ligne, seule la hauteur compte (un fil qui croise la route traverse le champ). Un capteur étroit (télé, télémètre) ne compte donc que là où il couvre l'enveloppe ; deux capteurs côte à côte se complètent ; deux capteurs empilés additionnent leur cadence. Pour les LiDAR, radars et caméras grand angle, le résultat est le même qu'avant (calcul « dans l'axe », toujours disponible : `sl_bilan(A, struct('couverture', 'axe'))`).
- La portée par classe d'obstacle est celle du catalogue (modèle objet).
- On garde la classe la plus limitante parmi terrain / arbre, pylône / mât, ligne et drone.

## Fusion et suivi (bloc `SL_FusionSuivi`, depuis le 17/12)

Le bloc fait tourner **la chaîne complète du simulateur** (la même que `run_perception_scenario` / `run_SU`) avec les capteurs du plateau du modèle : localisation de la charge (EKF), détections des capteurs sur un scénario, classe par caméra, regroupement, pisteur, identité, risque de collision, métriques Novalta. Entrée : « Plateau capteurs ». Sortie (bloc Display) : `[menaces identifiées à ≥ 40 m, menaces, préavis minimal (s), fausses alertes]`. Le résultat complet est dans la variable `R_fusion` (pistes `R_fusion.TR`, identités `R_fusion.TI`, métriques `R_fusion.M`, `R_fusion.I`).

Double-clic sur le bloc pour **changer les algorithmes** :

| Réglage | Choix | Ce que ça change |
|---|---|---|
| Scénario | SU (défaut), S2, S3, S3b | scène et menaces (`scenario_config`) |
| Localisation de la charge | EKF `insfilterMARG` (IMU + magnétomètre + GNSS) ; pose vraie | erreur de position et de cap reportée sur chaque détection |
| Association | GNN (`trackerGNN`) ; JPDA (`trackerJPDA`) | une mesure par piste, au meilleur appariement global ; ou mélange pondéré des mesures possibles |
| Filtre de chaque piste | EKF vitesse constante ; IMM (vitesse constante / accélération / virage) | prédiction pour un objet fixe ou qui manœuvre |
| Architecture de fusion | centralisée (1 pisteur) ; décentralisée (1 pisteur par capteur + `trackFuser`) | où se fait la fusion |
| Classe dans le pisteur | fusion de classe Bayes (toolbox) ; aucune | la classe entre dans l'association (GNN centralisé seulement) |
| Étiquette caméra | guidée par le LiDAR ; groupe 3D | à quel objet va l'avis d'une caméra mono |
| Identité | probabilités du pisteur ; a posteriori (09/12) | comment l'identité d'une piste est calculée |
| Réglages du pisteur | seuil d'association (50), confirmation (3 sur 5), suppression (20 sur 25), rayon de regroupement (2,5 m) | réactivité contre fausses pistes |

Une combinaison non prise en charge (classe dans le pisteur avec JPDA ou en décentralisé) est corrigée avec un avertissement : l'identité est alors calculée a posteriori. Durée d'un Run sur SU : 1 à 2 minutes. Hors Simulink : `[R, y] = sl_fusion_suivi(sensor_architecture('V8'), struct('assoc', 'jpda', 'filtre', 'imm'))`.

**Bibliothèque** : le bloc est ajouté à `perception_charge_lib.slx` et au banc par `construire_bibliotheque`, à relancer après avoir prévenu l'autre membre (fichier binaire). En attendant, `exemple_V8.slx` le contient déjà (bloc MATLAB System posé directement), et on peut en poser un dans n'importe quel modèle : bloc *MATLAB System*, `System` = `SL_FusionSuivi`.

## Comparer beaucoup d'architectures en quelques secondes

```matlab
>> comparer_architectures
```

Le script fait le même calcul que les blocs Bilan et Vitesse max, sans Simulink. Il produit `figures\comparaison_architectures.png` et un fichier `.csv`. La liste des architectures se modifie en tête du script ; elle contient les architectures légères V1 à V7 et d'autres combinaisons Airy + caméra.

## Ajouter un capteur ou une scène

- **Capteur** : l'ajouter au catalogue (classeur : feuilles « LiDAR », « Radar » ou « Caméras », puis `make_lidar_rs_catalog`, `make_radar_catalog` ou `make_camera_catalog` ; ou `init\sensor_catalog.m`), puis lancer :

  ```matlab
  >> clear sl_catalogue
  >> construire_bibliotheque
  ```

  Le script reconstruit la bibliothèque et les exemples.
- **Scène** : écrire `scene_xxx.m` sur le modèle de `lidar_study\scene_btp.m`, l'ajouter dans `sl_scenes.m`, puis relancer `construire_bibliotheque`.

## Vérifier tous les blocs

```matlab
>> T = tester_blocs        % les 56 capteurs : masque, bilan, vitesse max, vue 3D (≈ 3 min)
>> T = tester_blocs(false) % sans la vue 3D (quelques secondes)
>> runtests('tests/test_simulink_blocs.m')   % orientation, rappels, schéma, vol animé (≈ 40 s)
```

## Limites

- **Câbles fins** : la vitesse max utilise la portée du catalogue. Celle-ci ne tient pas compte de la géométrie : un câble de 2,5 cm peut passer entre deux nappes d'un LiDAR peu résolu. C'est la vue 3D qui le montre. Dans la scène BTP, sur une trame, l'Airy touche 6 points sur les câbles, contre environ 400 pour le MX et environ 2 000 pour chaque EMX.
- **Caméras** : les portées viennent du modèle « pixels sur cible » calé sur les caméras génériques (`docs\cameras_reelles.md`). Une caméra mono ne mesure pas la distance : elle l'estime à ±15 %. Elle ne fonctionne que de jour. Un télémètre mesure la distance mais dans un faisceau de 0,5° : seul, il ne protège pas l'enveloppe.
- **Vol animé simple** : la trajectoire est une ligne droite en palier. Il n'y a ni pisteur, ni balancement, ni distorsion due au mouvement pendant une trame. La caméra événementielle y est traitée comme une caméra. Le pisteur et la fusion sont dans le bloc **Fusion et suivi** (scénarios MATLAB, pas la scène Simulink).
- **Fusion et suivi** : le bloc utilise les scènes des scénarios MATLAB (SU, S2, S3, S3b), pas le bloc « Scène » ; le roulis des capteurs n'y est pas pris en compte (lacet et site seulement).
- **Roulis** : il est pris en compte dans les blocs Simulink (schéma, vues 3D, vol, bilan, vitesse max). Les scripts du simulateur principal (`sensor_architecture`, campagnes Monte-Carlo) n'utilisent que le lacet et le site.
- **Données manquantes du catalogue** :
  - prix inconnus (E2, DRVEGRD) ;
  - débit de points manquant pour le MX : il est estimé à partir de la grille de balayage.

## Fichiers

| Fichier | Rôle |
|---|---|
| `perception_charge_lib.slx` | bibliothèque de blocs |
| `banc_architectures.slx` | banc à 10 emplacements câblés |
| `exemple_*.slx` | modèles prêts à lancer |
| `tester_blocs.m` | vérifie chaque bloc capteur |
| `construire_bibliotheque.m` | (re)construit la bibliothèque, le banc et les exemples depuis le catalogue ; `construire_bibliotheque({'exemple_V8'})` : un exemple seul, sans toucher à la bibliothèque |
| `SL_FusionSuivi.m`, `sl_fusion_suivi.m` | bloc Fusion et suivi et son calcul |
| `comparer_architectures.m` | comparaison rapide, figure et tableau |
| `SL_Vue3D.m`, `SL_Vol3D.m`, `SL_Budget.m`, `SL_VitesseMax.m` | blocs d'analyse (System objects, exécution interprétée) |
| `sl_catalogue.m`, `sl_capteur_bloc.m`, `sl_montage_defaut.m` | capteurs du catalogue et masque des blocs |
| `sl_directions.m`, `sl_capteur_rappel.m` | directions prédéfinies et rappels du masque (curseurs) |
| `sl_schema_champs.m` | schéma des champs de vue (bloc « Schéma des champs ») |
| `sl_vol_anime.m` | vol 3D animé et vidéo |
| `sl_rotation.m`, `sl_dans_champ.m`, `sl_limites_champ.m` | orientation (lacet, site, roulis) et test « dans le champ » |
| `sl_capteurs_3d.m`, `sl_detecter.m`, `sl_cone.m`, `sl_dessiner_scene.m`, `sl_lidar_sim.m`, `sl_points_proches.m` | briques communes des figures 3D |
| `sl_scenes.m`, `sl_scene_bloc.m` | scènes 3D |
| `sl_architecture.m`, `sl_bilan.m`, `sl_bilan_afficher.m` | architecture, bilan, vitesse max |
| `sl_trace3d.m`, `sl_figure_vitesse.m` | figures |
| `slblocks.m` | déclaration dans le Library Browser |
